"""하위 Action의 유실·지연·상태 불일치를 실물이나 DDS 없이 재현한다."""
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
import pytest

from frybot_arm.core import action_wait


def completed(value):
    f = Future()
    f.set_result(value)
    return f


def endpoint(result):
    child = Mock(accepted=True)
    child.get_result_async.return_value = result
    client = Mock()
    client.send_goal_async.return_value = completed(child)
    return client, child


def run(client, stop=lambda: '', unresolved=None):
    return action_wait.dispatch(
        {'a': client}, {'a': (SimpleNamespace(job='test'), None)}, stop, Mock(),
        server_wait=.05, accept_sec=.04, result_sec=.04, cancel_sec=.01,
        uncertain=unresolved)


def test_late_acceptance_cancelled_once():
    lost = []
    client, child = endpoint(Future())
    sent = Future()
    client.send_goal_async.return_value = sent
    assert run(client, unresolved=lost.append) == ('ARM_OFFLINE', {})
    assert lost == ['a']
    sent.set_result(child)
    child.cancel_goal_async.assert_called_once_with()
    client.send_goal_async.assert_called_once()


def test_completion_between_scan_and_wait_wakes_dispatch(monkeypatch):
    """수락과 결과가 각각 상태 검사 직후 도착하는 순서를 재현한다."""
    from threading import Event

    reply = SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                            result=SimpleNamespace(success=True, reason='OK'))
    sent, result = Future(), Future()
    client, child = endpoint(result)
    client.send_goal_async.return_value = sent
    arrivals = iter([(sent, child), (result, reply)])

    class Probe(Event):
        def wait(self, timeout=None):
            future, value = next(arrivals)
            assert not self.is_set()
            future.set_result(value)
            assert self.is_set()
            assert 0 < timeout <= action_wait.POLL
            return True

    monkeypatch.setattr(action_wait, 'Event', Probe)
    assert run(client) == ('', {'a': reply.result})
    client.send_goal_async.assert_called_once()
    child.get_result_async.assert_called_once()
    child.cancel_goal_async.assert_not_called()


def test_result_never_arrives_while_server_is_present():
    client, child = endpoint(Future())
    lost = []
    assert run(client, unresolved=lost.append) == ('ARM_TIMEOUT', {})
    assert lost == ['a']
    child.cancel_goal_async.assert_called_once_with()
    client.send_goal_async.assert_called_once()


@pytest.mark.parametrize('status,ok,reason,expected', [
    (GoalStatus.STATUS_ABORTED, True, 'OK', 'ARM_FAIL'),
    (GoalStatus.STATUS_ABORTED, False, 'OK', 'ARM_FAIL'),
    (GoalStatus.STATUS_SUCCEEDED, False, 'OK', 'ARM_FAIL'),
    (GoalStatus.STATUS_UNKNOWN, True, 'OK', 'ARM_OFFLINE'),
    (GoalStatus.STATUS_SUCCEEDED, True, 'BAD_PARAMS', 'ARM_FAIL'),
    (GoalStatus.STATUS_CANCELED, False, 'CANCELED', 'CANCELED'),
    (GoalStatus.STATUS_SUCCEEDED, True, 'OK', ''),
])
def test_result_requires_agreement(status, ok, reason, expected):
    reply = SimpleNamespace(status=status, result=SimpleNamespace(success=ok, reason=reason))
    client, child = endpoint(completed(reply))
    actual, results = run(client)
    assert actual == expected
    assert bool(results) == (not expected)
    if status == GoalStatus.STATUS_UNKNOWN:
        child.cancel_goal_async.assert_called_once_with()
    else:
        child.cancel_goal_async.assert_not_called()


def test_stop_before_send_and_while_accepting():
    client, child = endpoint(Future())
    assert run(client, lambda: 'E_STOP')[0] == 'E_STOP'
    client.send_goal_async.assert_not_called()
    assert run(client, lambda: 'CANCELED' if client.send_goal_async.called else '')[0] == 'CANCELED'
    child.cancel_goal_async.assert_called_once_with()


def test_cancel_preserves_late_gripper_failure():
    future = Future()
    client, child = endpoint(future)
    log = Mock()
    reply = SimpleNamespace(status=GoalStatus.STATUS_ABORTED,
                            result=SimpleNamespace(success=False, reason='GRIPPER_UNCONFIRMED'))
    child.cancel_goal_async.side_effect = lambda: future.set_result(reply)
    outcome = action_wait.dispatch(
        {'a': client}, {'a': (SimpleNamespace(job='COOK_FRIED_RICE'), None)},
        lambda: 'CANCELED' if child.get_result_async.called else '', log,
        server_wait=.1, accept_sec=.1, result_sec=.5, cancel_sec=.1)
    assert outcome == ('CANCELED', {})
    assert 'GRIPPER_UNCONFIRMED' in log.warning.call_args.args[0]
    child.cancel_goal_async.assert_called_once_with()


def test_exception_during_send_does_not_retry():
    client = Mock()
    lost = []
    client.send_goal_async.side_effect = RuntimeError('disconnected')
    assert run(client, unresolved=lost.append)[0] == 'ARM_OFFLINE'
    assert lost == ['a']
    client.send_goal_async.assert_called_once()


def test_refusal_cancels_accepted_peer_only():
    a, one = endpoint(Future())
    b, two = endpoint(Future())
    two.accepted = False
    why, _ = action_wait.dispatch(
        {'a': a, 'b': b}, {key: (None, None) for key in 'ab'}, lambda: '', Mock(),
        server_wait=.1, accept_sec=.1, result_sec=.1, cancel_sec=.01)
    assert why == 'REJECTED'
    one.cancel_goal_async.assert_called_once_with()
    two.cancel_goal_async.assert_not_called()


def test_result_exception_attempts_cancel_and_marks_uncertain():
    broken = Future()
    broken.set_exception(RuntimeError('result lost'))
    client, child = endpoint(broken)
    lost = []
    assert run(client, unresolved=lost.append)[0] == 'ARM_OFFLINE'
    child.cancel_goal_async.assert_called_once_with()
    assert lost == ['a']


def test_failure_is_told_before_cancel_cleanup():
    """[신규 2026-12-22] on_fail 은 취소를 보내기 전에 부름(다른 팔이 바로 멈추게)."""
    order = []
    client, child = endpoint(Future())
    child.cancel_goal_async.side_effect = lambda: order.append('cancel') or Future()
    why, _ = action_wait.dispatch(
        {'a': client}, {'a': (SimpleNamespace(job='test'), None)}, lambda: '', Mock(),
        server_wait=.05, accept_sec=.04, result_sec=.04, cancel_sec=.01, on_fail=order.append)
    assert why == 'ARM_TIMEOUT' and order == ['ARM_TIMEOUT', 'cancel']
