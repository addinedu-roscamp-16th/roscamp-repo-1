"""mobile_controller 종료 처리 시험(작업 지시 29 11.1, B-3, R1-5).

[수정 2026-12-05] 신규 (T-89): 경로 실행 중 스택을 끄면 실행 스레드의
_stop() 이 닫힌 컨텍스트에 0 속도를 내려다 RCLError traceback 을 남겼고,
main() 은 KeyboardInterrupt 만 받아 종료 길에 따라 마지막 자세 저장을
건너뛸 수 있었다. ROS 없이 노드·실행기·rclpy 를 대역으로 바꾼다.
"""
import importlib
import types

import pytest

mc = importlib.import_module('frybot_mobile.mobile_controller')
RCLError = importlib.import_module(
    'rclpy.impl.implementation_singleton').rclpy_implementation.RCLError
ExternalShutdownException = importlib.import_module(
    'rclpy.executors').ExternalShutdownException


class _Pub:
    """cmd_vel 발행 대역: 보낸 메시지를 모으고, 지정하면 예외를 냄."""

    def __init__(self, exc=None):
        self.sent = []
        self.exc = exc

    def publish(self, msg):
        """메시지를 기록하거나 예외를 낸다."""
        if self.exc is not None:
            raise self.exc
        self.sent.append(msg)


class _Locz:
    """AutoLocalizer 대역: 저장·요약 호출을 기록."""

    def __init__(self):
        self.calls = []
        self.p = {'monitor': True}

    def save(self, force=False):
        """저장 호출을 기록한다."""
        self.calls.append(('save', force))

    def summary(self):
        """요약 호출을 기록한다."""
        self.calls.append(('summary',))


def _node(drive='nav2', pub_exc=None):
    n = types.SimpleNamespace(drive=drive, pub_cmd=_Pub(pub_exc),
                              locz=_Locz())
    n.destroy_node = lambda: None
    return n


def _patch(monkeypatch, node, spin_exc, ok):
    """main() 이 쓰는 rclpy·노드·실행기를 대역으로 바꾼다."""

    class _Ex:
        def __init__(self, num_threads=1):
            pass

        def add_node(self, n):
            pass

        def spin(self):
            raise spin_exc

        def shutdown(self, timeout_sec=None):
            pass

    monkeypatch.setattr(mc.rclpy, 'init', lambda *a, **k: None)
    monkeypatch.setattr(mc.rclpy, 'ok', lambda *a, **k: ok)
    monkeypatch.setattr(mc.rclpy, 'try_shutdown', lambda *a, **k: None,
                        raising=False)
    monkeypatch.setattr(mc, 'MobileController', lambda: node)
    monkeypatch.setattr(mc, 'MultiThreadedExecutor', _Ex)


def test_ctrl_c_with_live_context_sends_one_zero_and_saves(monkeypatch):
    """KeyboardInterrupt(컨텍스트 살아 있음): 0 속도 1회, 자세 저장·요약."""
    n = _node()
    _patch(monkeypatch, n, KeyboardInterrupt(), ok=True)
    mc.main()
    assert len(n.pub_cmd.sent) == 1
    assert n.pub_cmd.sent[0].linear.x == 0.0
    assert n.pub_cmd.sent[0].angular.z == 0.0
    assert n.locz.calls == [('save', True), ('summary',)]


def test_kinematic_sends_no_cmd_vel(monkeypatch):
    """자세를 직접 움직이는 경량 시뮬은 cmd_vel 을 내지 않는다."""
    n = _node(drive='kinematic')
    _patch(monkeypatch, n, KeyboardInterrupt(), ok=True)
    mc.main()
    assert n.pub_cmd.sent == []
    assert ('save', True) in n.locz.calls


def test_external_shutdown_is_clean_and_saves(monkeypatch):
    """신호로 컨텍스트가 내려감: 예외 없이 끝나고 자세는 저장."""
    n = _node()
    _patch(monkeypatch, n, ExternalShutdownException(), ok=False)
    mc.main()
    assert n.pub_cmd.sent == []
    assert ('save', True) in n.locz.calls


def test_rclerror_during_shutdown_is_swallowed(monkeypatch):
    """종료 중(rclpy.ok() 거짓) 난 RCLError 는 밖으로 나가지 않는다."""
    n = _node()
    _patch(monkeypatch, n, RCLError('publisher context is invalid'), ok=False)
    mc.main()
    assert ('save', True) in n.locz.calls


def test_rclerror_while_running_still_raises(monkeypatch):
    """컨텍스트가 살아 있을 때의 RCLError 는 숨기지 않되 저장은 한다."""
    n = _node()
    _patch(monkeypatch, n, RCLError('real failure'), ok=True)
    with pytest.raises(RCLError):
        mc.main()
    assert ('save', True) in n.locz.calls


@pytest.mark.parametrize('ok, raises', [(False, False), (True, True)])
def test_stop_publish_error_only_hidden_while_shutting_down(monkeypatch, ok,
                                                             raises):
    """_stop() 의 0 속도 발행 RCLError: 종료 중이면 삼키고 아니면 올림."""
    monkeypatch.setattr(mc.rclpy, 'ok', lambda *a, **k: ok)
    # [수정 2026-12-11] 작업 지시 48 F(T-118): drive:=cmd_vel 삭제로 nav2
    n = types.SimpleNamespace(drive='nav2',
                              pub_cmd=_Pub(RCLError('context is invalid')),
                              _dock_cancel=lambda: None,
                              _nav2_cancel=lambda: None)
    if raises:
        with pytest.raises(RCLError):
            mc.MobileController._stop(n)
    else:
        mc.MobileController._stop(n)
