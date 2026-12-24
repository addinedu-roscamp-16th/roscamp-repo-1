"""aa85 1단계의 응답 유실과 측정 실패를 검증한다. 실제 포트나 ROS 노드를 열지 않는다."""
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import Mock, call

import pytest
import yaml

from frybot_arm import cook_arm_driver as driver
from frybot_arm.core import joint_motion

CONFIG = Path(__file__).resolve().parents[1] / 'config/cook_arm_poses.yaml'


def make_runner(values=(96, 97), moving=(0, 0), reply=-1):
    cfg = driver.load_arm_config(str(CONFIG), 'cook_arm_a')
    backend = driver.MyCobotBackend.__new__(driver.MyCobotBackend)
    mc = backend.mc = Mock()
    mc.set_gripper_value.return_value = reply
    mc.get_gripper_value.side_effect = values
    mc.is_gripper_moving.side_effect = moving
    mc.get_angles.return_value = [0.] * 6
    mc.get_error_information.return_value = 0
    mc.is_power_on.return_value = mc.is_all_servo_enable.return_value = 1
    mc.is_moving.return_value = 0
    runner = driver.JobRunner(backend, cfg)
    runner.trace = []
    runner._pause = Mock(return_value=False)
    return runner, mc


def run_step(runner, goal=100, canceled=lambda: False):
    return runner.step([{'label': f'gripper:{goal}', 't': 1.}], 30, canceled)


@pytest.mark.parametrize('reply', [-1, None])
@pytest.mark.parametrize('target,values', [(100, (96, 97)), (100, (100, 100))])
def test_missing_ack_requires_two_stable_reads(reply, target, values):
    runner, mc = make_runner(values, reply=reply)
    assert run_step(runner, target) == 'OK'
    mc.set_gripper_value.assert_called_once_with(target, 40)
    assert mc.get_gripper_value.call_count == mc.is_gripper_moving.call_count == 2
    assert runner.trace[-1]['confirmed_by'] == 'readback'
    assert runner.trace[-1]['sent'] is None
    mc.stop.assert_not_called()


@pytest.mark.parametrize('values,moving', [
    ((-1,), ()), ((None,), ()), ((True,), ()), ((101,), ()), ((97.0,), ()),
    ((100, -1), (0,)), ((96, 100), (0, 0)), ((95,), (0,)),
    ((96,), (1,)), ((96,), (False,)), ((96,), (-1,)), ((96, 96), (0, 1)),
    ((TimeoutError(),), ()), ((99,), (OSError(),))])
def test_unconfirmed_never_passes(values, moving):
    runner, mc = make_runner(values, moving)
    assert run_step(runner).startswith('GRIPPER_UNCONFIRMED')
    mc.set_gripper_value.assert_called_once()
    mc.stop.assert_called_once()
    mc.send_angles.assert_not_called()


# [수정 2026-12-22] 닫기 확인 없앰(사용자 결정): 실물 닫기도 정지 없이 OK, 읽은 위치는 기록만.
@pytest.mark.parametrize('target', [0, 35, 99])
@pytest.mark.parametrize('reply', [1, -1])
def test_close_passes_without_stop(target, reply):
    runner, mc = make_runner((target, target), reply=reply)
    assert run_step(runner, target) == 'OK'
    mc.set_gripper_value.assert_called_once()
    mc.stop.assert_not_called()
    assert not getattr(runner, 'stop_pending', False)   # 정지 확인 기능이 있는 구동부(aa85)에서도 막히지 않음
    assert runner.trace[-1]['close_reading'] == 'reached'


def test_close_on_object_is_recorded_only():
    runner, mc = make_runner((40,))
    assert run_step(runner, 0) == 'OK'
    assert runner.trace[-1]['close_reading'] == 'short'


@pytest.mark.parametrize('kind', ['write_failed', 'not_written'])
def test_close_write_failure_still_fails(monkeypatch, kind):
    monkeypatch.setattr(driver, 'sdk_call', _fake_sdk_call(kind))
    runner, mc = make_runner()
    assert run_step(runner, 0).startswith('GRIPPER_UNCONFIRMED')
    mc.stop.assert_called_once()


@pytest.mark.parametrize('at', [2, 3])
def test_close_servo_fault_still_stops(at):
    runner, mc = make_runner()
    mc.get_error_information.side_effect = [0] * at + [19] * 5
    assert run_step(runner, 35).startswith('COLLISION_PROTECTION error=19')
    mc.stop.assert_called_once()


def test_cancel_in_last_error_query():
    runner, mc = make_runner()
    assert run_step(runner, canceled=lambda: mc.get_error_information.call_count == 6) == 'CANCELED'
    assert 'confirmed_by' not in runner.trace[-1]
    mc.stop.assert_called_once()


# [수정 2026-12-17] 정상 응답(1)도 위치의 증거가 아니다(제조사 문서상 응답 없는
# 명령). 전에는 위치를 읽지 않고 OK 였다.
def test_confirmed_reply_still_reads_position():
    runner, mc = make_runner(reply=1)
    assert run_step(runner) == 'OK'
    assert mc.get_gripper_value.call_count == 2
    mc.set_gripper_value.assert_called_once()
    assert runner.trace[-1]['sent'] is True
    assert runner.trace[-1]['confirmed_by'] == 'readback'
    assert runner.trace[-1]['release'] == 'not_verified'


# [수정 2026-12-17] 12-17 재현: 정상 응답 + 위치가 목표 반대편이면 OK 였음.
@pytest.mark.parametrize('target,stuck', [(100, 0), (100, 50)])
def test_ok_reply_with_opposite_position_fails(target, stuck):
    runner, mc = make_runner((stuck,) * 6, (0,) * 6, reply=1)
    assert run_step(runner, target).startswith('GRIPPER_UNCONFIRMED')
    mc.set_gripper_value.assert_called_once()
    mc.stop.assert_called_once()


def _fake_sdk_call(kind, reply_ok=False):
    """sdk_call 대신 수신 분류만 남기는 대체(포트 없이 분기만 검사)."""
    @contextmanager
    def fake(backend, row, *, gripper=False):
        row.setdefault('serial', {})['rx'] = kind
        yield
        if gripper and not reply_ok:
            raise driver.GripperUnconfirmed('GRIPPER_UNCONFIRMED invalid reply')
    return fake


# [수정 2026-12-17] 열기는 수신 분류와 관계없이 위치로 판정한다(쓰기 실패만 예외).
@pytest.mark.parametrize('kind', ['silent', 'unframed', 'incomplete', 'wrong_command',
                                  'malformed'])
def test_open_judged_by_position_for_any_reply(monkeypatch, kind):
    monkeypatch.setattr(driver, 'sdk_call', _fake_sdk_call(kind))
    runner, mc = make_runner()
    assert run_step(runner) == 'OK'
    assert runner.trace[-1]['serial']['rx'] == kind
    assert runner.trace[-1]['confirmed_by'] == 'readback'
    mc.set_gripper_value.assert_called_once()
    mc.stop.assert_not_called()


@pytest.mark.parametrize('kind', ['write_failed', 'not_written'])
def test_open_write_failure_is_not_read_back(monkeypatch, kind):
    monkeypatch.setattr(driver, 'sdk_call', _fake_sdk_call(kind))
    runner, mc = make_runner()
    assert run_step(runner).startswith('GRIPPER_UNCONFIRMED')
    mc.get_gripper_value.assert_not_called()
    mc.stop.assert_called_once()


def test_fake_backend_keeps_simulated_close():
    cfg = driver.load_arm_config(str(CONFIG), 'cook_arm_a')
    backend = driver.FakeBackend([0.] * 6)
    runner = driver.JobRunner(backend, cfg)
    runner.trace = []
    runner._pause = Mock(return_value=False)
    assert run_step(runner, 0) == 'OK'
    assert run_step(runner, 100) == 'OK'
    assert 'confirmed_by' not in runner.trace[-1]


def test_cancel_after_write_and_during_query():
    for phase in ('set_gripper_value', 'get_gripper_value'):
        runner, mc = make_runner()
        assert run_step(runner, canceled=lambda: getattr(mc, phase).called) == 'CANCELED'
        mc.is_gripper_moving.assert_not_called()
        mc.stop.assert_called_once()
        mc.set_gripper_value.assert_called_once()


@pytest.mark.parametrize('at', [2, 3, 4, 5])
def test_fault_overrides_readback(at):
    runner, mc = make_runner()
    mc.get_error_information.side_effect = [0] * at + [19]
    assert run_step(runner).startswith('COLLISION_PROTECTION error=19')
    mc.set_gripper_value.assert_called_once()
    mc.stop.assert_called_once()
    mc.clear_error_information.assert_not_called()


def test_post_command_joint_loss():
    runner, mc = make_runner()
    mc.get_angles.side_effect = [[0.] * 6, None, None, None]
    assert run_step(runner) == 'ARM_OFFLINE'
    # [수정 2026-12-23] 정지 응답이 없어 정지 확인으로 한 번 더 읽음. 못 읽었으니 다음 동작은 막힘(결정 9)
    assert mc.get_angles.call_count == 4 and runner.stop_pending
    mc.set_gripper_value.assert_called_once()
    mc.stop.assert_called_once()
    mc.get_gripper_value.assert_not_called()


def test_late_readback_rejected(monkeypatch):
    runner, mc = make_runner()
    monkeypatch.setattr(driver, 'GRIP_READBACK_SEC', 0)
    assert 'timeout' in run_step(runner)
    mc.stop.assert_called_once()


def test_telemetry_refresh_and_read_only_diagnostics():
    runner, mc = make_runner(values=(96, 96, 97), moving=(0, 0, 0))
    assert joint_motion.read_state(runner)['gripper'] == dict(value=96, moving=0, valid=True)
    mc.set_gripper_value.assert_not_called()
    mc.stop.assert_not_called()
    mc.get_angles.side_effect = [[1.] * 6, [2.] * 6]
    assert run_step(runner) == 'OK'
    assert runner.recent_angles() == [2.] * 6


@pytest.mark.parametrize('bad', [True, -1, 5, 3.5, '4'])
def test_config_rejects_unbounded_tolerance(tmp_path, bad):
    data = yaml.safe_load(CONFIG.read_text())
    data['arms']['cook_arm_a']['gripper_readback_tolerance'] = bad
    path = tmp_path/'bad.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='gripper_readback_tolerance'):
        driver.load_arm_config(str(path), 'cook_arm_a')


# [수정 2026-12-21] 6개 표본이 모두 목표 tol 안이고 마지막 3개 값이 1 안이면 moving 이
# 흔들려도 열림 확인(aa85 C0002 PLACE_TURNER). 전에는 (0,1,0,1,0,1)·(1,...,1) 이 실패였음
@pytest.mark.parametrize('flags,success', [
    ((0, 1, 0, 0), True), ((1, 1, 0, 0), True),
    ((0, 1, 0, 1, 0, 1), True), ((1, 1, 1, 1, 1, 1), True),
    ((0, 1, -1, 0, 0), False)])
def test_wait_for_two_consecutive_stops_without_resending(flags, success):
    runner, mc = make_runner([100] * len(flags), flags)
    reason = run_step(runner)
    assert (reason == 'OK') == success
    assert mc.set_gripper_value.call_count == 1
    assert mc.stop.call_count == int(not success)
    assert mc.is_gripper_moving.call_count == (3 if -1 in flags else len(flags))


def test_c0002_place_turner_open_with_moving_flicker():
    """[수정 2026-12-21] 실물 표본 그대로: 값 100,99,99,99,100,100 / moving 0,1,0,1,1,1 → OK."""
    runner, mc = make_runner((100, 99, 99, 99, 100, 100), (0, 1, 0, 1, 1, 1))
    assert run_step(runner) == 'OK'
    row = runner.trace[-1]
    assert row['confirmed_by'] == 'value_stable'
    assert row['moving_flicker'] == [0, 1, 0, 1, 1, 1]
    mc.stop.assert_not_called()


@pytest.mark.parametrize('values', [(96, 97, 98, 96, 98, 100), (100, 100, 100, 96, 98, 100)])
def test_flicker_with_changing_value_still_fails(values):
    """마지막 3개 값이 1 넘게 변하면(아직 움직이는 중) 예전처럼 not stopped."""
    runner, mc = make_runner(values, (1, 1, 1, 1, 1, 1))
    assert run_step(runner) == 'GRIPPER_UNCONFIRMED not stopped'
    mc.stop.assert_called_once()


def test_cancel_while_waiting_for_stable_grip():
    runner, mc = make_runner((100,) * 4, (0, 1, 0, 0))
    assert run_step(runner, canceled=lambda: mc.is_gripper_moving.call_count == 2) == 'CANCELED'
    mc.stop.assert_called_once()
    mc.set_gripper_value.assert_called_once()


@pytest.mark.parametrize('arm', ['cook_arm_a', 'cook_arm_b'])
@pytest.mark.parametrize('state', [0, -1, None, True])
def test_first_pose_rechecks_power_without_turning_it_on(arm, state):
    runner, mc = make_runner()
    runner.cfg = driver.load_arm_config(str(CONFIG), arm)
    mc.is_power_on.side_effect = [1, state]
    why = runner.step([dict(label='pose:first', q=[0.]*6)], 10, lambda: False)
    assert why.startswith('POWER_UNCONFIRMED')
    mc.power_on.assert_not_called()
    mc.send_angles.assert_not_called()
