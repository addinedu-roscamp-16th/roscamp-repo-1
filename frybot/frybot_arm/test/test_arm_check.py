"""현장 시험 도구의 명령 범위를 검사한다. ROS 초기화나 실물 I/O 없음."""
import json
from unittest.mock import Mock

import pytest

from frybot_arm.core import arm_check, joint_motion

ARM = 'cook_arm_a'


def state(**overrides):
    data = dict(angles_deg=[0.]*6, power=1, moving=0, error=0, servo_link=1,
                servo_status=[0]*6, free_mode=0, last_servo_command='UNKNOWN')
    data.update(overrides)
    return 'OK ' + json.dumps(data)


def test_no_connection_default(monkeypatch):
    monkeypatch.setattr('sys.argv', ['arm_check', 'aa85'])
    monkeypatch.setattr('rclpy.init', Mock(side_effect=AssertionError))
    arm_check.main()


def test_state_only():
    request = Mock(side_effect=[state(), joint_motion.READY_OK])
    arm_check.run_check(ARM, request)
    assert [c.args[0] for c in request.call_args_list] == [
        'MOTION_READ_STATE', joint_motion.READY_JOB]


def test_gripper_only_reads_state():
    request = Mock(return_value=state(gripper=dict(value=36, moving=0, valid=True)))
    arm_check.run_check(ARM, request, gripper=True)
    request.assert_called_once_with('MOTION_READ_STATE', {})


@pytest.mark.parametrize('extra', [
    {}, dict(gripper=dict(value=None, moving=None, valid=False)),
    dict(gripper=dict(value=-1, moving=0, valid=True)),
    dict(gripper=dict(value=96, moving=1, valid=True)),
    dict(gripper=dict(value=96, moving=False, valid=True)),
])
def test_gripper_rejects_old_driver_and_unconfirmed_state(extra):
    request = Mock(return_value=state(**extra))
    with pytest.raises(ValueError, match='그리퍼'):
        arm_check.run_check(ARM, request, gripper=True)
    request.assert_called_once_with('MOTION_READ_STATE', {})


@pytest.mark.parametrize('args', [['aa1f'], ['aab4'], ['aa85', '--master'],
                                  ['aa85', '--execute-home', '--expect-deg', *['0']*6]])
def test_gripper_flag_scope(monkeypatch, args):
    monkeypatch.setattr('sys.argv', ['arm_check', *args, '--gripper'])
    monkeypatch.setattr('rclpy.init', Mock(side_effect=AssertionError))
    with pytest.raises(SystemExit) as err:
        arm_check.main()
    assert err.value.code == 2


@pytest.mark.parametrize('args', [[], ['--master', '--state'],
                                  ['--execute-home', '--expect-deg', *['0']*6]])
def test_aa1f_check_no_home_or_master(monkeypatch, args, capsys):
    monkeypatch.setattr('sys.argv', ['arm_check', 'aa1f', *args])
    monkeypatch.setattr('rclpy.init', Mock(side_effect=AssertionError))
    if not args:
        arm_check.main()
        assert 'jetcobot_aa1f PLAN ONLY' in capsys.readouterr().out
    else:
        with pytest.raises(SystemExit) as error:
            arm_check.main()
        assert error.value.code == 2


@pytest.mark.parametrize('bad', [dict(moving=1), dict(error=19), dict(free_mode=1),
                                 dict(servo_link=-1), dict(angles_deg=[2]*6)])
def test_no_motion_when_start_differs(bad):
    request = Mock(return_value=state(**bad))
    with pytest.raises(ValueError):
        arm_check.run_check(ARM, request, [0.]*6)
    request.assert_called_once_with('MOTION_READ_STATE', {})


def test_home_range_and_feedback():
    request = Mock()
    with pytest.raises(ValueError):
        arm_check.run_check(ARM, request, [0.]*5 + [-169.71])
    request.assert_not_called()
    request.side_effect = [state(), joint_motion.READY_OK, 'OK', state(error=19)]
    with pytest.raises(ValueError, match='error=19'):
        arm_check.run_check(ARM, request, [0.]*6)
    assert [c.args[0] for c in request.call_args_list].count('MOTION_HOME') == 1
