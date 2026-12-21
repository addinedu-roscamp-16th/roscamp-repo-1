"""Run once per SDK in an isolated install. No serial device or ROS node is used."""
from hashlib import sha256
from unittest.mock import patch

import json
from pathlib import Path

from frybot_arm.core import joint_motion
from frybot_arm.cook_arm_driver import MyCobotBackend


# [수정 2026-12-18] aa1f 고정값 작업(transfer_plate)이 카메라 동작으로 바뀌어, 같은 13단계를
# 교시 JSON 에서 직접 읽음(보내는 바이트는 그대로)
def _taught_1215(robot):
    path = Path(__file__).resolve().parents[1] / 'config/motions/transfer_plate_1215.json'
    for step in json.loads(path.read_text())['pose_steps']:
        if 'angles' in step:
            robot.moveJ(step['angles'])
        elif step['gripper'] == 100:
            robot.gripper_open()
        else:
            robot.gripper_close()


def main():
    if not __debug__:
        raise RuntimeError('Run with assertions enabled')
    frames = []
    with patch('serial.Serial', autospec=True) as serial:
        backend = MyCobotBackend('mock-only', 1000000)
        serial.return_value.open.assert_called_once_with()
        mc = backend.mc
        with patch.object(mc, '_write', side_effect=lambda data: frames.append(bytes(data))), \
                patch.object(mc, '_read', side_effect=lambda op: bytes([254, 254, 3, op, 1, 250])) as read:
            for name in ('get_angles', 'get_error_information', 'is_power_on', 'is_moving',
                         'is_free_mode', 'get_servo_status', 'is_all_servo_enable',
                         'get_servo_voltages', 'get_servo_temps', 'get_fresh_mode',
                         'read_next_error', 'stop', 'focus_all_servos'):
                assert callable(getattr(mc, name)), name
            steps = joint_motion.plan(joint_motion.record(_taught_1215),
                                      [0.0]*6, True)
            for i, (kind, value) in enumerate(steps):
                if kind == 'moveJ':
                    before = read.call_count
                    backend.send_angles(value, 20 if i == 0 else 40)
                    assert read.call_count == before
                else:
                    assert kind == 'gripper'
                    backend.set_gripper_value(value, 40)
                assert len(frames) == i+1, (kind, i)
            assert len(frames) == 13 and read.call_count == 5
            digest = sha256(b''.join(frames)).hexdigest()
            read.side_effect = None
            read.return_value = b''
            frames.clear()
            try:
                backend.set_gripper_value(100, 40)
            except RuntimeError as exc:
                assert 'GRIPPER_UNCONFIRMED' in str(exc)
            else:
                raise AssertionError('Missing gripper response accepted')
            assert len(frames) == 3
            print(backend.version, '13 steps', digest, 'no-reply gripper writes', len(frames))


if __name__ == '__main__':
    main()
