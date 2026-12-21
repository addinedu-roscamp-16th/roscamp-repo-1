"""설치된 드라이버와 SDK의 응답 해석 확인. 시리얼 포트와 ROS 노드를 열지 않는다."""
from collections import Counter
from pathlib import Path
import time
from unittest.mock import patch

from ament_index_python.packages import get_package_share_directory

from frybot_arm.cook_arm_driver import JobRunner, MyCobotBackend, load_arm_config


def main():
    if not __debug__:
        raise RuntimeError('assertions required')
    path = Path(get_package_share_directory('frybot_arm')) / 'config/cook_arm_poses.yaml'
    runner_cfg = load_arm_config(str(path), 'cook_arm_a')
    with patch('serial.Serial', autospec=True) as port:
        from pymycobot.common import ProtocolCode as C
        backend = MyCobotBackend('mock-only', 1000000)
        assert backend.mc._serial_port is port.return_value
        frames = Counter()

        def receive(op):
            if op == C.SET_GRIPPER_VALUE:
                # SDK read 그대로 사용. 장치 대신 100ms 동안 빈 바이트 반환.
                return sdk_read(op)
            if op == C.GET_GRIPPER_VALUE and measured is None:
                return b''
            payload = {
                C.IS_POWER_ON: [1], C.IS_ALL_SERVO_ENABLE: [1], C.IS_MOVING: [0],
                C.GET_ANGLES: [0] * 12, C.GET_ERROR_INFO: [0], C.STOP: [1],
                C.IS_GRIPPER_MOVING: [0], C.GET_GRIPPER_VALUE: [measured]
            }[op]
            return bytes([254, 254, len(payload)+2, op, *payload, 250])

        def empty():
            time.sleep(.1)
            return b''

        sdk_read = backend.mc._read
        port.return_value.read.side_effect = empty
        def write(data):
            frames.update([data[3]])
            return len(data)

        port.return_value.write.side_effect = write
        backend.mc._read = receive
        for measured, expected in [(96, 'OK'), (36, 'GRIPPER_UNCONFIRMED'),
                                   (None, 'GRIPPER_UNCONFIRMED')]:
            runner = JobRunner(backend, runner_cfg)
            runner.trace = []
            frames.clear()
            start = time.monotonic()
            result = runner.step([{'label': 'gripper:100'}], 30, lambda: False)
            print(backend.version, 'value', measured, 'result', result,
                  'SDK writes', frames[C.SET_GRIPPER_VALUE], 's', round(time.monotonic()-start, 3))
            assert result.split()[0] == expected
            assert frames[C.SET_GRIPPER_VALUE] == 1
            assert runner.trace[-1]['serial']['retry_blocked']
            assert frames[C.STOP] == (expected != 'OK')
            if expected == 'OK':
                assert frames[C.GET_GRIPPER_VALUE] == frames[C.IS_GRIPPER_MOVING] == 2
                assert runner.trace[-1]['confirmed_by'] == 'readback'


if __name__ == '__main__':
    main()
