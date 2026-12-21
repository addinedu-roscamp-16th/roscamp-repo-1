"""SDK 4.0.7 조회 재시도와 실제 동기 대기 시간 확인. 시리얼 입출력은 메모리로 대체."""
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
    cfg = load_arm_config(str(path), 'cook_arm_a')
    with patch('serial.Serial', autospec=True) as port:
        from pymycobot.common import ProtocolCode as C
        backend = MyCobotBackend('mock-only', 1000000)
        assert backend.mc._serial_port is port.return_value
        assert backend.version == '4.0.7'
        frames = Counter()
        sdk_read = backend.mc._read

        def empty():
            time.sleep(.1)
            return b''

        def receive(op):
            if op == C.GET_ANGLES and frames[C.SEND_ANGLES]:
                if mode == 'silent':
                    return sdk_read(op)
                if mode == 'lost' or frames[op] <= 4:
                    return b''
            data = {C.GET_ANGLES: [0] * 12, C.GET_ERROR_INFO: [0], C.STOP: [1]}[op]
            return bytes([254, 254, len(data) + 2, op, *data, 250])

        port.return_value.read.side_effect = empty
        backend.mc._write = lambda data: frames.update([data[3]])
        backend.mc._read = receive
        for mode, expected, reads in [('brief', 'OK', 1), ('lost', 'ARM_OFFLINE', 2),
                                      ('silent', 'ARM_OFFLINE', 1)]:
            frames.clear()
            runner = JobRunner(backend, cfg)
            runner.trace = []
            reason = runner._settle(cfg['base'], lambda: False, 20, recover=True)
            row, = runner.trace
            failures = row['angle_failures']
            print(mode, reason, 'failed reads', failures,
                  'writes', frames[C.SEND_ANGLES], 'stop', frames[C.STOP])
            assert reason == expected
            assert len(failures) == reads and all(s['sdk'] == -1 for s in failures)
            assert frames[C.SEND_ANGLES] == 1 and frames[C.STOP] == (expected != 'OK')
            if mode == 'silent':
                assert row['read_timeout'] == 'moving' and frames[C.GET_ANGLES] == 4


if __name__ == '__main__':
    main()
