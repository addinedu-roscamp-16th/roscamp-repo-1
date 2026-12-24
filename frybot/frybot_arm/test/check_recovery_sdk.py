"""SDK 4.0.7 조회 재시도와 실제 동기 대기 시간 확인. 시리얼 입출력은 메모리로 대체."""
from collections import Counter
from pathlib import Path
import time
from unittest.mock import patch

from ament_index_python.packages import get_package_share_directory
from frybot_arm import cook_arm_driver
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
        # [수정 2026-12-23] 결정 11: 못 읽으면 이동 제한 시간까지 다시 읽은 뒤 ARM_TIMEOUT.
        # silent 는 SDK 가 실제로 0.5초씩 3번 기다리는 경우: 제한 시간 뒤 읽기 한 번 안에 끝나야 함
        limit = cfg['move_timeout'] = cook_arm_driver.RECOVER_TIMEOUT = 3.0
        for mode, expected in [('brief', 'OK'), ('lost', 'ARM_TIMEOUT'), ('silent', 'ARM_TIMEOUT')]:
            frames.clear()
            runner = JobRunner(backend, cfg)
            runner.trace = []
            began = time.monotonic()
            reason = runner._settle(cfg['base'], lambda: False, 20, recover=True)
            took = time.monotonic() - began
            row, = runner.trace
            failures = row['angle_failures']
            print(mode, reason, f'{took:.1f}s', 'failed reads', len(failures),
                  'writes', frames[C.SEND_ANGLES], 'stop', frames[C.STOP])
            assert reason == expected
            assert all(s['sdk'] == -1 for s in failures)
            assert frames[C.SEND_ANGLES] == 1 and frames[C.STOP] == (expected != 'OK')
            if expected == 'ARM_TIMEOUT':
                assert row['read_timeout'] == 'moving' and limit <= took < limit + 2.0
            else:
                assert len(failures) == 1


if __name__ == '__main__':
    main()
