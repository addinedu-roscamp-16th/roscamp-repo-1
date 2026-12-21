"""4.0.7 실물 SDK와 메모리 포트로 양팔 첫 자세, 그리퍼, 정지 응답을 비교한다."""
from collections import Counter
import json
from pathlib import Path
import threading
import time
from unittest.mock import patch

from frybot_arm import cook_arm_driver as driver

CFG = Path(__file__).resolve().parents[1] / 'config/cook_arm_poses.yaml'


class MemoryPort:
    def __init__(self):
        self.rx = bytearray()
        self.writes = Counter()

    def open(self):
        pass

    def isOpen(self):
        return True

    def reset_input_buffer(self):
        self.rx.clear()

    def read(self, size=1):
        if not self.rx:
            time.sleep(.1)
        result = bytes(self.rx[:size])
        del self.rx[:size]
        return result

    def write(self, data):
        op = data[3]
        self.writes[op] += 1
        payload = self.replies[op]
        if isinstance(payload, bytes):
            self.rx.extend(payload)
        else:
            self.rx.extend([254, 254, len(payload)+2, op, *payload, 250])
        return len(data)


def main():
    if not __debug__:
        raise RuntimeError('assertions required')
    port = MemoryPort()
    with patch('serial.Serial', return_value=port):
        from pymycobot.common import ProtocolCode as C
        backend = driver.MyCobotBackend('mock-only', 1000000)
    assert backend.version == '4.0.7' and backend.mc._serial_port is port
    port.replies = {
        C.IS_POWER_ON: [1], C.IS_ALL_SERVO_ENABLE: [1], C.IS_MOVING: [0],
        C.GET_ANGLES: [0]*12, C.GET_ERROR_INFO: [0], C.STOP: b'',
        C.POWER_ON: b'', C.SEND_ANGLES: b'', C.SET_GRIPPER_VALUE: b'',
        C.GET_GRIPPER_VALUE: [100], C.IS_GRIPPER_MOVING: [0],
    }
    # 팀 agent.py do_gripper와 같은 SDK 호출 순서. 응답 없는 쓰기와
    # 위치 읽기 성공을 구분한다. 팀 프로그램이나 SSH는 시작하지 않는다.
    for speed in (40, 50):
        port.writes.clear()
        reply = backend.mc.set_gripper_value(100, speed)
        time.sleep(.8)
        measured = backend.mc.get_gripper_value()
        count = port.writes[C.SET_GRIPPER_VALUE]
        print(json.dumps(dict(case='team_sequence', speed=speed, reply=reply,
                              position=measured, writes=count)))
        assert (reply, measured, count) == (-1, 100, 3)

    for arm, label in [('a', 'pose:first'), ('b', 'pose:first'),
                       ('a', 'gripper:100'), ('a', 'gripper:0')]:
        runner = driver.JobRunner(backend, driver.load_arm_config(str(CFG), 'cook_arm_'+arm))
        runner.trace = []
        port.writes.clear()
        samples, skipped = [], []
        done = threading.Event()

        def poll():
            while not done.is_set():
                if runner.recent_angles() or runner.read_angles(blocking=False):
                    samples.append(time.monotonic())
                else:
                    skipped.append(time.monotonic())
                done.wait(.2)

        thread = threading.Thread(target=poll)
        thread.start()
        try:
            time.sleep(.32)
            result = runner.step([dict(label=label, q=[0]*6)], 10, lambda: False)
            time.sleep(.45)
        finally:
            done.set()
            thread.join()
        stats = {name: port.writes[getattr(C, name)] for name in
                 ('POWER_ON', 'SEND_ANGLES', 'SET_GRIPPER_VALUE', 'STOP')}
        gap = max(b-a for a, b in zip(samples, samples[1:]))
        print(json.dumps(dict(arm=arm, label=label, result=result, writes=stats,
                              gap=round(gap, 3), skips=len(skipped), stages=runner.trace)))
        assert result.split()[0] == ('GRIPPER_UNCONFIRMED' if label == 'gripper:0' else 'OK')
        first = label == 'pose:first'
        assert stats['POWER_ON'] == 0 and stats['SEND_ANGLES'] == int(first)
        assert stats['SET_GRIPPER_VALUE'] == int(not first)
        assert stats['STOP'] == (3 if label == 'gripper:0' else 0)
        if not first:
            assert runner.trace[-1]['serial']['rx'] == 'silent'
            assert runner.trace[-1]['serial']['retry_blocked']
        assert backend.mc._serial_port is port

    # 포트의 쓰기 자체가 실패한 경우, 열린 위치가 읽혀도 정상 처리할 수 없다.
    from serial import SerialException
    from frybot_arm.core.sdk_transport import sdk_call
    for broken in (SerialException('offline'), 1):
        record = {}
        with patch.object(port, 'write', side_effect=[broken]) as writer:
            try:
                with sdk_call(backend, record, gripper=True):
                    backend.set_gripper_value(100, 40)
            except RuntimeError as exc:
                assert 'GRIPPER_UNCONFIRMED' in str(exc)
            else:
                raise AssertionError('failed write accepted')
            writer.assert_called_once()
        assert record['serial']['rx'] == 'write_failed'
        assert backend.mc._serial_port is port
        print(json.dumps(dict(case='write_failure', serial=record['serial'])))

    # 실제 SDK 파서 사용.
    # [수정 2026-12-17] 열기는 수신 분류와 관계없이 위치 재확인으로 판정한다
    # (제조사 문서상 SET 은 응답 없는 명령). 전에는 matched 만 OK 였다.
    # unframed 는 12-17 실물 닫기처럼 FE FE 없는 바이트(내용은 임의 값).
    port.replies[C.STOP] = [1]
    for reply, kind in [([1], 'matched'),
                        (bytes([254, 254, 3, C.GET_GRIPPER_VALUE, 100, 250]), 'wrong_command'),
                        (bytes([254, 254, 3, C.SET_GRIPPER_VALUE]), 'incomplete'),
                        (bytes(range(1, 21)), 'unframed')]:
        port.replies[C.SET_GRIPPER_VALUE] = reply
        port.writes.clear()
        runner.trace = []
        result = runner.step([dict(label='gripper:100')], 10, lambda: False)
        record = runner.trace[-1]['serial']
        print(json.dumps(dict(case=kind, result=result, serial=record)))
        assert record['rx'] == kind
        assert port.writes[C.SET_GRIPPER_VALUE] == 1
        assert result == 'OK', result
        assert runner.trace[-1]['confirmed_by'] == 'readback'
        assert port.writes[C.STOP] == 0
        assert backend.mc._serial_port is port


if __name__ == '__main__':
    main()
