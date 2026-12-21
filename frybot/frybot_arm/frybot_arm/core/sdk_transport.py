"""pymycobot 4.0.7의 동기 호출 하나에만 적용하는 시리얼 진단.

[수정 2026-12-17] 응답 가설 정정: 제조사 280 JN 직렬 프로토콜 문서는
SET_GRIPPER_VALUE 와 STOP 을 "No return value" 로 적는데, SDK 4.0.7 은 두
명령 모두 응답을 기다려 최대 3회 보내고 -1 을 돌려준다
(ai_notes/results/2026-12-17/confluence-arm-if.md 12번). 그래서 SDK 반환값
-1·유효 프레임 없음은 장치 고장이나 미동작의 증거가 아니고, 정상 응답(1)도
실제 위치의 증거가 아니다. 그리퍼 결과는 위치 조회로 따로 판정한다.
수신 분류(serial.rx): silent(바이트 없음), unframed(바이트는 있으나 FE FE
없음), incomplete(머리는 있으나 잘림), wrong_command, malformed, matched,
write_failed, not_written. rx_marks 는 FE FE·FA 개수(원문은 남기지 않음).

JobRunner의 통신 잠금 안에서 사용한다. SDK의 프레임 생성·검증, 타임아웃,
시리얼 포트 소유권은 유지한다. 다른 로봇이나 전역 Serial 클래스는 건드리지 않는다.
"""
from contextlib import contextmanager
import time

# [수정 2026-12-17] 표지 개수를 셀 최대 수신 바이트
RX_SCAN_MAX = 4096


class GripperUnconfirmed(RuntimeError):
    """그리퍼 명령을 보냈으나 정상 응답을 확인하지 못했다."""


class _Port:
    def __init__(self, port, op, once, log):
        self.port, self.op, self.once = port, op, once
        self.log = log
        self.rx = bytearray()
        # [수정 2026-12-17] 표지(FE FE, FA) 개수만 세려고 잠시 두는 수신열.
        # 원문은 기록에 남기지 않는다(RX_SCAN_MAX 바이트까지만 셈)
        self.scan = bytearray()
        self.started = time.monotonic()
        self.log.update(writes=0, rx_bytes=0)

    def __getattr__(self, name):
        return getattr(self.port, name)

    def reset_input_buffer(self):
        # 재전송 직전 버퍼를 지우기 전에 중단한다.
        if self.once and self.log['writes']:
            self.log['retry_blocked'] = True
            raise GripperUnconfirmed('GRIPPER_UNCONFIRMED no matching reply')
        self.port.reset_input_buffer()

    def write(self, data):
        if self.once and (len(data) < 5 or data[3] != self.op):
            raise RuntimeError('GRIPPER_UNCONFIRMED unexpected command')
        if self.once and self.log['writes']:
            raise RuntimeError('GRIPPER_UNCONFIRMED duplicate write')
        try:
            n = self.port.write(data)
        except Exception as exc:
            # SDK가 SerialException을 내부에서 잡더라도 침묵으로 오인하지 않는다.
            self.log['write_error'] = type(exc).__name__
            if self.once:
                raise RuntimeError('GRIPPER_UNCONFIRMED write failed') from exc
            raise
        self.log['writes'] += 1
        if self.once and n != len(data):
            self.log['write_error'] = 'incomplete'
            raise RuntimeError('GRIPPER_UNCONFIRMED incomplete write')
        return n

    def read(self, *args, **kwargs):
        data = self.port.read(*args, **kwargs)
        if data:
            if not self.rx:
                self.log['first_rx_sec'] = round(time.monotonic()-self.started, 4)
            self.log['rx_bytes'] += len(data)
            self.rx.extend(data[:32-len(self.rx)])
            self.scan.extend(data[:RX_SCAN_MAX-len(self.scan)])
        return data

    def finish(self):
        # 다른 명령의 데이터는 저장하지 않는다.
        frame = self.rx
        if self.scan:
            self.log['rx_marks'] = dict(fe_fe=self.scan.count(b'\xfe\xfe'),
                                        fa=self.scan.count(0xFA),
                                        scanned=len(self.scan))
        self.scan = bytearray()
        if 'write_error' in self.log:
            kind = 'write_failed'
        elif not self.log['writes']:
            kind = 'not_written'
        elif not frame:
            kind = 'silent'
        elif not self.log['rx_marks']['fe_fe']:
            # [수정 2026-12-17] 바이트는 왔으나 프레임 머리(FE FE)가 없음.
            # 12-17 실물 닫기의 20바이트가 이 경우(무엇인지는 확인 못 함).
            # 전에는 incomplete 로 묶였음
            kind = 'unframed'
        elif len(frame) < 5 or frame[:2] != b'\xfe\xfe':
            kind = 'incomplete'
        elif frame[3] != self.op:
            kind = 'wrong_command'
        elif (len(frame) != frame[2]+3 or frame[-1] != 250
              or (self.once and len(frame) != 6)):
            kind = 'malformed'
        else:
            kind = 'matched'
            if self.once and len(frame) == 6:
                self.log['reply_byte'] = frame[4]
        self.log['rx'] = kind


@contextmanager
def sdk_call(backend, row, *, gripper=False):
    """그리퍼 설정 재전송만 차단한다. 정지는 횟수 제한 없이 SDK에 위임한다."""
    if (getattr(backend, 'version', None) != '4.0.7'
            or not hasattr(backend.mc, '_serial_port')):
        yield
        return
    from pymycobot.common import ProtocolCode as C
    mc = backend.mc
    original = mc._serial_port
    op = C.SET_GRIPPER_VALUE if gripper else C.STOP
    monitor = _Port(original, op, gripper, row.setdefault('serial', {}))
    mc._serial_port = monitor
    try:
        yield
    finally:
        mc._serial_port = original
        monitor.finish()
    if gripper and monitor.log['rx'] != 'matched':
        raise GripperUnconfirmed('GRIPPER_UNCONFIRMED invalid reply')
