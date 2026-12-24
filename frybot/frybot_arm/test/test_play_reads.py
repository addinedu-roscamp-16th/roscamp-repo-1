"""[추가 2026-12-24] 재생 중 조회의 응답을 놓쳐도 자세 명령이 밀리지 않음.

실제 pymycobot 4.0.7 의 _res/read 를 메모리 시리얼로 돌린다(설치돼 있지 않으면 건너뜀).
"""
import threading
import time

import pytest

pytest.importorskip('pymycobot')

from pymycobot.common import ProtocolCode as C  # noqa: E402
from pymycobot.mycobot280 import MyCobot280  # noqa: E402

from frybot_arm import cook_arm_driver as drv, team_motion  # noqa: E402


class Port:
    """조회에 0.015초 뒤 답하는 보드. miss(op, 차례)가 True 면 답하지 않는다."""

    def __init__(self, miss, error=0):
        self.miss, self.error, self.rx, self.ready = miss, error, b'', 0.0
        self.count, self.sent, self.angles, self.err_t = {}, [], [0] * 12, []

    def isOpen(self):
        return True

    def reset_input_buffer(self):
        self.rx = b''

    @property
    def in_waiting(self):
        return len(self.rx) if time.monotonic() >= self.ready else 0

    def read(self, size=1):
        end = time.monotonic() + 0.1
        while not self.in_waiting:
            if time.monotonic() >= end:
                return b''
            time.sleep(.001)
        out, self.rx = self.rx[:size], self.rx[size:]
        return out

    def write(self, data):
        data = bytes(data)
        op = data[3]
        n = self.count[op] = self.count.get(op, 0) + 1
        if op == C.SEND_ANGLES:
            self.angles = list(data[4:16])
            self.sent.append((time.monotonic(), int.from_bytes(data[4:6], 'big', signed=True) / 100))
            return len(data)
        if op == C.GET_ERROR_INFO:
            self.err_t.append(time.monotonic())
        body = {C.GET_ANGLES: self.angles, C.GET_ERROR_INFO: [self.error], C.GET_FRESH_MODE: [1],
                C.STOP: [1]}[op]
        if not (self.sent and self.miss(op, n)):
            self.rx = bytes([254, 254, len(body) + 2, op, *body, 250])
            self.ready = time.monotonic() + .015
        return len(data)


def play(miss, quick=True, error=0, canceled=lambda: False, dur=4.0):
    """3초 안팎의 궤적을 발행 타이머(0.2초)와 함께 재생한다."""
    mc = MyCobot280.__new__(MyCobot280)
    super(MyCobot280, mc).__init__(False)
    mc.thread_lock, mc.lock, mc._serial_port = True, threading.Lock(), Port(miss, error)
    b = drv.MyCobotBackend.__new__(drv.MyCobotBackend)
    b.version, b.mc = '4.0.7', mc
    if not quick:
        b.short_reads = lambda: False
    r = drv.JobRunner(b, dict(gripper=False, speed=20, tolerance_deg=3.0, move_timeout=5.0, play_hold=True))
    r.trace, done, pub = [], threading.Event(), []

    def publish():
        while not done.wait(.2):
            if r.js_angles() is not None:
                pub.append(time.monotonic())
    t = threading.Thread(target=publish)
    t.start()
    try:
        seg = team_motion.Segment(times=[0.0, dur], angles=[[0.0] * 6, [dur * 10] + [0.0] * 5], grips=[],
                                  grip0=None, windows=[[0.0, dur]], hint=dict(speed=50, lead=0.12, hz=20))
        reason = r._play(seg, canceled, lambda *_: None)
    finally:
        done.set()
        t.join()
    assert not r.play_reads
    ts = [x for x, _ in mc._serial_port.sent]
    gap = max((b - a for a, b in zip(ts, ts[1:])), default=0)
    jump = max((abs(b - a) for (_, a), (_, b) in zip(mc._serial_port.sent, mc._serial_port.sent[1:])), default=0)
    return reason, gap, jump, max((b - a for a, b in zip(pub, pub[1:])), default=0), r, mc._serial_port


def every(k):
    return lambda op, n: op in (C.GET_ANGLES, C.GET_ERROR_INFO) and n % k == 0


@pytest.mark.parametrize('quick', [False, True])
def test_missed_reply_does_not_delay_commands(quick):
    reason, gap, jump, js, r, _ = play(every(4), quick)
    print(f'quick={quick} gap={gap:.3f} jump={jump:.2f} js={js:.3f} {r.trace}')
    assert reason == 'OK'
    if quick:
        assert gap < .15 and jump < 1.5 and js < 1.0
        assert [x for x in r.trace if x['stage'] == 'play_read']
    else:
        assert gap > .45                       # 이 시험이 끊김을 재현함


def test_no_error_reply_still_stops():
    reason, _, _, _, _, port = play(lambda op, n: op == C.GET_ERROR_INFO)
    assert reason.startswith('STATE_UNCONFIRMED') and port.count[C.STOP]


def test_error_code_still_stops():
    reason, _, _, _, _, port = play(lambda op, n: False, error=17)
    assert reason.startswith('COLLISION') and port.count[C.STOP] and not port.sent


def test_cancel_stops_without_new_command():
    t0, at = time.monotonic(), []

    def canceled():
        if time.monotonic() - t0 > 1.0:
            at.append(time.monotonic())
            return True
        return False
    reason, _, _, _, _, port = play(every(3), canceled=canceled)
    assert reason == 'CANCELED' and port.count[C.STOP] and port.sent[-1][0] <= at[0] and at[0] - t0 < 1.2


def test_angle_reads_lost_keep_playing_and_recover():
    """관절 응답만 1.2초 넘게 없으면 발행 쪽이 직접 읽어 2초 감시에 걸리지 않음."""
    began = []

    def miss(op, n):
        began or began.append(time.monotonic())
        return op == C.GET_ANGLES and .5 < time.monotonic() - began[0] < 1.4
    reason, _, _, js, _, _ = play(miss)
    assert reason == 'OK' and js < 2.0
