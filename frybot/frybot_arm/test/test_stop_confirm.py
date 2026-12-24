"""[추가 2026-12-23] 멈춤 확인(stop_confirm): 정지 응답도 관절 정지도 확인되지 않으면 표시를 남기고, 켜지 않은 팔은 예전과 같음."""
import threading

import pytest

from frybot_arm import cook_arm_driver as drv


class _Arm(drv.MyCobotBackend):
    """시리얼 없이 정지 응답과 관절값만 흉내."""

    def __init__(self, stop=1, moving=0, q=None):
        self._stop, self._moving, self._q = stop, moving, q or [0.0] * 6

    def stop(self):
        return self._stop

    def is_moving(self):
        return self._moving

    def get_angles(self):
        return list(self._q)


def _runner(arm, confirm):
    r = drv.JobRunner(arm, {}, threading.Lock())
    r.stop_confirm, r.trace = confirm, []
    return r


@pytest.mark.parametrize('arm,pending', [
    (dict(stop=-1), False),               # 응답 없음, 관절은 멈춤 → 통과(결정 9)
    (dict(stop=-1, moving=1), True),      # 응답 없음, 움직임
    (dict(stop=-1, moving=-1), True),     # 응답 없음, 정지를 못 읽음
    (dict(stop=-1, q=[9.0] * 5), True),   # 응답 없음, 관절값을 못 읽음
])
def test_stop_needs_ack_or_stationary(monkeypatch, arm, pending):
    from contextlib import nullcontext
    monkeypatch.setattr(drv, 'sdk_call', lambda b, row: nullcontext())
    on, off = _runner(_Arm(**arm), True), _runner(_Arm(**arm), False)
    on._halt()
    off._halt()
    assert on.stop_pending is pending and not off.stop_pending
    assert on.trace[-1]['stops'][0]['ack'] == 'UNCONFIRMED'
    assert bool(on.trace[-1]['stops'][0]['stationary']) is pending


def test_closing_does_not_wait(monkeypatch):
    """구동부 종료 중이면 정지 확인을 기다리지 않고 막힌 채로 둠."""
    from contextlib import nullcontext
    monkeypatch.setattr(drv, 'sdk_call', lambda b, row: nullcontext())
    r = _runner(_Arm(-1), True)
    r.closing = lambda: True
    r._halt()
    assert r.stop_pending and r.trace[-1]['stops'][0]['seconds'] < 0.2


def test_matched_stop_is_not_pending(monkeypatch):
    from contextlib import nullcontext

    def call(b, row):
        row['serial'] = {'rx': 'matched'}
        return nullcontext()
    monkeypatch.setattr(drv, 'sdk_call', call)
    r = _runner(_Arm(1), True)
    r._halt()
    assert not r.stop_pending


def test_verify_stationary():
    assert _runner(_Arm(), True).verify_stationary(lambda: False) == ''
    assert _runner(_Arm(moving=1), True).verify_stationary(lambda: False) == 'ARM_MOVING'
    assert _runner(_Arm(moving=-1), True).verify_stationary(lambda: False) == 'STATE_UNCONFIRMED'
    assert _runner(_Arm(), True).verify_stationary(lambda: True) == 'CANCELED'
