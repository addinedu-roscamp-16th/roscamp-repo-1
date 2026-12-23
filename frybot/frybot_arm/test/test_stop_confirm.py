"""[추가 2026-12-23] 멈춤 확인(STOP_CONFIRM_ARMS): 정지 응답이 확인되지 않으면 표시를 남기고, 켜지 않은 팔은 예전과 같음."""
import threading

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


def test_only_aa85_enabled():
    assert drv.STOP_CONFIRM_ARMS == {'cook_arm_a'}


def test_unconfirmed_stop_is_pending_only_when_enabled(monkeypatch):
    from contextlib import nullcontext
    monkeypatch.setattr(drv, 'sdk_call', lambda b, row: nullcontext())
    on, off = _runner(_Arm(-1), True), _runner(_Arm(-1), False)
    on._halt()
    off._halt()
    assert on.stop_pending and not off.stop_pending
    assert on.trace[-1]['stops'][0]['ack'] == 'UNCONFIRMED'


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
