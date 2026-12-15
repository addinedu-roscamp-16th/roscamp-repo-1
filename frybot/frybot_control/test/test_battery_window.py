"""작업 지시 47 B(R10-01·05·06, T-108): 배터리 판단값 창.

판단값 = 최근 battery_window(60초) 보고값의 상위 10 %(battery_quantile
0.9). 주행 부하로 잠깐 아래로 튄 값에는 배터리 낮음이 켜지지 않고,
천천히 내려가면 늦지 않게 켜지며, 충전 표시가 꺼지면 창을 비운다.
"""
import pytest

from frybot_control.fleet_core import FleetCore

pytestmark = pytest.mark.usefixtures('v06b_map_env')


class _IO:
    """로그만 모으는 FleetIO 대역."""

    def __init__(self) -> None:
        self.logs = []

    def log(self, event: str, **f) -> None:
        self.logs.append(dict(f, event=event))

    def __getattr__(self, name):
        return lambda *a, **k: None


def _core() -> FleetCore:
    """로봇 한 대(pinky1)의 실측 지도 관제 코어."""
    c = FleetCore(_IO(), robot_ids=['pinky1'], pv_base=0)
    c.now = 1000.0
    return c


def _feed(c: FleetCore, values, dt: float = 0.1, charging=False) -> None:
    """dt 초마다 배터리 보고를 하나씩 넣는다(H1 근처, IDLE)."""
    for v in values:
        c.now += dt
        c.on_robot_status('pinky1', 0.0, 0.0, 0.0, v, charging, 'IDLE')


def test_downward_spike_does_not_turn_low() -> None:
    """40 % 에서 20 초 동안 22 % 로 튀어도 판단값은 40, 낮음 아님."""
    c = _core()
    _feed(c, [40.0] * 600)  # 60초
    _feed(c, [22.0] * 200)  # 20초 아래로 튐
    r = c.robots['pinky1']
    assert r.battery_raw == 22.0
    assert r.battery == 40.0
    assert not r.batt_low
    _feed(c, [40.0] * 50)
    assert not r.batt_low


def test_slow_decline_turns_low_in_time() -> None:
    """분당 1 %p 로 내려가면 창 길이(60초) 안에, 보고값 24 % 전에 낮음.

    내려가기만 하면 상위 10 % 는 0.9 x 60 = 54초 전 값이라 그만큼 늦지만,
    실기기 하강 속도(30분에 약 15 %p, 분당 0.5 %p)에서는 0.5 %p 차이.
    """
    c = _core()
    r = c.robots['pinky1']
    v, t_cross, t_low, v_low = 30.0, None, None, None
    for _ in range(6000):  # 10분, 0.1초 간격
        v -= 1.0 / 600
        _feed(c, [v])
        if t_cross is None and v < 25.0:
            t_cross = c.now
        if t_low is None and r.batt_low:
            t_low, v_low = c.now, v
    assert t_cross is not None and t_low is not None
    assert 0.0 <= t_low - t_cross <= 60.0
    assert v_low >= 24.0


def test_window_cleared_when_charging_stops() -> None:
    """충전 중 100 % 보고가 창에 남지 않음(꺼지는 순간 비움)."""
    c = _core()
    _feed(c, [100.0] * 300, charging=True)
    _feed(c, [24.0])
    r = c.robots['pinky1']
    assert r.battery == 24.0
    assert r.batt_low


def test_empty_window_uses_available_values() -> None:
    """첫 보고는 그 값 그대로 판단값."""
    c = _core()
    _feed(c, [23.0])
    assert c.robots['pinky1'].battery == 23.0


def test_battery_sample_log_and_snapshot() -> None:
    """1초마다 BATTERY_SAMPLE(원값·판단값·충전·낮음), 스냅숏에 원값·낮음."""
    c = _core()
    _feed(c, [50.0] * 100 + [41.0])
    for _ in range(3):
        c.now += 1.0
        c._log_battery()
    rows = [x for x in c.io.logs if x['event'] == 'BATTERY_SAMPLE']
    assert len(rows) == 3
    assert rows[-1]['raw'] == 41.0 and rows[-1]['judged'] == 50.0
    assert rows[-1]['charging'] == 0 and rows[-1]['low'] == 0
    snap = c.snapshot()
    rob = snap['robots'][0]
    assert rob['battery'] == 50.0 and rob['battery_raw'] == 41.0
    assert rob['battery_low'] is False
    assert snap['battery_resume'] == 30.0


# [수정 2026-12-11] 작업 지시 47 B(T-108): v07 시뮬에서 찾은 판단값 오감
def test_mixed_window_does_not_flap_alarm() -> None:
    """31 % 뒤 4 % 가 이어진 창에 80 % 가 들어와 판단값이 4 ↔ 31 % 를
    오가도 위험 알람 기록은 한 번, 낮음은 해제 기준이 10초 이어져야 풀림."""
    c = _core()
    # [수정 2026-12-14] 작업 지시 52(T-120): 창만 보는 시험이라 원값 뜀
    # 거르기(31 → 4 % 를 60 s 보류)를 끔
    c.battery_jump_pct = 0.0
    r = c.robots['pinky1']
    _feed(c, [31.0] * 170, dt=0.1)          # 17초
    _feed(c, [4.0] * 550, dt=0.1)           # 55초
    c._note_faults(r)
    assert r.batt_low and r.battery < 5
    judged, low = [], []
    for _ in range(300):                    # 30초 80 %
        _feed(c, [80.0], dt=0.1)
        c._battery_low(r)
        c._note_faults(r)
        judged.append(r.battery)
        low.append(r.batt_low)
    crit = [x for x in c.io.logs if x['event'] == 'ALERT']
    assert len(crit) == 1
    # 판단값이 처음 30 % 이상이 된 뒤 10초 전에는 낮음 유지
    first = next(i for i, v in enumerate(judged) if v >= 30)
    assert all(low[first:first + 95])
    assert not low[-1]


def test_resume_hold_releases_after_10s() -> None:
    """24 % 낮음 뒤 31 % 가 이어지면 판단값이 31 이 된 뒤 10초에 풀림."""
    c = _core()
    r = c.robots['pinky1']
    _feed(c, [24.0] * 700)
    assert c._battery_low(r)
    t0 = None
    for _ in range(400):
        _feed(c, [31.0])
        c._battery_low(r)
        if r.battery >= 30 and t0 is None:
            t0 = c.now
        if not r.batt_low:
            break
    assert t0 is not None and 9.9 <= c.now - t0 <= 10.2
