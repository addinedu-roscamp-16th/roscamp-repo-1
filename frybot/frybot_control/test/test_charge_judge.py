"""작업 지시 52(T-120): 관제 충전 판단과 원값 이상값 거르기.

2026-12-14 실기기 기록에서 나온 경우를 5 초 간격 보고로 다시 만든다.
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
    """로봇 한 대(pinky1, 홈 H1)의 실측 지도 관제 코어."""
    c = FleetCore(_IO(), robot_ids=['pinky1'], pv_base=0)
    c.now = 1000.0
    return c


def _feed(c: FleetCore, value: float, sec: float, at_home: bool = True,
          dt: float = 5.0) -> None:
    """sec 초 동안 dt 초마다 같은 원값을 보고한다(홈 H1 또는 A1)."""
    node = 'H1' if at_home else 'A1'
    x, y = c.graph.nodes[node]
    for _ in range(int(round(sec / dt))):
        c.now += dt
        c.on_robot_status('pinky1', x, y, 0.0, value, False, 'IDLE')


def _events(c: FleetCore, name: str) -> list:
    """name 기록만 모은다."""
    return [x for x in c.io.logs if x['event'] == name]


def test_five_second_spike_ignored() -> None:
    """(a) 79 → 33(5 s 한 표본) → 79 는 판단값·원값 수준에 안 들어감."""
    c = _core()
    _feed(c, 79.0, 120)
    _feed(c, 33.0, 5)
    r = c.robots['pinky1']
    assert not r.batt_accepted
    assert r.battery == 79.0
    _feed(c, 79.0, 60)
    assert r.batt_accepted and r.battery == 79.0
    assert not r.batt_low and not r.charging


@pytest.mark.parametrize('zero_sec', [85, 105, 135])
def test_cable_zero_then_back(zero_sec: int) -> None:
    """(b) 0 % 가 85·105·135 s 뒤 돌아오면 낮음·위험·홈 복귀 없음."""
    c = _core()
    _feed(c, 40.0, 120)
    _feed(c, 0.0, zero_sec)
    r = c.robots['pinky1']
    assert r.battery == 40.0
    assert not r.batt_low
    _feed(c, 40.0, 120)
    assert r.battery == 40.0 and not r.batt_low
    assert not _events(c, 'ADMIN_NOTIFIED')


def test_sustained_zero_turns_low() -> None:
    """(c) 0 % 가 이어지면 받아들여 낮음이 켜짐(지연 = 보류 90 s + 창)."""
    c = _core()
    _feed(c, 40.0, 120)
    start = c.now
    r = c.robots['pinky1']
    while not r.batt_low and c.now - start < 300:
        _feed(c, 0.0, 5)
    delay = c.now - start
    assert r.batt_low
    # 보류 90 s 뒤 받아들이고, 창(60 s)의 상위 10 % 가 0 이 될 때까지
    # (5 s 보고에서 150 s)
    assert 140 <= delay <= 160, delay


def test_plug_at_home_starts_charging_and_freezes() -> None:
    """(d) 홈에서 78 → 100 유지 → 충전 중, 판단값 78 고정, 배정 제외."""
    c = _core()
    _feed(c, 78.0, 120)
    _feed(c, 100.0, 25)
    r = c.robots['pinky1']
    assert not r.charging  # 30 s 전
    _feed(c, 100.0, 10)
    assert r.charge_judged and r.charging
    assert r.battery == 78.0
    assert not c._available(r)
    assert c._unavailable_reason(r) == 'CHARGING'
    assert '충전 중' in c._unmovable_reason(r, 'A1')
    assert c._unmovable_reason(r, 'H1') == ''
    _feed(c, 100.0, 300)
    assert r.battery == 78.0  # 충전 중 내내 고정
    assert len(_events(c, 'CHARGE_START')) == 1


def test_low_stays_while_charging() -> None:
    """충전 중 원값이 100 이어도 낮음(24 %)이 풀리지 않음."""
    c = _core()
    _feed(c, 24.0, 120)
    r = c.robots['pinky1']
    assert r.batt_low
    _feed(c, 100.0, 120)
    assert r.charge_judged and r.batt_low and r.battery == 24.0


# [수정 2026-12-14] 사용자 결정: 기본 charge_settle_sec 60 → 120 s.
# None 은 기본값 그대로(120 s 인지도 확인)
@pytest.mark.parametrize('settle', [None, 60.0])
def test_unplug_ends_charging_then_settles(settle: float | None) -> None:
    """(e) 100 → 84 → 충전 해제(30 s), settle 뒤 84 로 갱신."""
    c = _core()
    if settle is None:
        assert c.charge_settle_sec == 120.0
        settle = c.charge_settle_sec
    else:
        c.charge_settle_sec = settle
    _feed(c, 78.0, 120)
    _feed(c, 100.0, 300)
    r = c.robots['pinky1']
    assert r.charge_judged
    _feed(c, 84.0, 25)
    assert r.charge_judged
    _feed(c, 84.0, 10)
    assert not r.charge_judged and not r.charging
    end = c.now
    assert len(_events(c, 'CHARGE_END')) == 1
    while r.battery == 78.0 and c.now - end < 400:
        _feed(c, 84.0, 5)
    assert r.battery == 84.0
    assert c.now - end >= settle
    assert c._available(r)


def test_no_rise_is_not_charging() -> None:
    """(f) 꽂았는데 22~24 % 유지면 충전 아님(2026-12-14 결정 3)."""
    c = _core()
    for v in [23.0, 22.0, 24.0, 23.0] * 40:
        _feed(c, v, 5)
    r = c.robots['pinky1']
    assert not r.charge_judged and not r.charging
    assert not _events(c, 'CHARGE_START')


def test_jump_away_from_home_is_not_charging() -> None:
    """(g) 홈 밖(A1)에서 원값이 뛰어도 충전 아님."""
    c = _core()
    _feed(c, 70.0, 120, at_home=False)
    _feed(c, 100.0, 120, at_home=False)
    r = c.robots['pinky1']
    assert not r.charge_judged and not r.charging


def test_short_plug_not_charging() -> None:
    """10 s 만 꽂았다 뺀 경우(charge_pinky3 12:11:19~29)는 충전 아님."""
    c = _core()
    _feed(c, 70.0, 120)
    _feed(c, 100.0, 10)
    _feed(c, 72.0, 120)
    r = c.robots['pinky1']
    assert not r.charge_judged
    assert r.battery == 72.0


def test_reported_charging_not_blocked_by_default() -> None:
    """로봇이 보고한 충전(가상 매장 충전대)은 기본으로 배정에서 안 뺌."""
    c = _core()
    x, y = c.graph.nodes['H1']
    for _ in range(10):
        c.now += 0.5
        c.on_robot_status('pinky1', x, y, 0.0, 80.0, True, 'IDLE')
    r = c.robots['pinky1']
    assert r.charging and not r.charge_judged
    assert c._available(r)
    c.charge_block_reported = True
    assert not c._available(r)
