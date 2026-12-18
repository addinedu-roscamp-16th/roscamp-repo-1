"""실기기에서 손으로 친 값으로 보는 세기 구분과 넘어짐(작업 지시 85, T-149).

[수정 2026-12-17] 신규. data/imu_hit_1.csv, imu_hit_2.csv 는 서 있는 pinky1 을
사용자가 친 기록(runs/20261217_04_guide_follow_pinky1)의 필요한 구간이다.
t 는 원본 첫 줄부터의 초. 2회차 32.1초의 값은 정체를 몰라 넣지 않았다.
"""
import csv
import math
import pathlib
import types

import pytest
from test_collision import SHAPE
from test_collision import _beats
from test_collision import _Run
from test_collision import _scan
from test_known_front import _map

from frybot_mobile import collision as co
from frybot_mobile import known_front as kf

DATA = pathlib.Path(__file__).parent / 'data'
SIDE = (0.0, -9.5, -2.4)       # 2회차에 누워 있을 때의 값


def _rows(name: str) -> list:
    """(t, 가속도, 회전 크기) 목록."""
    with open(DATA / name, encoding='utf-8') as stream:
        rows = [[float(v) for v in r] for r in list(csv.reader(stream))[1:]]
    return [(r[0], tuple(r[1:4]), math.hypot(*r[4:])) for r in rows]


def _replay(name: str, mode: str = 'log', end: float = math.inf) -> tuple:
    """기록을 넣어 (판정 목록, 잠근 시각, 판정기)를 준다."""
    guard = co.CollisionGuard(mode, SHAPE)
    hits, locked = [], None
    for t, acc, spin in _rows(name):
        if t > end:
            break
        guard.on_scan(_scan(0.08), t)
        guard.on_imu(acc, t, 1000.0 + t, spin=spin)
        if guard.locked and locked is None:
            locked = t
        hit = guard.step(t)
        if hit:
            hits.append(hit)
    return hits, locked, guard


@pytest.mark.parametrize(('name', 'weak', 'strong'), [
    ('imu_hit_1.csv', [7.3, 9.5], [13.2, 15.6, 25.9]),
    ('imu_hit_2.csv', [6.9, 8.3, 7.3], [26.4, 24.9])])
def test_levels_and_peaks(name, weak, strong):
    """약 5번은 기록만, 강 5번은 강함이고 크기 오차는 0.5 이내."""
    hits = [h for h in _replay(name)[0] if not h.tip]
    assert [h.strong for h in hits] == [False] * len(weak) + [True] * len(
        strong)
    assert [h.peak for h in hits] == pytest.approx(weak + strong, abs=0.5)
    assert all(h.text().startswith('COLLISION:') for h in hits)
    assert all(h.spin > 0.5 and not h.still for h in hits)


def test_weakest_hit_and_quiet_part_are_nothing():
    """치기 전, -1.28 튐, 약한 첫 번째(4.9)에서는 판정이 없다."""
    assert _replay('imu_hit_1.csv', end=31.0)[0] == []
    assert _replay('imu_hit_2.csv', end=20.8)[0] == []


def test_fall_is_seen_once():
    """2회차에서만 넘어짐이 한 번, 왼쪽."""
    assert not any(h.tip for h in _replay('imu_hit_1.csv')[0])
    falls = [h for h in _replay('imu_hit_2.csv')[0] if h.tip]
    assert len(falls) == 1
    assert 45 < float(falls[0].side()) < 135
    assert falls[0].text().startswith('COLLISION:')
    assert falls[0].text().endswith(':tip')
    assert falls[0].note().startswith('넘어짐')


@pytest.mark.parametrize(('name', 'first'), [
    ('imu_hit_1.csv', 35.92), ('imu_hit_2.csv', 27.06)])
def test_stop_mode_stops_on_the_first_strong_value(name, first):
    """세우는 것은 강함을 넘은 그 값에서. 약한 충격에는 서지 않는다."""
    assert _replay(name, 'stop')[1] == pytest.approx(first, abs=0.02)
    assert _replay(name, 'stop', end=first - 0.5)[1] is None


# ------------------------------------------------------------ 확인 필요
@pytest.mark.parametrize(('spin', 'turn', 'name', 'word', 'why'), [
    (1.0, 0.0, 'COLLISION', '회전 1.0', None),
    (0.4, 0.0, 'COLLISION_CHECK', '확인 필요: 회전이 거의 없음', 'still'),
    (0.4, 0.8, 'COLLISION', '스스로 돌던 중', 'turn')])
def test_spin_is_evidence_only_when_standing(spin, turn, name, word, why):
    """회전이 없으면 확인 필요. 스스로 돌던 중이면 그 사실만 남긴다."""
    g = co.CollisionGuard('stop', SHAPE)
    g.on_scan(_scan(0.08), 0.5)
    for k in range(20):
        g.on_imu((0.0, 0.0, 9.8), k / 30, 0.0, turn=turn)
    hit = g.on_imu((-12.0, 0.0, 9.8), 0.7, 0.0, spin=spin, turn=turn)
    assert g.locked and g.step(1.3) is hit
    assert hit.text().split(':')[0] == name and word in hit.note()
    cells = hit.text().split(':')
    assert cells[4] == '1.8'               # 거리는 늘 보냄
    assert (cells[5] if len(cells) > 5 else None) == why


def test_map_wall_is_not_the_object(tmp_path):
    """지도 벽뿐이면 확인 필요, 벽 앞에 다른 것이 있으면 충돌."""
    walls = kf.KnownFront('p', _map(tmp_path, 0.10), SHAPE)

    def wall(u, v):
        return walls.wall_at(u, v, (0.0, 0.0, 0.0))

    out = {}
    for name, x in (('벽', 0.105), ('손', 0.066)):
        r = _Run('log')
        r.scan = _scan(x)
        r.go(1.0)
        r.hit()
        hit = r.g.hit
        for _ in range(20):
            r.t += 1 / 30
            r.g.step(r.t, wall)
        out[name] = hit
    assert out['벽'].wall and out['벽'].text().startswith('COLLISION_CHECK:')
    assert out['벽'].text().endswith(':-:wall')
    assert '지도 벽' in out['벽'].note()
    assert not out['손'].wall and out['손'].near is not None


def test_points_closer_than_six_cm_are_ignored():
    """라이다 0.06 m 미만은 자기 몸이나 무효."""
    scan = types.SimpleNamespace(ranges=[0.059], angle_min=math.pi / 2,
                                 angle_increment=0.01)
    assert co.nearest(scan, math.pi, SHAPE) == math.inf
    scan.ranges = [0.061]
    assert co.nearest(scan, math.pi, SHAPE) < 0.03


def test_strong_right_after_a_weak_one():
    """약한 충격 0.7초 뒤의 강한 충격도 놓치지 않는다."""
    r = _Run()
    r.go(1.0)
    r.hit((-6.0, 0.0, 0.0))
    r.go(0.7)
    assert not r.g.locked
    r.hit()
    r.go(0.6)
    assert r.g.locked and len(r.out) == 2


# ------------------------------------------------------------ 넘어짐
def test_fall_does_not_clear_itself():
    """누운 채 10초가 지나도 넘어짐 하나뿐이고 풀리지 않는다."""
    r = _Run('log')
    r.go(1.0)
    r.go(10.0, SIDE)
    assert r.g.tipped and len(r.out) == 1
    r.go(1.5)
    assert not r.g.tipped
    r.go(1.0)
    r.go(1.0, SIDE)
    assert len(r.out) == 2


@pytest.mark.parametrize(('deg', 'sec', 'falls'), [
    (44, 3.0, 0), (46, 0.6, 1), (90, 0.4, 0), (180, 0.6, 1)])
def test_tilt_and_time(deg, sec, falls):
    """45도 넘게 0.5초 이상이어야 넘어짐."""
    r = _Run('log')
    r.go(1.0)
    a = math.radians(deg)
    r.go(sec, (9.8 * math.sin(a), 0.0, 9.8 * math.cos(a)))
    r.go(2.0)
    assert sum('넘어짐' in h for h in [r.g.hit.note()] if r.g.hit.tip) \
        == falls


def test_lying_robot_stays_locked():
    """누워 있으면 관제가 풀어도 잠금이 남고, 일으켜야 풀린다."""
    r = _Run()
    r.go(1.0)
    r.go(1.0, SIDE)
    assert r.g.locked and r.g.tipped
    t = _beats(r.g, r.t, 2.0, True)
    t = _beats(r.g, t, 1.0, False)
    assert r.g.locked
    r.t = t
    r.go(1.5)
    _beats(r.g, r.t, 0.4, True)
    _beats(r.g, r.t + 0.4, 0.2, False)
    assert not r.g.locked


def test_carried_robot_that_the_fleet_stopped():
    """관제가 세워 둔 로봇을 들어 기울이면 기록만 하고 잠그지 않는다."""
    r = _Run()
    r.go(1.0)
    r.go(1.0, SIDE, held=True)
    assert len(r.out) == 1 and not r.g.locked
