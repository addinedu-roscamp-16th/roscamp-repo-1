"""조리대 도킹은 D1_IN 에서만, 대기 자리에서는 미리 돌기(작업 지시 72).

[수정 2026-12-17] 작업 지시 72: 신규. 실제 _navigate 와 _counter_dock 을 돌리고
바퀴, Nav2, 도킹 서버, 도킹 프로그램만 대역이다. 지도는 test_map_v08.
"""
import math
import types

import pytest
from test_dock_route_guard import _ctrl
from test_dock_route_guard import _run

from frybot_control.layout import Graph
from frybot_control.layout import docks
from frybot_mobile import mobile_controller as mcm


@pytest.fixture(autouse=True)
def _no_ros(monkeypatch: pytest.MonkeyPatch) -> None:
    """rclpy.ok() 는 참, 주기 대기는 건너뜀."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v08')
    monkeypatch.setattr(mcm.rclpy, 'ok', lambda *a, **k: True)
    monkeypatch.setattr(mcm.time, 'sleep', lambda s: None)


def _wp(name: str):
    x, y = Graph('test_map_v08').nodes[name]
    return types.SimpleNamespace(node_id=name, x=x, y=y)


def _robot(at: str, listeners=1, turn='', dock='OK'):
    """노드 at 에 선 로봇. turn·dock 은 회전과 마커 도킹의 결과."""
    c, log = _ctrl(0.0)
    here, g = _wp(at), Graph('test_map_v08')
    c.x, c.y, c.yaw = here.x, here.y, 1.0
    c.docks = {(round(d['x'], 3), round(d['y'], 3)): d
               for d in docks().values()}
    c.chargers, c.dead_ends = {'H1', 'H2', 'H3'}, {'H1', 'H2', 'H3', 'D1_STOP'}
    c.md_on, c.md_id, c.md_last = True, 29, 'D1_STOP'
    c.md_from, c.md_chg, c.md_chg_yaw = {'A1', 'B1'}, {}, 0.0
    c.md_skip_gh = c.md_out_gh = None
    c.md_cut, c.follow_check = False, False
    c.md_moved_m, c.md_moved_rad = 0.15, math.radians(15)
    c.md_in = g.queue['approach']
    c.queue_spots = {n: math.atan2(g.nodes['D1_IN'][1] - g.nodes[n][1],
                                   g.nodes['D1_IN'][0] - g.nodes[n][0])
                     for n in g.queue['spots']}
    c.md_pub = types.SimpleNamespace(
        get_subscription_count=lambda: listeners)
    c.started = []

    def rotate(gh, face, dt):
        c.calls.append(('turn', round(math.degrees(face))))
        c.yaw = c.yaw if turn else face
        return turn

    def marker(gh, dt, mid=None, face=None):
        c.started.append((mid, round(c.x, 3), round(c.y, 3)))
        if dock == 'OK':
            c.x, c.y = _wp('D1_STOP').x, _wp('D1_STOP').y
        return dock

    c._md_turn, c._marker_dock = rotate, marker
    return c, log


SIDES = pytest.mark.parametrize('side', ['A1', 'B1', 'N1', 'N2'])


def _route(side):
    return [_wp(n) for n in (side, 'D1_IN', 'D1_STOP')]


@SIDES
def test_docking_starts_at_d1_in_from_every_side(side):
    """어느 쪽에서 와도 D1_IN 까지 간 뒤 벽 쪽으로 돌고 시작한다."""
    c, _ = _robot(side)
    res, gh = _run(c, _route(side))
    d1 = _wp('D1_IN')
    assert gh.end == 'succeed' and res.reached_index == 2
    assert c.started == [(29, round(d1.x, 3), round(d1.y, 3))]
    assert ('nav2', 1, round(d1.x, 3)) in c.calls
    assert [abs(k[1]) for k in c.calls if k[0] == 'turn'] == [180]
    assert not [k for k in c.calls if k[0] == 'dock' or k[:2] == ('nav2', 2)]


@SIDES
@pytest.mark.parametrize(('turn', 'dock', 'reason'), [
    ('TURN_TIMEOUT', 'OK', 'MARKER_DOCK_FAILED'),
    ('', 'MARKER_DOCK_FAILED', 'MARKER_DOCK_FAILED'),
    ('', 'MARKER_DOCK_TIMEOUT', 'MARKER_DOCK_TIMEOUT')])
def test_failed_docking_stops_the_robot(side, turn, dock, reason):
    """제자리에서 실패해도 원래 이동·후진 도킹으로 넘어가지 않는다."""
    c, _ = _robot(side, turn=turn, dock=dock)
    res, gh = _run(c, _route(side))
    assert (gh.end, res.reason, res.reached_index) == ('abort', reason, 1)
    assert not [k for k in c.calls if k[0] == 'dock' or k[:2] == ('nav2', 2)]
    assert c.drive_error and c.nav_state == 'IDLE'


@pytest.mark.parametrize('off', ['program', 'MARKER_DOCK'])
def test_no_docking_program_means_no_entry(off):
    """도킹 프로그램이 없거나 꺼져 있으면 D1_IN 에 서서 돌려준다."""
    c, log = _robot('N1', listeners=0 if off == 'program' else 1)
    c.md_on = off == 'program'
    res, gh = _run(c, _route('N1'))
    assert (gh.end, res.reason) == ('abort', 'MARKER_DOCK_OFF')
    assert not c.started and any('MARKER_DOCK_OFF' in s for s in log.lines)


@pytest.mark.parametrize(('spot', 'side'), [('N1', 'A1'), ('N2', 'B1')])
def test_waiting_robot_faces_d1_in(spot, side):
    """대기 자리에 닿으면 D1_IN 을 본 뒤 도착으로 끝낸다(한 번만 돎)."""
    c, _ = _robot(side)
    res, gh = _run(c, [_wp(side), _wp(spot)])
    d1, n = _wp('D1_IN'), _wp(spot)
    want = math.atan2(d1.y - n.y, d1.x - n.x)
    assert gh.end == 'succeed' and res.success
    assert [k for k in c.calls if k[0] == 'turn'] == [
        ('turn', round(math.degrees(want)))]
    assert c.yaw == pytest.approx(want)


def test_failed_turn_at_the_spot_still_waits():
    """돌지 못해도 도착으로 끝내고 경고만 남긴다."""
    c, log = _robot('A1', turn='TURN_TIMEOUT')
    res, gh = _run(c, [_wp('A1'), _wp('N1')])
    assert gh.end == 'succeed' and res.success
    assert any('돌지 못함' in s for s in log.lines)


def test_stop_during_the_turn_ends_with_e_stop():
    """도는 중 비상 정지는 E_STOP 으로 끝난다."""
    c, _ = _robot('A1')

    def rotate(gh, face, dt):
        c.estop = True
        return 'STOPPED'

    c._md_turn = rotate
    res, gh = _run(c, [_wp('A1'), _wp('N1')])
    assert gh.end == 'abort' and res.reason == 'E_STOP'


def test_other_nodes_do_not_turn():
    """대기 자리가 아닌 노드에서는 전처럼 돌지 않는다."""
    c, _ = _robot('A1')
    _, gh = _run(c, [_wp('A1'), _wp('A2')])
    assert gh.end == 'succeed'
    assert not [k for k in c.calls if k[0] == 'turn']
