"""충전소(H1~H3)에는 마커 전진 주차로만 들어가는지(T-133).

[수정 2026-12-17] 신규(사용자 결정: 충전소 후진 도킹 삭제). 실제 _navigate 와
_charger_dock 을 돌리고 바퀴, Nav2, 도킹 서버, 도킹 프로그램만 대역이다.
앞 노드에서 충전소 쪽으로 낸 이동은 모두 calls 에 남는다.
"""
import math
import types

import pytest
from test_dock_route_guard import _ctrl
from test_dock_route_guard import _run

from frybot_control.layout import docks
from frybot_mobile import mobile_controller as mcm
from frybot_mobile.sim_backend import SimBackend


@pytest.fixture(autouse=True)
def _no_ros(monkeypatch: pytest.MonkeyPatch) -> None:
    """rclpy.ok() 는 참, 주기 대기는 건너뜀."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v07')
    monkeypatch.setattr(mcm.rclpy, 'ok', lambda *a, **k: True)
    monkeypatch.setattr(mcm.time, 'sleep', lambda s: None)


def _wp(name: str, x: float, y: float):
    return types.SimpleNamespace(node_id=name, x=x, y=y)


B5, C3 = _wp('B5', 1.475, -0.036), _wp('C3', 1.475, 0.2015)
H1, H2 = _wp('H1', 1.681, -0.036), _wp('H2', 1.681, 0.2015)
B4 = _wp('B4', 1.2, -0.036)


def _robot(listeners=1, turn='', dock='OK', at=B5, yaw=math.pi):
    """앞 노드에 선 로봇. turn·dock 은 회전과 마커 도킹의 결과."""
    c, log = _ctrl(at.x)
    c.x, c.y, c.yaw = at.x, at.y, yaw
    c.docks = {(round(d['x'], 3), round(d['y'], 3)): d
               for d in docks().values()}
    c.chargers, c.dead_ends = {'H1', 'H2', 'H3'}, {'H1', 'H2', 'H3', 'D1_STOP'}
    c.md_on, c.md_id, c.md_last = True, 29, 'D1_STOP'
    c.md_from = {'A1', 'B1'}
    c.md_chg = {'H3': ('A5', 5), 'H2': ('C3', 6), 'H1': ('B5', 10)}
    c.md_chg_yaw, c.md_skip_gh, c.md_out_gh = 0.0, None, None
    c.follow_check, c.md_cut = False, False
    c.md_moved_m, c.md_moved_rad = 0.15, math.radians(15)
    c.cmds = []
    c.pub_cmd = types.SimpleNamespace(
        publish=lambda m: c.cmds.append(m.linear.x))
    c.md_pub = types.SimpleNamespace(
        get_subscription_count=lambda: listeners)

    def rotate(gh, face, dt):
        c.calls.append(('turn', face))
        c.yaw = c.yaw if turn else face
        return turn

    def marker(gh, dt, mid=None, face=None):
        c.calls.append(('marker', mid))
        if dock == 'OK':
            home = {10: H1, 6: H2}[mid]
            c.x, c.y = home.x + 0.04, home.y
        return dock

    def out(gh, node, dt):
        c.calls.append(('back_out', node.node_id))
        c.x, c.y = node.x, node.y
        return ''

    c._md_turn, c._marker_dock, c._md_back_out = rotate, marker, out
    return c, log


def _moves(c):
    """마커 도킹이 아닌 이동(구간 주행, 도킹 서버, 0 이 아닌 속도)."""
    return [k for k in c.calls if k[0] in ('nav2', 'dock', 'step')] \
        + [v for v in c.cmds if v]


MODES = pytest.mark.parametrize('mode', ['NORMAL', 'YIELD', 'GUIDE'])


@MODES
@pytest.mark.parametrize('off', ['program', 'MARKER_DOCK', 'CHARGERS'])
def test_no_marker_docking_means_no_entry(mode, off):
    """도킹 프로그램이 없거나 설정으로 껐으면 앞 노드에 서서 돌려준다."""
    c, log = _robot(listeners=0 if off == 'program' else 1)
    if off == 'MARKER_DOCK':
        c.md_on = False
        del c.md_pub
    elif off == 'CHARGERS':
        c.md_chg = {}
    res, gh = _run(c, [B5, H1], mode)
    assert (gh.end, res.reason, res.reached_index) == (
        'abort', 'MARKER_DOCK_OFF', 0)
    assert _moves(c) == [] and (c.x, c.y) == (B5.x, B5.y)
    assert c.drive_error and c.nav_state == 'IDLE'
    assert any('MARKER_DOCK_OFF' in s for s in log.lines)


@MODES
@pytest.mark.parametrize(('turn', 'dock', 'reason'), [
    ('TURN_TIMEOUT', 'OK', 'MARKER_DOCK_FAILED'),
    ('', 'MARKER_DOCK_FAILED', 'MARKER_DOCK_FAILED'),
    ('', 'MARKER_DOCK_TIMEOUT', 'MARKER_DOCK_TIMEOUT')])
def test_failed_marker_docking_does_not_fall_back(mode, turn, dock, reason):
    """돌지 못하거나 제자리에서 실패해도 후진으로 들어가지 않는다."""
    c, _ = _robot(turn=turn, dock=dock)
    res, gh = _run(c, [B5, H1], mode)
    assert (gh.end, res.reason, res.reached_index) == ('abort', reason, 0)
    assert _moves(c) == []
    assert [k for k in c.calls if k[0] == 'marker'] == (
        [] if turn else [('marker', 10)])


@MODES
def test_every_mode_parks_with_the_marker(mode):
    """일반 주행도 비켜 서기도 벽 쪽으로 돈 뒤 마커로 주차한다."""
    c, _ = _robot()
    res, gh = _run(c, [B5, H1], mode)
    assert gh.end == 'succeed' and res.reached_index == 1
    assert c.calls[:2] == [('turn', 0.0), ('marker', 10)]
    assert _moves(c) == []


def test_stop_during_marker_docking_is_not_a_failure():
    """도킹 중 비상 정지는 예전처럼 E_STOP 으로 끝난다."""
    c, _ = _robot()

    def marker(gh, dt, mid=None, face=None):
        c.estop = True
        return 'STOPPED'

    c._marker_dock = marker
    res, _ = _run(c, [B5, H1])
    assert res.reason == 'E_STOP' and _moves(c) == []


def test_wrong_front_node_or_far_from_it_is_refused():
    """정한 앞 노드가 아니거나 15 cm 넘게 벗어나면 시작하지 않는다."""
    c, _ = _robot(at=C3)
    assert c._charger_dock(None, C3, H1, 0.05) == 'MARKER_DOCK_FAILED'
    c.x = C3.x - 0.16
    assert c._charger_dock(None, C3, H2, 0.05) == 'MARKER_DOCK_FAILED'
    assert c.calls == []


def test_charger_in_the_middle_of_a_route():
    """다른 로봇을 보내려 들르는 충전소도 마커로 들어가고 후진해 나온다."""
    c, _ = _robot(at=C3)
    res, gh = _run(c, [C3, H2, C3, B5])
    assert gh.end == 'succeed' and res.reached_index == 3
    assert [k for k in c.calls if k[0] != 'stop'] == [
        ('turn', 0.0), ('marker', 6), ('back_out', 'C3'),
        ('nav2', 3, 1.475)]


def test_robot_parked_back_to_the_wall_still_leaves_forwards():
    """예전 방식으로 벽을 등지고 선 로봇은 전처럼 앞으로 나온다."""
    c, _ = _robot(at=H1, yaw=math.pi)
    c._front_clear = lambda: True
    _, gh = _run(c, [H1, B5, B4])
    assert gh.end == 'succeed'
    assert c.calls[0] == ('step', 1.475, False)
    assert not [k for k in c.calls if k[0] in ('marker', 'back_out')]


def test_counter_still_falls_back_to_the_normal_docking():
    """조리대는 도킹 프로그램이 없으면 원래 도킹으로 간다."""
    c, _ = _robot(listeners=0, at=_wp('B1', 0.124, -0.036))
    route = [_wp('B1', 0.124, -0.036), _wp('D1_IN', 0.124, 0.2015),
             _wp('D1_STOP', 0.014, 0.2015)]
    c.rid = 'pinky1'
    _, gh = _run(c, route)
    assert gh.end == 'succeed'
    assert ('dock', 2, 'D1_STOP', 0.124, True) in c.calls


@pytest.mark.parametrize(('mid', 'x', 'y', 'yaw'), [
    (10, 1.681, -0.036, 0.0), (29, 0.014, 0.2015, 0.0)])
def test_sim_stand_in_parks_and_reports(mid, x, y, yaw):
    """경량 시뮬 대역은 로봇을 도크로 옮긴 뒤 DONE 을 낸다."""
    c, _ = _robot()
    c.drive, c.turn_rate, c.wheel, c.battery = 'kinematic', 2.5, 0.0, 90.0
    c.x, c.y, said = x + 0.2 if mid == 29 else 1.475, y, []
    del c._step_toward
    sim = SimBackend.__new__(SimBackend)
    sim.node, sim.dock_state, sim.dock_goal = c, 'IDLE', None
    sim.pub_dock = types.SimpleNamespace(
        publish=lambda m: said.append(m.data))
    sim._dock_cmd(types.SimpleNamespace(data=f'dock {mid}'))
    for _ in range(400):
        sim._dock_step()
    assert said[0] == 'SEARCH' and said[-1].startswith('DONE')
    assert (c.x, c.y) == (x, y) and abs(c.yaw - yaw) <= 0.01
    sim._dock_cmd(types.SimpleNamespace(data='dock 99'))
    assert said[-1].startswith('FAIL')
    sim._dock_cmd(types.SimpleNamespace(data=f'dock {mid}'))
    sim._dock_cmd(types.SimpleNamespace(data='stop'))
    assert said[-1].startswith('FAIL') and sim.dock_goal is None
