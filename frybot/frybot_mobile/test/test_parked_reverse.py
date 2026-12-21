"""옆 홈을 등지게 되는 비켜 서기 경로에서 돌지 않는지(작업 지시 94, T-153).

[수정 2026-12-21] 작업 지시 94: 신규. 실제 _navigate·_step_toward 를 돌리고
바퀴와 뒤 라이다, 시계만 대역이다.
"""
import math
import types

import pytest
from test_dock_route_guard import _ctrl
from test_dock_route_guard import _run

from frybot_control.layout import Graph
from frybot_mobile import mobile_controller as mcm

GRAPH = Graph('test_map_v08')


def _wp(name):
    x, y = GRAPH.nodes[name]
    return types.SimpleNamespace(node_id=name, x=x, y=y)


@pytest.fixture(autouse=True)
def clock(monkeypatch: pytest.MonkeyPatch):
    """주기 대기만큼만 가는 시계."""
    now = types.SimpleNamespace(t=100.0)
    monkeypatch.setattr(mcm.rclpy, 'ok', lambda *a, **k: True)
    monkeypatch.setattr(mcm.time, 'monotonic', lambda: now.t)
    monkeypatch.setattr(mcm.time, 'sleep',
                        lambda s: setattr(now, 't', now.t + s))
    return now


def _robot(at='B5', yaw=0.0, blocked=lambda: False):
    """at 에 서서 cmd_vel 대로 움직이는 로봇."""
    c, log = _ctrl(0.0)
    c.road, (c.x, c.y), c.yaw = GRAPH, GRAPH.nodes[at], yaw
    c.dead_ends, c.person_limit, c.person_stop = {'H1', 'H2', 'H3'}, 30.0, False
    c.follow_check = False
    c.no_progress_sec, c.no_progress_dist, c.no_progress_yaw = 20.0, 0.03, 0.2
    c.md_turn_timeout, c.md_lost = 20.0, False
    c._md_lost = lambda: ''
    c.yaws, c.states = [], []
    dt = 0.05

    def drive(m):
        c.yaw = mcm.wrap(c.yaw + m.angular.z * dt)
        c.x += m.linear.x * math.cos(c.yaw) * dt
        c.y += m.linear.x * math.sin(c.yaw) * dt
        c.odom = (c.x, c.y, c.yaw)
        c.yaws.append(c.yaw)
        c.states.append(c.nav_state)

    def rotate(err, tol, step, w_min):
        if abs(err) <= tol:
            return False
        c.yaw = mcm.wrap(c.yaw + math.copysign(min(abs(err), 0.05), err))
        c.yaws.append(c.yaw)
        return True

    c.odom, c._rotate = (c.x, c.y, c.yaw), rotate
    c.pub_cmd = types.SimpleNamespace(publish=drive)
    c._rear_blocked = blocked
    c._step_toward = types.MethodType(mcm.MobileController._step_toward, c)
    c._progress_watch = types.MethodType(
        mcm.MobileController._progress_watch, c)
    return c, log


@pytest.mark.parametrize('front,nxt', [('B5', 'B4'), ('A5', 'A4')])
@pytest.mark.parametrize('deg', [0, 90, -90, 60])
def test_backs_up_facing_the_home(front, nxt, deg):
    """어느 쪽을 보고 있든 홈을 등지지 않고 후진한다."""
    c, _ = _robot(front, math.radians(deg))
    res, _ = _run(c, [_wp(front), _wp(nxt)], 'YIELD')
    assert res.success and res.reached_index == 1
    assert max(abs(y) for y in c.yaws) <= math.radians(abs(deg) + 1)
    assert abs(c.yaw) < 0.2 and abs(c.x - _wp(nxt).x) < 0.02
    assert not [k for k in c.calls if k[0] == 'nav2']


def test_blocked_rear_never_turns_round(clock):
    """뒤가 계속 막히면 6초 뒤에도 돌지 않고, 30초 뒤 경로를 돌려준다."""
    c, log = _robot(blocked=lambda: True)
    t0 = clock.t
    res, gh = _run(c, [_wp('B5'), _wp('B4')], 'YIELD')
    assert gh.end == 'abort' and res.reason == 'NAV2_FAILED'
    assert res.reached_index == 0 and 30.0 <= clock.t - t0 < 31.0
    assert set(c.yaws) == {0.0} and 'YIELD' not in c.states
    assert (c.x, c.y) == GRAPH.nodes['B5']
    assert not any('turning round' in s for s in log.lines)
    assert not [k for k in c.calls if k[0] == 'nav2']


def test_goes_on_when_the_rear_clears(clock):
    """10초 막혔다 풀리면 그대로 후진해 끝낸다."""
    t0 = clock.t
    c, _ = _robot(blocked=lambda: clock.t - t0 < 10.0)
    res, _ = _run(c, [_wp('B5'), _wp('B4')], 'YIELD')
    assert res.success and max(map(abs, c.yaws)) < 0.05


def test_one_node_route_from_midway_backs_up():
    """구간 중간에서 다시 보낸 한 노드 경로도 후진한다."""
    c, _ = _robot()
    c.x -= 0.03
    res, _ = _run(c, [_wp('B4')], 'YIELD')
    assert res.success and max(map(abs, c.yaws)) < 0.05


def test_other_yield_still_turns_round_after_six_seconds(clock):
    """홈 옆이 아닌 비켜 서기는 전처럼 6초 뒤 돌아서 간다."""
    t0 = clock.t
    c, log = _robot('B3', blocked=lambda: clock.t - t0 < 60.0)
    res, _ = _run(c, [_wp('B3'), _wp('B2')], 'YIELD')
    assert res.success and any('turning round' in s for s in log.lines)


@pytest.mark.parametrize('front,start,side', [
    ('B5', 'B4', 'C3'), ('A5', 'A4', 'C3')])
def test_yield_into_the_front_node_goes_in_forwards(front, start, side):
    """홈 앞 자리를 거쳐 비켜 설 때 등을 홈 쪽으로 두고 들어가지 않는다."""
    c, _ = _robot(start, math.pi)
    seen = []

    def nav2(key, x, y, rev):
        seen.append((rev, x, y))
        c.yaw = math.atan2(y - c.y, x - c.x)
        c.x, c.y = x, y
        return True

    c._nav2_segment = nav2
    res, _ = _run(c, [_wp(start), _wp(front), _wp(side)], 'YIELD')
    assert res.success
    assert seen[0] == (False, *GRAPH.nodes[front])


def test_pocket_at_the_front_node_goes_in_forwards():
    """들렀다 되돌아 나올 자리가 홈 앞이면 뒤로 들어가지 않는다."""
    c, _ = _robot('B4', math.pi)
    seen = []

    def nav2(key, x, y, rev):
        seen.append(rev)
        c.yaw = math.atan2(y - c.y, x - c.x)
        c.x, c.y = x, y
        return True

    c._nav2_segment = nav2
    _run(c, [_wp('B4'), _wp('B5'), _wp('B4')])
    assert seen[0] is False


@pytest.mark.parametrize('how', ['estop', 'cancel', 'newer'])
def test_stops_at_once_while_backing(how, clock):
    """후진 중 비상 정지·취소·새 경로면 돌지 않고 바로 멈춘다."""
    c, _ = _robot()

    def blocked():
        if c.x < 1.45:
            c.estop = how == 'estop'
            c.cur.is_cancel_requested = how == 'cancel'
            c.cur = object() if how == 'newer' else c.cur
        return False

    c._rear_blocked = blocked
    res, _ = _run(c, [_wp('B5'), _wp('B4')], 'YIELD')
    assert not res.success and 1.43 < c.x < 1.45
    assert max(map(abs, c.yaws)) < 0.05
    assert res.reason == {'estop': 'E_STOP', 'cancel': 'CANCELED',
                          'newer': 'PREEMPTED'}[how]


@pytest.mark.parametrize('deg,to', [(-90, 'A5'), (90, 'B5')])
def test_c3_half_turn_passes_the_home_side(deg, to):
    """C3 에서 반대쪽으로 갈 때 홈 쪽(0도)을 거쳐 돈다."""
    c, _ = _robot('C3', math.radians(deg))
    res, _ = _run(c, [_wp('C3'), _wp(to)])
    assert res.success and max(map(abs, c.yaws)) <= math.radians(90)
    assert min(map(abs, c.yaws)) < math.radians(6)


def test_c3_turn_that_fails_gives_the_route_back():
    """돌지 못하면 다른 쪽으로 돌지 않고 경로를 돌려준다."""
    c, _ = _robot('C3', math.radians(-90))
    c._rotate = lambda *a: True
    res, gh = _run(c, [_wp('C3'), _wp('A5')])
    assert gh.end == 'abort' and res.reason == 'NAV2_FAILED'
    assert not [k for k in c.calls if k[0] == 'nav2']
