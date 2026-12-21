"""옆 홈에 로봇이 있으면 다음 자리까지 후진한 뒤 도는지(작업 지시 94).

[수정 2026-12-21] 작업 지시 94(T-153): 신규.
"""
import math

import pytest

from frybot_control.layout import Graph
from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel

# 홈 앞 자리, 옆 홈, 후진해 갈 자리, C3 에서 등이 홈 앞 자리로 향하는 방향(도)
SIDES = [('B5', 'H1', 'B4', 90), ('A5', 'H3', 'A4', -90)]


@pytest.fixture(autouse=True)
def _v08(monkeypatch):
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v08')


class _World(MockFleet):
    """보낸 경로를 남기고, 끊김을 흉내 낼 수 있는 모의."""

    def __init__(self, places, yaws=None):
        ids = [f'pinky{i + 1}' for i in range(len(places))]
        super().__init__(ids, TimeModel('ideal', 0.08), dt=0.1, pv_base=0,
                         scheduler='min_cost_eta_rh', planner='ccbs')
        self.core.auto_home = False
        self.routes, self.cut = [], set()
        status = self.core.on_robot_status
        self.core.on_robot_status = (
            lambda rid, *a, **k: None if rid in self.cut
            else status(rid, *a, **k))
        for rid, node in zip(ids, places, strict=True):
            self.place(rid, node)
        for rid, deg in (yaws or {}).items():
            self.bots[rid].yaw = math.radians(deg)
        self.run(0.5)

    def send_route(self, rid, task_id, pv, mode, visit_id, steps):
        """보낸 경로를 남긴다."""
        self.routes.append((rid, mode, [s.node for s in steps]))
        super().send_route(rid, task_id, pv, mode, visit_id, steps)

    def run(self, sec):
        """sec 초 돌린다."""
        for _ in range(round(sec / self.dt)):
            self.step()

    def until(self, cond, limit=120.0):
        """cond() 가 참이 될 때까지 돌린다."""
        end = self.t + limit
        while not cond():
            assert self.t < end, '시간 초과'
            self.step()

    def go(self, rid, node):
        """이동을 시키고 임무를 돌려준다."""
        ok, why = self.core.command('MOVE_TO_VERTEX', rid, node)
        assert ok, why
        return next(t for t in reversed(list(self.core.tasks.values()))
                    if t.robot_id == rid)

    def sent(self, rid):
        """그 로봇에게 보낸 (모드, 노드들)."""
        return [(m, n) for r, m, n in self.routes if r == rid]

    def logs(self, result):
        """BACK_HOLD 기록."""
        return [e for e in self.events if e['event'] == 'BACK_HOLD'
                and e['result'] == result]


@pytest.mark.parametrize('front,home,nxt,_', SIDES)
def test_backs_to_the_next_node_then_turns(front, home, nxt, _):
    """옆 홈이 차 있으면 후진 두 노드 뒤에 나머지를 보내고 자리를 잡는다."""
    w = _World([front, home])
    r = w.core.robots['pinky1']
    task = w.go('pinky1', nxt[0] + '2')
    w.until(lambda: w.sent('pinky1'))
    w.until(lambda: r.heading == nxt)
    assert w.sent('pinky1')[-1] == ('YIELD', [front, nxt])
    assert abs(w.bots['pinky1'].yaw) < 0.01  # 홈을 본 채
    assert not r.yield_to and r.pending_goal is None and r.mode == 'NORMAL'
    w.until(lambda: r.node == nxt)
    # 도는 동안 떠나온 자리와 C3 은 다른 로봇에 주지 않음
    assert {w.core.locks.get(n) for n in (front, 'C3')} == {'pinky1'}
    assert w.sent('pinky1')[-1][0] == 'NORMAL'
    assert w.sent('pinky1')[-1][1][0] == nxt
    w.until(lambda: task.state == 'DONE')
    assert 'pinky1' not in (w.core.locks.get(front), w.core.locks.get('C3'))
    assert not w.core.clear.holds and len(w.logs('RELEASE')) == 1
    # 비켜 서기로 세지 않음
    assert w.core.m['retreats'] == 0 == w.core.m['yields']


@pytest.mark.parametrize('places,yaw', [
    (['B5', 'H2'], 0), (['B5', 'H1'], 180), (['C3', 'H2'], 0)])
def test_leaves_as_before(places, yaw):
    """옆 홈이 비었거나, 이미 갈 쪽을 보거나, 등질 일이 없으면 그대로."""
    w = _World(places, {'pinky1': yaw})
    task = w.go('pinky1', 'B3')
    w.until(lambda: task.state == 'DONE')
    assert not w.logs('BACK') and {m for m, _ in w.sent('pinky1')} == {
        'NORMAL'}


def test_ends_at_the_next_node():
    """목적지가 다음 자리면 후진으로 끝나고 돌지 않으며 자리도 놓는다."""
    w = _World(['B5', 'H1'])
    task = w.go('pinky1', 'B4')
    w.until(lambda: task.state == 'DONE')
    w.run(1.5)
    assert w.sent('pinky1')[-1] == ('YIELD', ['B5', 'B4'])
    assert w.core.locks.get('B5') is None and not w.core.clear.holds


def test_parked_robot_cannot_leave_meanwhile():
    """후진하는 동안 홈 로봇에 임무가 와도 B5 는 회전이 끝난 뒤에 준다."""
    w = _World(['B5', 'H1'])
    first = w.go('pinky1', 'B2')
    w.until(lambda: w.logs('BACK'))
    second = w.go('pinky2', 'A3')
    while w.core.clear.holds:
        assert w.core.robots['pinky2'].heading != 'B5'
        assert w.core.locks.get('B5') == 'pinky1'
        w.step()
    w.until(lambda: first.state == second.state == 'DONE')


def test_standing_neighbour_facing_us_is_frozen():
    """C3 로봇의 등이 이쪽이 아니면 움직이지 않게 하고 나간다."""
    w = _World(['B5', 'H1', 'C3'], {'pinky3': -90})
    first = w.go('pinky1', 'B2')
    w.bots['pinky1'].yaw = math.radians(-90)
    second = w.go('pinky3', 'A3')
    while w.core.clear.holds or not w.logs('BACK'):
        if w.core.clear.holds.get('pinky1') \
                and w.core.clear.holds['pinky1'].stage == 'BACK' \
                and w.core.clear.holds['pinky1'].frozen:
            assert not w.core.robots['pinky3'].heading
        w.step()
    w.until(lambda: first.state == second.state == 'DONE')


@pytest.mark.parametrize('front,home,nxt,tail', SIDES)
def test_neighbour_with_its_tail_here_is_asked_to_move(front, home, nxt, tail):
    """등이 이쪽인 C3 로봇은 비키게 하고, 그동안 돌지 않고 기다린다."""
    w = _World([front, home, 'C3'], {'pinky1': -tail, 'pinky3': tail})
    task = w.go('pinky1', nxt[0] + '2')
    r3 = w.core.robots['pinky3']
    while r3.node == 'C3':
        assert w.core.robots['pinky1'].heading == ''
        assert w.t < 60.0, '서로 기다림'
        w.step()
    assert w.logs('WAIT') and w.logs('ASK')
    w.until(lambda: task.state == 'DONE')
    assert ('YIELD', [front, nxt]) in w.sent('pinky1')


def test_neighbour_that_wants_our_node_does_not_deadlock():
    """C3 로봇이 B5 로 오려 하고 등도 이쪽이어도 둘 다 끝낸다."""
    w = _World(['B5', 'H1', 'C3'], {'pinky1': -90, 'pinky3': 90})
    first, second = w.go('pinky1', 'A2'), w.go('pinky3', 'B5')
    w.until(lambda: first.state == second.state == 'DONE', 200.0)
    assert ('YIELD', ['B5', 'B4']) in w.sent('pinky1')


def test_neighbour_that_cannot_move_keeps_us_waiting():
    """C3 로봇이 비킬 수 없으면(비상 정지) 돌지 않고 계속 기다린다."""
    w = _World(['B5', 'H1', 'C3'], {'pinky1': -90, 'pinky3': 90})
    w.core.robots['pinky3'].estop = True
    status = w.core.on_robot_status
    w.core.on_robot_status = lambda rid, *a, **k: (
        status(rid, *a, **k),
        setattr(w.core.robots['pinky3'], 'estop', True))
    w.go('pinky1', 'B2')
    w.run(40.0)
    assert w.core.robots['pinky1'].node == 'B5'
    assert not w.core.robots['pinky1'].heading and not w.logs('BACK')


def test_retreat_from_the_node_is_not_replanned_midway():
    """홈에 못 들어가 물러서는 후진도 끝날 때까지 새 경로를 보내지 않는다."""
    w = _World(['B5', 'H1'])
    w.go('pinky1', 'H1')
    r = w.core.robots['pinky1']
    w.until(lambda: w.logs('BACK'))
    w.run(0.3)
    n = len(w.sent('pinky1'))
    assert w.sent('pinky1')[-1][0] == 'YIELD' and r.pending_goal
    w.go('pinky2', 'B5')
    w.core._start_move(r, 'H1', 'NORMAL')
    while r.node != 'B4':
        assert len(w.sent('pinky1')) == n
        w.step()


def test_new_goal_waits_for_the_end_of_the_reverse():
    """후진 중 목적지가 바뀌면 다음 자리에 닿은 뒤에 새 경로를 보낸다."""
    w = _World(['B5', 'H1'])
    w.go('pinky1', 'B2')
    r = w.core.robots['pinky1']
    w.until(lambda: r.heading == 'B4')
    n = len(w.routes)
    assert w.core._start_move(r, 'A4', 'NORMAL')
    while r.node != 'B4':
        assert len(w.routes) == n
        w.step()
    w.until(lambda: r.node == 'A4' or r.heading == 'A4', 60.0)
    w.until(lambda: not w.core.clear.holds)


@pytest.mark.parametrize('x', [1.45, 1.425, 1.40, 1.30])
def test_stop_midway_keeps_the_nodes_and_never_turns_there(x):
    """구간 중간에 서면 자리를 쥐고 있다가, 등지면 안 되는 곳이면 후진한다.

    B5 에서 6 cm 안이면 B5 부터 다시 시작하고(홈을 본 채 앞으로 맞춤), 더
    나왔으면 5 cm 넘게 떨어져 그 자리에서 돌아도 된다.
    """
    w = _World(['B5', 'H1'])
    task = w.go('pinky1', 'B2')
    r = w.core.robots['pinky1']
    w.until(lambda: r.heading == 'B4' and w.bots['pinky1'].x < x)
    w.bots['pinky1'].route = None  # 로봇이 멈추고 경로를 돌려줌
    w.core.on_route_result('pinky1', r.plan_version, False, 'NAV2_FAILED', 0)
    w.run(1.0)
    assert w.core.locks.get('B5') == w.core.locks.get('C3') == 'pinky1'
    n = len(w.sent('pinky1'))
    at = w.bots['pinky1'].x
    w.until(lambda: w.core.robots['pinky1'].heading == ''
            or len(w.sent('pinky1')) > n)
    w.until(lambda: task.state == 'DONE')
    again = w.sent('pinky1')[n:]
    g = w.core.graph
    if g.nodes['B5'][0] - at <= w.core.off_node_dist:
        assert again[0] == ('NORMAL', ['B5', 'B4', 'B3', 'B2'])
        assert again[1] == ('YIELD', ['B5', 'B4'])
    else:
        assert not g.home_behind(at, g.nodes['B5'][1], *g.nodes['B4'])
        assert again[0] == ('NORMAL', ['B4', 'B3', 'B2'])
    assert not w.core.clear.holds


def test_lost_robot_keeps_the_nodes():
    """후진 중 끊기면 자리를 그대로 잡아 둔다."""
    w = _World(['B5', 'H1'])
    w.go('pinky1', 'B2')
    w.until(lambda: w.core.robots['pinky1'].heading == 'B4')
    w.cut.add('pinky1')
    w.bots['pinky1'].route = None
    w.run(20.0)
    assert not w.core.robots['pinky1'].online
    assert w.core.locks.get('B5') == w.core.locks.get('C3') == 'pinky1'


def test_guide_leaves_as_before():
    """안내는 이미 손님을 앞에 두고 후진하므로 바꾸지 않는다."""
    w = _World(['B5', 'H1'])
    tid = w.core.submit_task('GUIDE', table_id=1)
    w.until(lambda: w.core.tasks[tid].state == 'DONE', 200.0)
    rid = w.core.tasks[tid].robot_id
    assert ('GUIDE', ['B5']) in w.sent(rid) or rid
    guide = [n for m, n in w.sent(rid) if m == 'GUIDE' and len(n) > 1]
    assert guide and guide[0][0] == 'B5'


@pytest.mark.parametrize('at,yaw,to,first', [
    ('C3', -90, 'A5', 0), ('C3', 90, 'B5', 0), ('C3', 0, 'A5', None),
    ('B5', 90, 'B4', None), ('B4', 0, 'B3', None), ('H1', 0, 'B5', None)])
def test_turn_via_passes_the_home_side(at, yaw, to, first):
    """C3 에서 ±90도 사이를 돌 때만 홈 쪽(0도)을 먼저 본다."""
    g = Graph('test_map_v08')
    via = g.turn_via(*g.nodes[at], math.radians(yaw), *g.nodes[to])
    assert via is None if first is None else abs(via - first) < 0.1


def test_home_behind_comes_from_the_map():
    """등지게 되는 홈은 지도에서 찾고, 5 cm 넘게 나오면 없다."""
    g = Graph('test_map_v08')
    x, y = g.nodes['B5']
    assert g.home_behind(x, y, *g.nodes['B4']) == 'H1'
    assert g.home_behind(x, y, *g.nodes['C3']) == ''
    assert g.home_behind(x - 0.055, y, *g.nodes['B4']) == ''
    assert g.home_behind(*g.nodes['A5'], *g.nodes['A4']) == 'H3'
    assert Graph('').home_behind(x, y, 0.0, y) == ''
