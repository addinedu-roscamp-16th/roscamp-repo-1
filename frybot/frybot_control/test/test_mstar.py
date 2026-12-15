"""M* 플래너(planners/mstar.py) 확인.

마주 오는 로봇의 해에 충돌이 없는지, 만나지 않는 로봇을 묶지 않는지,
작은 문제에서 cbs 와 비용이 같은지(한도 해제), 고정 예약·막힌 노드·무한
점유를 지키는지, 해가 없거나 한도에 걸리면 None 인지. ROS 없이 실행된다.

    cd ~/frybot_ws && source install/setup.bash
    python3 -m pytest src/frybot/frybot_control/test/test_mstar.py -q
"""
# [수정 2026-12-15] 작업 지시 56: 신규
import heapq
import os

import pytest

os.environ['FRYBOT_MAP_ID'] = ''           # 가상 매장 도면(proto)

from frybot_control.layout import Graph  # noqa: E402
from frybot_control.planners.base import INF  # noqa: E402
from frybot_control.planners.base import PlanRequest  # noqa: E402
from frybot_control.planners.base import ReservationTable  # noqa: E402
from frybot_control.planners.cbs import CbsPlanner  # noqa: E402
from frybot_control.planners.mstar import MstarPlanner  # noqa: E402

DT = 0.5  # 시간 격자 한 칸(초)
T0 = 10.0  # 계획 시작 시각(초)


class _Map:
    """작은 로드맵 대역(adj, conflict, sp_from 만 있음).

    Args:
        edges: (노드, 노드, 길이 m) 목록. 양방향.
        near: 동시에 점유할 수 없는 가까운 노드 쌍 목록.
    """

    def __init__(self, edges, near=()):
        self.adj = {}
        for a, b, d in edges:
            self.adj.setdefault(a, []).append((b, d))
            self.adj.setdefault(b, []).append((a, d))
        self.nodes = {n: (0.0, 0.0) for n in self.adj}
        self.conflict = {n: set() for n in self.adj}
        for a, b in near:
            self.conflict[a].add(b)
            self.conflict[b].add(a)

    def sp_from(self, src):
        """src 에서 각 노드까지의 최단 거리(닿지 않는 노드는 없음)."""
        dist = {src: 0.0}
        pq = [(0.0, src)]
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist[u]:
                continue
            for v, w in self.adj[u]:
                if d + w < dist.get(v, INF):
                    dist[v] = d + w
                    heapq.heappush(pq, (d + w, v))
        return dist


def _corridor():
    """한 줄 통로 a-b-c-d-e 와 비켜설 자리 p(c 옆). b-c 는 3칸 걸림."""
    return _Map([('a', 'b', 0.5), ('b', 'c', 1.2), ('c', 'd', 0.5),
                 ('d', 'e', 0.5), ('c', 'p', 0.5)])


def _req(rid, start, goal, t0=T0, **kw):
    return PlanRequest(rid, start, goal, t0, 1.0, **kw)


def _table(graph):
    return ReservationTable(conflict=graph.conflict)


def _mstar():
    return MstarPlanner(time_limit=INF)


def _cbs():
    return CbsPlanner(max_nodes=10 ** 6, time_limit=120.0)


def _cost(plans, reqs):
    """비용: 로봇별 (도착 시각 - 출발 시각)의 합."""
    return sum(plans[r.robot_id][-1].arrive - r.t0 for r in reqs)


def _occupancy(steps, req, base, end):
    """경로의 칸별 점유 노드(락 규칙). cbs._Route.occupancy 와 같은 뜻."""
    occ = {}
    for i, s in enumerate(steps):
        t0 = steps[i - 1].depart if i else base
        if i + 1 < len(steps):
            t1 = steps[i + 1].arrive
        elif req.goal_hold == INF:
            t1 = base + end * DT
        else:
            t1 = s.arrive + req.goal_hold
        for k in range(round((t0 - base) / DT), round((t1 - base) / DT)):
            occ.setdefault(k, []).append(s.node)
    return occ


def _assert_valid(graph, plans, reqs, table=None):
    """경로가 요청을 지키고 서로 점유가 겹치지 않는지."""
    base = min(r.t0 for r in reqs)
    end = round((max(p[-1].arrive for p in plans.values()) - base) / DT) + 2
    for r in reqs:
        p = plans[r.robot_id]
        assert p[0].node == r.start and p[-1].node == r.goal
        assert all(a.arrive <= a.depart <= b.arrive
                   for a, b in zip(p, p[1:], strict=False))
        assert all(any(w == b.node for w, _ in graph.adj[a.node])
                   for a, b in zip(p, p[1:], strict=False))
        assert not {s.node for s in p[1:]} & r.blocked
    occ = {r.robot_id: _occupancy(plans[r.robot_id], r, base, end)
           for r in reqs}
    assert CbsPlanner._conflict(graph, occ) is None
    if table is not None:
        for r in reqs:
            for k, held in occ[r.robot_id].items():
                for n in held:
                    if n == r.start:  # 출발 노드는 grace 가 있음
                        continue
                    assert table.is_free(n, base + k * DT,
                                         base + (k + 1) * DT)


# 작은 문제: (설명, 요청 목록). 통로에서 마주치거나 순서를 정해야 함
SMALL = [
    ('마주 오는 두 대', [_req('r1', 'a', 'e'), _req('r2', 'e', 'a')]),
    ('한 대가 늦게 출발', [_req('r1', 'a', 'e'),
                           _req('r2', 'e', 'a', t0=T0 + 1.3)]),
    ('목적지에 계속 머묾', [_req('r1', 'a', 'd', goal_hold=INF),
                            _req('r2', 'b', 'e')]),
    ('같은 목적지, 점유 2초', [_req('r1', 'a', 'd', goal_hold=2.0),
                               _req('r2', 'e', 'd', goal_hold=2.0)]),
]


@pytest.mark.parametrize('reqs', [s[1] for s in SMALL],
                         ids=[s[0] for s in SMALL])
def test_cost_equals_cbs(reqs):
    """한도를 풀면 cbs 와 비용이 같고, 해에 충돌이 없음."""
    graph = _corridor()
    pl = _mstar()
    plans = pl.plan_joint(graph, reqs, _table(graph))
    ref = _cbs().plan_joint(graph, reqs, _table(graph))
    assert plans is not None and ref is not None
    assert pl.last_stats['result'] == 'ok'
    _assert_valid(graph, plans, reqs)
    assert _cost(plans, reqs) == pytest.approx(_cost(ref, reqs))


class _JointAStar(MstarPlanner):
    """모든 로봇이 늘 모든 행동을 시도하는 합동 A*(M* 의 비교 기준)."""

    @staticmethod
    def _neighbors(graph, robots, v, cset):
        return MstarPlanner._neighbors(
            graph, robots, v, frozenset(range(len(robots))))


# 세 대 문제: cbs 는 한도 안에 풀지 못해 합동 A* 와 비교
THREE = [
    ('세 대가 통로에서 만남', [_req('r1', 'a', 'e'), _req('r2', 'e', 'a'),
                               _req('r3', 'p', 'd')]),
    ('세 대, 늦은 출발과 무한 점유', [
        _req('r1', 'a', 'd', goal_hold=INF),
        _req('r2', 'e', 'b', t0=T0 + 0.7),
        _req('r3', 'p', 'e', goal_hold=1.0)]),
]


@pytest.mark.parametrize('reqs', [s[1] for s in SMALL + THREE],
                         ids=[s[0] for s in SMALL + THREE])
def test_cost_equals_joint_astar(reqs):
    """충돌한 로봇만 묶어도 전체를 묶은 합동 A* 와 비용이 같음."""
    graph = _corridor()
    pl = _mstar()
    plans = pl.plan_joint(graph, reqs, _table(graph))
    full = _JointAStar(time_limit=INF)
    ref = full.plan_joint(graph, reqs, _table(graph))
    assert plans is not None and ref is not None
    _assert_valid(graph, plans, reqs)
    _assert_valid(graph, ref, reqs)
    assert _cost(plans, reqs) == pytest.approx(_cost(ref, reqs))


def test_head_on_store_map(monkeypatch):
    """가상 매장에서 마주 오는 두 로봇: 해를 찾고 충돌이 없음."""
    # 앞선 시험이 실측 지도로 바꿔 두었어도 가상 매장 도면을 씀
    monkeypatch.setenv('FRYBOT_MAP_ID', '')
    graph = Graph()
    a, b = graph.resolve('ENTRANCE'), graph.resolve('DISH_RETURN')
    reqs = [PlanRequest('pinky1', a, b, T0, 0.08),
            PlanRequest('pinky2', b, a, T0, 0.08)]
    pl = MstarPlanner(time_limit=60.0)
    plans = pl.plan_joint(graph, reqs, _table(graph))
    assert plans is not None
    _assert_valid(graph, plans, reqs)
    assert pl.last_stats['max_group'] == 2


def test_independent_robots_not_coupled():
    """만나지 않는 로봇: 따로 계획한 경로와 같고 충돌 집합 0."""
    graph = _Map([('a', 'b', 0.5), ('b', 'c', 1.2),
                  ('x', 'y', 0.7), ('y', 'z', 0.5)])
    reqs = [_req('r1', 'a', 'c'), _req('r2', 'z', 'x', t0=T0 + 0.5)]
    pl = _mstar()
    plans = pl.plan_joint(graph, reqs, _table(graph))
    assert plans is not None
    cbs = CbsPlanner()
    for r in reqs:
        route = cbs._low(graph, r, _table(graph), frozenset(), T0)
        assert plans[r.robot_id] == cbs._steps(route, r, T0)
    assert pl.last_stats['max_group'] == 0
    assert pl.last_stats['result'] == 'ok'


def test_static_reservation_kept():
    """고정 예약(다른 로봇이 c 를 쓰는 시간)을 피하고 cbs 와 비용이 같음."""
    graph = _corridor()
    reqs = [_req('r1', 'a', 'e'), _req('r2', 'e', 'a')]

    def table():
        t = _table(graph)
        t.add('c', T0 + 1.0, T0 + 6.0, 'other')
        return t

    pl = _mstar()
    plans = pl.plan_joint(graph, reqs, table())
    ref = _cbs().plan_joint(graph, reqs, table())
    free = _mstar().plan_joint(graph, reqs, _table(graph))
    assert plans is not None and ref is not None
    _assert_valid(graph, plans, reqs, table())
    assert _cost(plans, reqs) == pytest.approx(_cost(ref, reqs))
    assert _cost(plans, reqs) > _cost(free, reqs)


def test_blocked_node_not_used():
    """막힌 노드(비켜설 자리 p)는 쓰지 않음. 길이 없으면 None."""
    graph = _corridor()
    block = frozenset({'p'})
    reqs = [_req('r1', 'a', 'd', blocked=block),
            _req('r2', 'd', 'e', blocked=block)]
    plans = _mstar().plan_joint(graph, reqs, _table(graph))
    assert plans is not None
    _assert_valid(graph, plans, reqs)
    # 통로를 막으면 목적지에 닿을 길이 없음
    cut = [_req('r1', 'a', 'e', blocked=frozenset({'c'}))]
    pl = _mstar()
    assert pl.plan_joint(graph, cut, _table(graph)) is None
    assert pl.last_stats['result'] == 'none'


def test_infinite_hold_kept():
    """계속 머무는 로봇의 목적 노드를 다른 로봇이 그 뒤에 지나지 않음."""
    graph = _corridor()
    reqs = [_req('r1', 'a', 'd', goal_hold=INF), _req('r2', 'b', 'e')]
    plans = _mstar().plan_joint(graph, reqs, _table(graph))
    assert plans is not None
    _assert_valid(graph, plans, reqs)
    stay = plans['r1'][-1].arrive
    passed = [s for s in plans['r2'] if s.node == 'd']
    assert passed and all(s.depart <= stay for s in passed)


def test_no_solution_returns_none():
    """비켜설 곳이 없는 통로에서 자리 바꾸기: 해가 없어 None."""
    graph = _Map([('a', 'b', 0.5), ('b', 'c', 0.5)])
    reqs = [_req('r1', 'a', 'c'), _req('r2', 'c', 'a')]
    pl = MstarPlanner(horizon=8, time_limit=INF)
    assert pl.plan_joint(graph, reqs, _table(graph)) is None
    assert pl.last_stats['result'] == 'none'


def test_time_limit_returns_none():
    """한도에 걸리면 None, 기록은 'limit'."""
    graph = _corridor()
    reqs = [_req('r1', 'a', 'e'), _req('r2', 'e', 'a')]
    pl = MstarPlanner(time_limit=0.0)
    assert pl.plan_joint(graph, reqs, _table(graph)) is None
    assert pl.last_stats['result'] == 'limit'


def test_single_plan_same_as_cbs():
    """한 대만 다시 계획하는 plan() 은 cbs 와 같음(대체 계획)."""
    graph = _corridor()
    req = _req('r1', 'a', 'e')
    assert (MstarPlanner().plan(graph, req, _table(graph))
            == CbsPlanner().plan(graph, req, _table(graph)))
