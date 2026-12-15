"""OD+ID 플래너(od_id) 확인.

두 로봇이 마주 올 때 충돌 없는 해를 내는지, 만나지 않는 로봇을 묶지
않는지, 같은 비용의 다른 길이 있으면 묶지 않고 피하는지, 고정 예약·막힌
노드·계속 머무는 목적지를 지키는지, 해가 없거나 한도에 걸리면 None 을
돌려주는지 본다. 비용이 cbs·mstar 와 같은지는 test_coupled_planners.py.
ROS 없이 실행된다.

    cd ~/frybot_ws && source install/setup.bash
    python3 -m pytest src/frybot/frybot_control/test -q
"""
# [수정 2026-12-15] 작업 지시 56: 신규
import math
import types

import pytest

from frybot_control.planners.base import INF
from frybot_control.planners.base import PlanRequest
from frybot_control.planners.base import ReservationTable
from frybot_control.planners.cbs import CbsPlanner
from frybot_control.planners.od_id import OdIdPlanner

DT = 0.5  # 시간 격자 한 칸(초)
T0 = 10.0  # 계획 시작 시각(초)
SPEED = 0.1  # 계획 속도(m/s). 0.1 m 구간이 두 칸


def _graph(edges: str):
    """구간이 모두 0.1 m 인 작은 로드맵. 예: 'ab bc'."""
    adj = {}
    for a, b in edges.split():
        adj.setdefault(a, []).append((b, 0.1))
        adj.setdefault(b, []).append((a, 0.1))

    def sp_from(src):
        dist, todo = {src: 0.0}, [src]
        for u in todo:
            for w, d in adj[u]:
                if w not in dist:
                    dist[w] = dist[u] + d
                    todo.append(w)
        return dist

    return types.SimpleNamespace(
        nodes=dict.fromkeys(adj), adj=adj, conflict={}, sp_from=sp_from)


# 한 줄 통로 a-b-c-d, 가운데 c 옆에 비켜 설 자리 s
LANE = 'ab bc cd cs'


def _req(rid, start, goal, hold=5.0, **kw) -> PlanRequest:
    return PlanRequest(rid, start, goal, T0, SPEED, goal_hold=hold, **kw)


def _ticks(steps, hold):
    """칸 -> 점유 노드(락 규칙). 끝없이 머물면 200칸까지."""
    occ = {}
    for i, s in enumerate(steps):
        t0 = steps[i - 1].depart if i else s.arrive
        t1 = (steps[i + 1].arrive if i + 1 < len(steps)
              else s.arrive + min(hold, 100.0))
        for k in range(round((t0 - T0) / DT), math.ceil((t1 - T0) / DT)):
            occ.setdefault(k, set()).add(s.node)
    return occ


def _assert_valid(graph, reqs, plans):
    """출발·도착, 막힌 노드, 로봇끼리의 점유를 확인한다."""
    occ = []
    for r in reqs:
        p = plans[r.robot_id]
        assert p[0].node == r.start and p[-1].node == r.goal
        assert not {s.node for s in p[1:]} & r.blocked
        occ.append(_ticks(p, r.goal_hold))
    for i, a in enumerate(occ):
        for b in occ[i + 1:]:
            for k in a.keys() & b.keys():
                assert not a[k] & b[k], f'{k}번째 칸에서 충돌'


def _cost(plans):
    return sum(p[-1].arrive - T0 for p in plans.values())


def _solve(graph, reqs, table=None, **kw):
    planner = OdIdPlanner(**{'time_limit': 20.0, **kw})
    plans = planner.plan_joint(graph, reqs, table or ReservationTable())
    return plans, planner.last_stats


def test_head_on_is_conflict_free():
    """한 줄 통로에서 마주 오면 한 대가 비켜 서고 충돌이 없음."""
    g = _graph(LANE)
    reqs = [_req('p1', 'a', 'd'), _req('p2', 'd', 'a')]
    plans, stats = _solve(g, reqs)
    assert stats['result'] == 'ok' and stats['max_group'] == 2
    _assert_valid(g, reqs, plans)
    assert 's' in {s.node for p in plans.values() for s in p}


def test_independent_robots_stay_apart():
    """만나지 않는 로봇은 혼자 계획한 비용 그대로, 그룹 크기 1."""
    g = _graph('ab bc de ef')
    reqs = [_req('p1', 'a', 'c'), _req('p2', 'f', 'd')]
    plans, stats = _solve(g, reqs)
    alone = {r.robot_id: CbsPlanner().plan(g, r, ReservationTable())
             for r in reqs}
    assert _cost(plans) == pytest.approx(_cost(alone))
    assert stats['max_group'] == 1


def test_same_cost_detour_avoids_merge():
    """비용이 같은 다른 길이 있으면 그 길로 피하고 묶지 않음."""
    # a -> d 는 b 와 c 로 갈 수 있고 비용이 같음. p2 는 b 에 계속 머묾
    g = _graph('ab bd ac cd')
    reqs = [_req('p1', 'a', 'd'), _req('p2', 'b', 'b', hold=INF)]
    plans, stats = _solve(g, reqs)
    _assert_valid(g, reqs, plans)
    assert [s.node for s in plans['p1']] == ['a', 'c', 'd']
    assert stats['max_group'] == 1


def test_static_reservation_is_kept():
    """다른 로봇이 예약한 노드는 예약이 끝날 때까지 들어가지 않음."""
    g = _graph('ab bc')
    table = ReservationTable(pad=0.0)
    table.add('b', T0, T0 + 4.0, 'other')
    plans, _ = _solve(g, [_req('p1', 'a', 'c')], table)
    assert plans['p1'][0].depart >= T0 + 4.0
    assert plans['p1'][-1].arrive == pytest.approx(T0 + 6.0)


def test_blocked_node_is_not_used():
    """막힌 노드는 돌아가고, 돌아갈 길이 없으면 None."""
    req = _req('p1', 'a', 'd', blocked=frozenset('b'))
    plans, _ = _solve(_graph('ab bd ac ce ed'), [req])
    assert [s.node for s in plans['p1']] == ['a', 'c', 'e', 'd']
    plans, stats = _solve(_graph('ab bd'), [req])
    assert plans is None and stats['result'] == 'none'


def test_endless_hold_is_passed_before_arrival():
    """목적지에 계속 머무는 로봇은 다른 로봇이 지나간 뒤 도착함."""
    g = _graph('ab bc')
    reqs = [_req('p1', 'b', 'b', hold=INF), _req('p2', 'a', 'c')]
    # p1 이 b 를 비켜 줄 곳(c 는 p2 의 목적지, 다른 곳 없음)이 없음
    plans, stats = _solve(g, reqs, horizon=30)
    assert plans is None and stats['result'] == 'none'
    g = _graph('ab bc bs')               # s 로 비켰다가 돌아오면 됨
    plans, _ = _solve(g, reqs)
    _assert_valid(g, reqs, plans)


def test_start_conflict_before_departure():
    """아직 떠나지 못하는 두 로봇의 출발 노드가 겹치면 None."""
    g = _graph('ab bc')
    reqs = [_req('p1', 'a', 'b'), _req('p2', 'c', 'c'), _req('p3', 'c', 'c')]
    reqs[1].t0 = reqs[2].t0 = T0 + 2.0
    assert _solve(g, reqs)[0] is None


def test_time_limit_returns_none():
    """한도에 걸리면 None, 기록에 limit."""
    g = _graph(LANE)
    reqs = [_req('p1', 'a', 'd'), _req('p2', 'd', 'a')]
    plans, stats = _solve(g, reqs, time_limit=0.0)
    assert plans is None and stats['result'] == 'limit'


def test_single_plan_is_same_as_cbs():
    """혼자 다시 계획하는 plan() 은 cbs 와 같음."""
    g = _graph(LANE)
    req = _req('p1', 'a', 'd')
    table = ReservationTable()
    table.add('c', T0, T0 + 3.0, 'other')
    assert OdIdPlanner().plan(g, req, table) == \
        CbsPlanner().plan(g, req, table)
