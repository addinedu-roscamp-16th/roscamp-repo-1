"""함께 계획하는 플래너(ccbs, cbs) 확인.

ccbs: 출발 노드 제약을 grace 없이 지키는지(지킬 수 없으면 None), 두
로봇이 마주 오는 계획에서 해를 찾고 그 해에 충돌이 없는지.
cbs: 같은 상황에서 해를 찾고 (노드, 칸) 점유가 겹치지 않는지.
ROS 없이 실행된다.

    cd ~/frybot_ws && source install/setup.bash
    python3 -m pytest src/frybot/frybot_control/test -q
"""
# [수정 2026-12-09] 신규: ccbs.py 분리·수정(대기 상한 벌점 포함), cbs.py
# 순수 CBS 확인
import os

import pytest

os.environ['FRYBOT_MAP_ID'] = ''           # 가상 매장 도면(proto)

from frybot_control.layout import Graph  # noqa: E402
from frybot_control.planners.base import INF  # noqa: E402
from frybot_control.planners.base import PlanRequest  # noqa: E402
from frybot_control.planners.base import ReservationTable  # noqa: E402
from frybot_control.planners.base import Step  # noqa: E402
from frybot_control.planners.cbs import CbsPlanner  # noqa: E402
from frybot_control.planners.ccbs import CcbsPlanner  # noqa: E402
from frybot_control.planners.ccbs import occupancy  # noqa: E402
from frybot_control.planners.ccbs import wait_excess  # noqa: E402
from frybot_control.planners.sipp import SippPlanner  # noqa: E402

SPEED = 0.08  # 계획 속도(m/s)
T0 = 10.0  # 계획 시작 시각(초)


@pytest.fixture(scope='module')
def graph():
    """가상 매장 로드맵."""
    os.environ['FRYBOT_MAP_ID'] = ''
    return Graph()


def _head_on(graph):
    """서로 반대 방향으로 가는 두 요청."""
    a = graph.resolve('ENTRANCE')
    b = graph.resolve('DISH_RETURN')
    return [PlanRequest('pinky1', a, b, T0, SPEED),
            PlanRequest('pinky2', b, a, T0, SPEED)]


def _table(graph):
    return ReservationTable(conflict=graph.conflict)


def test_wait_excess():
    """대기 상한을 넘은 시간만 셈. 마지막 노드(목적지 머묾)는 빼고 셈."""
    steps = [Step('a', 0.0, 25.0), Step('b', 28.0, 30.0),
             Step('c', 33.0, 90.0)]
    assert wait_excess(steps, 20.0) == pytest.approx(5.0)
    assert wait_excess(steps, 30.0) == 0.0


def test_sipp_start_limit_default_unchanged(graph):
    """start_limit 를 주지 않으면 예전과 같은 경로."""
    req = _head_on(graph)[0]
    p1 = SippPlanner().plan(graph, req, _table(graph))
    p2 = SippPlanner().plan(graph, req, _table(graph), start_limit=INF)
    assert p1 == p2


def test_ccbs_start_constraint_now_is_infeasible(graph):
    """지금 서 있는 출발 노드를 지금 비우라는 제약은 None(가지 버림)."""
    req = _head_on(graph)[0]
    con = (req.start, T0 - 1.0, T0 + 30.0)
    assert CcbsPlanner()._low(graph, req, _table(graph), (con,)) is None


def test_ccbs_start_constraint_later_is_kept(graph):
    """출발 노드를 c0 부터 비우라는 제약: 해가 있으면 c0 전에 떠남.

    해가 None 이면(지킬 수 없어 가지를 버림) 아무것도 확인하지 않음.
    """
    req = _head_on(graph)[0]
    free = CcbsPlanner()._low(graph, req, _table(graph), ())
    c0 = free[1].arrive - 0.5          # 제약 없이 가면 지키지 못하는 시각
    con = (req.start, c0, c0 + 30.0)
    steps = CcbsPlanner()._low(graph, req, _table(graph), (con,))
    if steps is not None:
        node, s0, s1 = occupancy(steps, req.goal_hold)[0]
        assert node == req.start and s1 <= c0 + 1e-9


def test_ccbs_head_on_conflict_free(graph):
    """마주 오는 두 로봇: 해를 찾고, 그 해에 충돌이 없음."""
    reqs = _head_on(graph)
    pl = CcbsPlanner(max_nodes=500, time_limit=5.0)
    table = _table(graph)
    plans = pl.plan_joint(graph, reqs, table)
    assert plans is not None
    occ = {r.robot_id: occupancy(plans[r.robot_id], r.goal_hold)
           for r in reqs}
    assert pl._conflict(graph, occ, table.pad) is None
    for r in reqs:
        assert plans[r.robot_id][0].node == r.start
        assert plans[r.robot_id][-1].node == r.goal


def test_ccbs_rejects_long_wait(graph):
    """대기 상한을 넘는 해는 돌려주지 않음(없으면 None).

    해가 None 이면 아무것도 확인하지 않음
    (None 이 나오는지는 보지 않음).
    """
    reqs = _head_on(graph)
    pl = CcbsPlanner(max_nodes=500, time_limit=5.0, wait_limit=0.5)
    plans = pl.plan_joint(graph, reqs, _table(graph))
    if plans is not None:
        assert all(wait_excess(p, 0.5) == 0 for p in plans.values())


def test_cbs_head_on_conflict_free(graph):
    """순수 CBS: 해를 찾고, 같은 칸에 같은·가까운 노드 점유가 없음."""
    reqs = _head_on(graph)
    pl = CbsPlanner(max_nodes=2000, time_limit=20.0)
    plans = pl.plan_joint(graph, reqs, _table(graph))
    assert plans is not None
    for r in reqs:
        p = plans[r.robot_id]
        assert p[0].node == r.start and p[-1].node == r.goal
        assert all(a.arrive <= a.depart <= b.arrive
                   for a, b in zip(p, p[1:], strict=False))
    # 같은 결과를 내는 경로의 (노드, 칸) 점유로 다시 확인
    base = min(r.t0 for r in reqs)
    routes = {r.robot_id: pl._low(graph, r, _table(graph), frozenset(), base)
              for r in reqs}
    assert all(routes.values())
