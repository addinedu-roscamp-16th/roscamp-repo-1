"""cbs, od_id, mstar 가 같은 문제에서 같은 비용을 내는지 확인.

세 플래너는 같은 시간 격자에서 같은 비용(도착 시각 - 출발 시각의 합)의
최적해를 구하므로, 한도를 풀면 비용이 모두 같아야 한다. 다르면 구현
오류이다. 해마다 점유 충돌과 고정 예약도 확인한다. ROS 없이 실행된다.

    cd ~/frybot_ws && source install/setup.bash
    python3 -m pytest src/frybot/frybot_control/test -q
"""
# [수정 2026-12-15] 작업 지시 56: 신규
import itertools
import os
import random

import pytest

os.environ['FRYBOT_MAP_ID'] = ''           # 가상 매장 도면(proto)

from frybot_control.layout import Graph  # noqa: E402
from frybot_control.planners import PLANNERS  # noqa: E402
from frybot_control.planners.base import INF  # noqa: E402
from frybot_control.planners.base import PlanRequest  # noqa: E402
from frybot_control.planners.base import ReservationTable  # noqa: E402
from frybot_control.planners.cbs import CbsPlanner  # noqa: E402
from frybot_control.planners.ccbs import occupancy  # noqa: E402
from frybot_control.planners.mstar import MstarPlanner  # noqa: E402
from frybot_control.planners.od_id import OdIdPlanner  # noqa: E402

EPS = 1e-6
NO_LIMIT = 120.0  # 시험이 끝나지 않는 것만 막는 벽시계 상한(초)
# cbs 는 충돌 트리가 커질 수 있어, 시간 대신 트리 노드 수로 끊어 PC 속도와
# 무관하게 같은 문제를 비교함. 이 안에 못 푼 문제는 비교에서 뺌
CBS_NODES = 400
SEEDS = range(40)


@pytest.fixture(scope='module')
def graph():
    """가상 매장 로드맵."""
    os.environ['FRYBOT_MAP_ID'] = ''
    return Graph('')


def _problem(graph, seed):
    """씨앗으로 정한 2~3대 문제(출발 시각·속도·머묾·고정 예약이 섞임)."""
    rng = random.Random(seed)
    names = sorted(graph.nodes)
    starts = []
    count = rng.choice((2, 2, 3))
    while len(starts) < count:
        x = rng.choice(names)
        if all(x != y and x not in graph.conflict[y] for y in starts):
            starts.append(x)
    reqs = [PlanRequest(f'pinky{i}', s, rng.choice(names),
                        10.0 + rng.choice((0.0, 0.0, 0.7, 2.3)),
                        rng.choice((0.072, 0.135)),
                        goal_hold=rng.choice((5.0, 1.2, INF)),
                        overhead=rng.choice((0.0, 2.27)))
            for i, s in enumerate(starts, 1)]
    table = ReservationTable(conflict=graph.conflict)
    for _ in range(rng.choice((0, 1, 3))):
        t = 10.0 + rng.random() * 30.0
        table.add(rng.choice(names), t, t + rng.choice((8.0, 20.0)), 'x')
    return reqs, table


def _assert_valid(graph, reqs, table, plans):
    """출발·도착, 고정 예약, 로봇끼리의 점유를 확인한다."""
    occ = {}
    for r in reqs:
        p = plans[r.robot_id]
        assert p[0].node == r.start and p[-1].node == r.goal
        occ[r.robot_id] = occupancy(p, r.goal_hold)
        for node, t0, t1 in occ[r.robot_id]:
            # 출발 노드는 이미 예약과 겹쳐도 물러날 시간을 줌(grace)
            assert node == r.start or table.is_free(node, t0 + EPS, t1 - EPS)
    for a, b in itertools.combinations(occ, 2):
        for na, a0, a1 in occ[a]:
            for nb, b0, b1 in occ[b]:
                if nb == na or nb in graph.conflict[na]:
                    assert min(a1, b1) - max(a0, b0) <= EPS


def _cost(reqs, plans):
    return sum(plans[r.robot_id][-1].arrive - r.t0 for r in reqs)


def test_registered():
    """두 비교용 플래너가 이름으로 등록되어 있고 공동 계획을 함."""
    for name in ('od_id', 'mstar'):
        assert PLANNERS[name].name == name
        # [수정 2026-12-15] 작업 지시 58: coordinated 단언 삭제(속성 없앰)
        assert PLANNERS[name].joint
    assert 'independent_astar' not in PLANNERS


def test_same_cost(graph):
    """작은 문제에서 세 플래너의 비용이 모두 같고 해가 규칙을 지킴."""
    compared = 0
    for seed in SEEDS:
        reqs, table = _problem(graph, seed)
        planners = (CbsPlanner(max_nodes=CBS_NODES, time_limit=NO_LIMIT),
                    OdIdPlanner(time_limit=NO_LIMIT),
                    MstarPlanner(time_limit=NO_LIMIT))
        # cbs 가 못 풀면 다른 둘도 돌리지 않음(해가 없는 문제일 수 있음)
        first = planners[0].plan_joint(graph, reqs, table)
        if first is None:
            continue
        found = [first] + [p.plan_joint(graph, reqs, table)
                           for p in planners[1:]]
        assert all(found), f'씨앗 {seed}: 해를 못 찾음'
        for plans in found:
            _assert_valid(graph, reqs, table, plans)
        costs = [_cost(reqs, p) for p in found]
        assert costs == pytest.approx([costs[0]] * 3), f'씨앗 {seed}'
        compared += 1
    assert compared >= 30
