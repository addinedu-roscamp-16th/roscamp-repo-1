"""CCBS: 연속 시간 충돌 기반 탐색 + SIPP 하위 탐색.

Continuous-time Conflict-Based Search (Andreychuk et al., AIJ 2022) on the
roadmap. The high level is CBS: plan every moving robot alone, find the first
pair of plans that need the same (or a too-close) node at overlapping times,
and branch on which robot keeps away. The low level is SIPP, so a constraint
is a time interval on a node, not a single time step.

CCBS 계열 공동 계획기. FleetCore._plan_joint 가 움직이는 로봇 전체의
요청을 plan_joint() 로 넘기고, None 이 오면 우선순위 SIPP(plan())로
혼자 다시 계획한다. 비용은 로봇별 (도착 시각 - t0) 의 합에 긴 대기
벌점을 더한 값(아래 [수정 2026-12-09] 대기 상한).

[수정 2026-12-09] cbs.py 에서 옮기고 고침(T-번호는 TROUBLESHOOTING 참고).
  - 충돌 판정과 제약을 같은 점유 규칙(base.py 의 락 규칙 + pad + 가까운
    노드)으로 맞춤. 전에는 한쪽 가지 제약이 충돌한 노드가 아닌 곳에
    걸리거나 확장 범위가 달라, 제약을 넣어도 같은 충돌이 다시 나왔음
  - 출발 노드 제약은 하위 SIPP 가 grace(3초)로 늘리지 않고 그대로
    지키게 함(SippPlanner.plan 의 start_limit). 지킬 수 없으면 그 가지는
    버림. 전에는 경로가 그대로인 가지를 계속 펼쳐 탐색 상한에 걸렸음

[수정 2026-12-09] 대기 상한(frybot 변형, 순수 CCBS 와 다름): 한 노드에서
계획상 기다리는 시간이 wait_limit(20초)를 넘으면 넘은 1초마다
wait_penalty(10초)를 비용에 더함(벌점 방식). 도착 시각 합만 줄이려고
한 대를 오래 세우는 해(v07 시드 28, 27초 대기)를 피하려는 것.
wait_penalty=0 이면 순수 CCBS 비용.
긴 대기 해는 허용하지 않음:
아래처럼 20초 넘는 대기 해는 거절하고, 다른 해가 없으면 None.

[수정 2026-12-09] 긴 대기 해 거절: 충돌 없는 해라도 wait_limit 를 넘는
대기가 있으면 바로 쓰지 않고 상한 안에서 다른 해를 더 찾음. 끝까지 없으면
None 을 돌려 관제가 SIPP 로 혼자 계획하게 함(v07 시드 28: 막다른 한 줄
통로에서 27초 대기 해만 남던 경우를 SIPP 쪽 처리로 넘김).
"""
import heapq
import itertools
import time

from .base import INF, PathPlanner, PlanRequest, ReservationTable, Step
from .sipp import SippPlanner

# 점유 한 칸: (노드, 시작 시각, 끝 시각). base.py 의 락 규칙을 따름
Occupancy = tuple[str, float, float]
# 제약 한 개: (노드, 시작 시각, 끝 시각) 동안 그 노드를 점유하지 않음
Constraint = tuple[str, float, float]


# [수정 2026-12-09] 대기 상한 벌점용
def wait_excess(steps: list[Step], limit: float) -> float:
    """경로에서 한 노드 대기가 limit 를 넘은 시간의 합(초).

    마지막 노드(목적지에 머무는 시간)는 대기로 보지 않는다.

    Args:
        steps: 경로.
        limit: 대기 상한(초).

    Returns:
        float: 넘은 시간의 합. 없으면 0.
    """
    return sum(max(0.0, s.depart - s.arrive - limit) for s in steps[:-1])


def occupancy(steps: list[Step], hold: float) -> list[Occupancy]:
    """경로가 노드를 점유하는 구간 목록(ReservationTable.add_plan 과 같음).

    노드 n[i] 는 n[i-1] 을 떠날 때부터 n[i+1] 에 닿을 때까지 점유한다.
    첫 노드는 도착(=계획 시작) 시각부터, 마지막 노드는 도착 + hold 까지.

    Args:
        steps: 경로.
        hold: 마지막 노드에 도착한 뒤 점유하는 시간(초). INF 가능.

    Returns:
        list[Occupancy]: 경로 순서대로 (노드, 시작, 끝).
    """
    out = []
    for i, s in enumerate(steps):
        t0 = steps[i - 1].depart if i > 0 else s.arrive
        t1 = steps[i + 1].arrive if i + 1 < len(steps) else s.arrive + hold
        out.append((s.node, t0, t1))
    return out


class CcbsPlanner(PathPlanner):
    """CCBS 플래너(PLANNERS['ccbs']).

    Args:
        max_nodes: 펼칠 수 있는 충돌 트리 노드 수 상한.
        time_limit: plan_joint 한 번의 벽시계 시간 상한(초).
        wait_limit: 한 노드 대기 상한(초). 넘으면 벌점.
        wait_penalty: 상한을 넘은 1초당 더하는 비용(초). 0 이면 끔.
    """

    name = 'ccbs'
    # [수정 2026-12-15] 작업 지시 58: coordinated 속성 삭제(base.py 참고)
    joint = True
    description = ('CCBS: 충돌 기반 탐색 + SIPP 하위 탐색 '
                   '(움직이는 로봇 전체를 함께 계획)')

    # [수정 2026-12-09] wait_limit, wait_penalty 추가(대기 상한 벌점)
    def __init__(self, max_nodes: int = 120, time_limit: float = 0.25,
                 wait_limit: float = 20.0, wait_penalty: float = 10.0):
        self.low = SippPlanner()  # 하위 탐색(로봇 한 대) 플래너
        self.max_nodes, self.time_limit = max_nodes, time_limit
        self.wait_limit, self.wait_penalty = wait_limit, wait_penalty

    def plan(self, graph, req, table):
        """로봇 한 대 계획(대체 경로). SippPlanner.plan 과 같다.

        Args:
            graph: 로드맵(layout.Graph).
            req: 계획 요청(PlanRequest).
            table: 다른 로봇의 예약표.

        Returns:
            list[Step] | None: 경로, 없으면 None.
        """
        return self.low.plan(graph, req, table)

    def _low(self, graph, req: PlanRequest, static: ReservationTable,
             cons: tuple[Constraint, ...]) -> list[Step] | None:
        """고정 예약에 이 로봇의 제약을 더해 SIPP 로 계획한다.

        제약은 이미 pad·가까운 노드를 반영한 구간이라 그 노드 하나에만
        그대로 넣는다(add_raw). 출발 노드 제약은 start_limit 로 넘겨
        grace 없이 지킨다.

        Args:
            graph: 로드맵.
            req: 이 로봇의 계획 요청.
            static: 함께 계획하지 않는 로봇들의 예약.
            cons: 이 로봇의 제약.

        Returns:
            list[Step] | None: 제약을 모두 지키는 경로, 없으면 None.
        """
        tb = static.copy()
        limit = INF
        for node, c0, c1 in cons:
            tb.add_raw(node, c0, c1, 'ccbs')
            if node == req.start and c1 > req.t0:
                if c0 <= req.t0:   # 지금 서 있는 노드를 지금 비울 수는 없음
                    return None
                limit = min(limit, c0)
        return self.low.plan(graph, req, tb, start_limit=limit)

    @staticmethod
    def _conflict(graph, occ: dict[str, list[Occupancy]], pad: float):
        """가장 이른 충돌 한 개.

        a 가 노드 na 를 [a0, a1], b 가 nb 를 [b0, b1] 점유할 때, na 와 nb 가
        같거나 가까운 노드이고 [a0 - pad, a1 + pad] 와 [b0, b1] 이 겹치면
        충돌이다. ReservationTable.add(+ pad, 가까운 노드) 와 같은 규칙.

        Args:
            graph: 로드맵(conflict: 가까운 노드 집합).
            occ: 로봇 -> 점유 목록.
            pad: 예약 앞뒤 여유(초).

        Returns:
            tuple | None: (시작 시각, a, (na, a0, a1), b, (nb, b0, b1)).
        """
        best = None
        for a, b in itertools.combinations(occ, 2):
            for (na, a0, a1) in occ[a]:
                near = graph.conflict.get(na, ())
                for (nb, b0, b1) in occ[b]:
                    if nb != na and nb not in near:
                        continue
                    if a0 - pad < b1 and b0 < a1 + pad:
                        t = max(a0 - pad, b0)
                        if best is None or t < best[0]:
                            best = (t, a, (na, a0, a1), b, (nb, b0, b1))
        return best

    def plan_joint(self, graph, reqs, static):
        """움직이는 로봇 전체를 함께 계획한다.

        Args:
            graph: 로드맵.
            reqs: list[PlanRequest]. 첫 항목이 계획을 요청한 로봇.
            static: 함께 계획하지 않는 로봇들의 예약.

        Returns:
            dict[str, list[Step]] | None: 로봇 -> 경로. 상한 안에 충돌
            없고 wait_limit 를 넘는 대기도 없는 해를 못 찾으면 None
            (호출한 쪽이 SIPP 로 혼자 계획).
        """
        t_start = time.perf_counter()  # time_limit 측정 시작(벽시계)
        pad = static.pad
        holds = {r.robot_id: r.goal_hold for r in reqs}
        by_id = {r.robot_id: r for r in reqs}
        plans = {}
        # 뿌리 노드: 제약 없이 각자 계획. 한 대라도 못 찾으면 실패
        for r in reqs:
            p = self._low(graph, r, static, ())
            if p is None:
                return None
            plans[r.robot_id] = p

        # [수정 2026-12-09] 도착 시각 합 + 대기 상한을 넘은 시간 x 벌점
        def cost(ps):
            return sum(p[-1].arrive - by_id[k].t0
                       + self.wait_penalty * wait_excess(p, self.wait_limit)
                       for k, p in ps.items())

        tie = itertools.count()  # 비용이 같을 때 먼저 넣은 노드부터
        root_cons = {r.robot_id: () for r in reqs}
        # 충돌 트리 노드: (비용 합, 순번, 로봇별 제약, 로봇별 경로)
        heap = [(cost(plans), next(tie), root_cons, plans)]
        n = 0
        while (heap and n < self.max_nodes
               and time.perf_counter() - t_start < self.time_limit):
            _, _, cons, plans = heapq.heappop(heap)
            n += 1
            occ = {k: occupancy(p, holds[k]) for k, p in plans.items()}
            c = self._conflict(graph, occ, pad)
            if c is None:
                # [수정 2026-12-09] 긴 대기 해는 거절하고 계속 찾음
                if all(wait_excess(p, self.wait_limit) == 0
                       for p in plans.values()):
                    return plans
                continue
            _, a, (na, a0, a1), b, (nb, b0, b1) = c
            # 가지 1: a 가 b 의 점유(+pad) 동안 na 를 비움
            # 가지 2: b 가 a 의 점유(+pad) 동안 nb 를 비움
            for who, con in ((a, (na, b0 - pad, b1 + pad)),
                             (b, (nb, a0 - pad, a1 + pad))):
                nc = dict(cons)
                nc[who] = cons[who] + (con,)
                p = self._low(graph, by_id[who], static, nc[who])
                if p is None:
                    continue   # 지킬 수 없는 제약: 이 가지는 해가 없음
                np_ = dict(plans)
                np_[who] = p
                heapq.heappush(heap, (cost(np_), next(tie), nc, np_))
        return None
