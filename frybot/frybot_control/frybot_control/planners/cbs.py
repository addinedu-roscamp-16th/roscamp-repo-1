"""CBS: 충돌 기반 탐색(Sharon et al., AIJ 2015), 시간 격자 A* 하위 탐색.

Classic Conflict-Based Search. Time is a grid of dt seconds. The low level is
space-time A* over (node, tick) states, the high level branches on the first
vertex conflict: two robots holding the same (or a too-close) node in the same
tick. A constraint forbids one robot one node in one tick. Edge (swap)
conflicts are covered because a robot that drives u -> w holds both u and w
for every tick of the drive (the lock rule of base.py). No SIPP here.

순수 CBS 비교용 플래너. 하위 탐색은 협조 A* 와 같은 시간 격자(기본 0.5초)
A* 이고, 제약은 (노드, 시각 칸) 하나씩이다. 연속 시간 구간 제약을 쓰는
CCBS(ccbs.py)와 달리 충돌 한 개가 시각 칸 하나만 막으므로, 긴 구간이
겹치면 충돌 트리가 깊어진다. 상한 안에 해를 못 찾으면 None 을 돌려주고
관제가 plan()(제약 없는 시간 격자 A*)으로 혼자 다시 계획한다.

[수정 2026-12-09] 파일 전체를 순수 CBS 로 다시 씀. 예전 내용(CBS + SIPP)은
ccbs.py 로 옮기고 고침.
"""
import heapq
import itertools
import math
import time

from .base import INF, PathPlanner, PlanRequest, ReservationTable, Step
from .base import start_interval_end

# 상태: (노드, 시각 칸 번호). 칸 k 는 [base + k*dt, base + (k+1)*dt)
State = tuple[str, int]


class _Route:
    """하위 탐색 결과 한 대분(상태 열과 점유 칸).

    Attributes:
        seq: (노드, 칸) 상태 열. 같은 노드가 이어지면 기다림.
        start_tick: 출발 노드를 떠날 수 있는 첫 칸.
        hold_ticks: 목적 노드에 도착한 뒤 점유하는 칸 수. None 이면 계속.
        cost: 도착 시각 - t0 (초).
    """

    def __init__(self, seq: list[State], start_tick: int,
                 hold_ticks: int | None, cost: float):
        self.seq, self.start_tick = seq, start_tick
        self.hold_ticks, self.cost = hold_ticks, cost

    def occupancy(self, end_tick: int) -> dict[int, list[str]]:
        """칸 -> 그 칸에 점유하는 노드 목록(락 규칙).

        출발 전 칸은 출발 노드, 기다리는 칸은 그 노드, 이동하는 칸은
        떠나는 노드와 닿을 노드 둘 다, 도착 뒤에는 hold 칸 동안(계속이면
        end_tick 까지) 목적 노드.

        Args:
            end_tick: 계속 머무는 로봇의 점유를 셀 마지막 칸(제외).

        Returns:
            dict[int, list[str]]: 칸 번호 -> 노드 목록.
        """
        occ: dict[int, list[str]] = {}
        first = self.seq[0]
        for k in range(0, first[1]):
            occ.setdefault(k, []).append(first[0])
        for (u, k), (w, k2) in zip(self.seq, self.seq[1:]):
            for j in range(k, k2):
                occ.setdefault(j, []).append(u)
                if w != u:
                    occ[j].append(w)
        goal, kg = self.seq[-1]
        last = kg + self.hold_ticks if self.hold_ticks is not None \
            else max(end_tick, kg + 1)
        for j in range(kg, last):
            occ.setdefault(j, []).append(goal)
        return occ

    def last_tick(self) -> int:
        """점유가 끝나는 칸(계속 머물면 도착 칸 + 1)."""
        kg = self.seq[-1][1]
        return kg + (self.hold_ticks if self.hold_ticks is not None else 1)


class CbsPlanner(PathPlanner):
    """순수 CBS 플래너(PLANNERS['cbs']).

    Args:
        dt: 시간 격자 한 칸(초).
        horizon: 하위 탐색이 볼 최대 칸 수(출발 칸부터).
        max_nodes: 펼칠 수 있는 충돌 트리 노드 수 상한.
        time_limit: plan_joint 한 번의 벽시계 시간 상한(초).
    """

    name = 'cbs'
    # [수정 2026-12-15] 작업 지시 58: coordinated 속성 삭제(base.py 참고)
    joint = True
    description = ('CBS: 충돌 기반 탐색 + 시간 격자 A* 하위 탐색 '
                   '(움직이는 로봇 전체를 함께 계획)')

    def __init__(self, dt: float = 0.5, horizon: int = 600,
                 max_nodes: int = 120, time_limit: float = 0.25):
        self.dt, self.horizon = dt, horizon
        self.max_nodes, self.time_limit = max_nodes, time_limit

    def plan(self, graph, req, table):
        """로봇 한 대 계획(대체 경로). 제약 없는 시간 격자 A*.

        Args:
            graph: 로드맵(layout.Graph).
            req: 계획 요청(PlanRequest).
            table: 다른 로봇의 예약표.

        Returns:
            list[Step] | None: 경로, 없으면 None.
        """
        route = self._low(graph, req, table, frozenset(), req.t0)
        return None if route is None else self._steps(route, req, req.t0)

    def _low(self, graph, req: PlanRequest, static: ReservationTable,
             cons: frozenset, base: float) -> _Route | None:
        """제약을 지키는 시간 격자 A* (한 대).

        Args:
            graph: 로드맵.
            req: 계획 요청.
            static: 함께 계획하지 않는 로봇들의 예약(실제 시각).
            cons: 이 로봇의 제약 {(노드, 칸)}.
            base: 칸 0 의 시각(초). 함께 계획하는 로봇들이 같은 값을 씀.

        Returns:
            _Route | None: 경로, 없으면 None.
        """
        dt = self.dt
        start, goal, v = req.start, req.goal, req.speed
        h = graph.sp_from(goal)  # 목적까지의 정적 최단 거리(휴리스틱)
        if start not in h:
            return None
        s = max(0, math.ceil((req.t0 - base) / dt - 1e-9))  # 출발 칸
        # 출발 칸 전에는 출발 노드에 서 있음: 그 칸들의 제약은 지킬 수 없음
        if any((start, j) in cons for j in range(s)):
            return None
        # 고정 예약은 출발 노드에서만 협조 A* 와 같이 grace 를 줌
        s_end = start_interval_end(static, start, req.t0)
        cons_goal = max((k for (n, k) in cons if n == goal), default=-1)

        def free(n: str, k0: int, k1: int) -> bool:
            # 칸 k0 .. k1-1 동안 n 을 점유해도 되는지(제약 + 고정 예약)
            if any((n, j) in cons for j in range(k0, k1)):
                return False
            a, b = base + k0 * dt, base + k1 * dt
            if n == start and b <= s_end:
                return True
            return static.is_free(n, a, b)

        hold = req.goal_hold
        hold_ticks = None if hold == INF else max(1, math.ceil(hold / dt))
        g: dict[State, int] = {(start, s): s}
        parent: dict[State, State | None] = {(start, s): None}
        pq = [(s + h[start] / v / dt, s, start)]
        while pq:
            _, k, u = heapq.heappop(pq)
            t = base + k * dt
            if u == goal:
                if hold_ticks is None:
                    ok = (k > cons_goal
                          and static.first_block_after(u, t) == INF
                          and free(u, k, k + 1))
                else:
                    ok = free(u, k, k + hold_ticks)
                if ok:
                    seq = []
                    key: State | None = (u, k)
                    while key is not None:
                        seq.append(key)
                        key = parent[key]
                    seq.reverse()
                    return _Route(seq, s, hold_ticks, t - req.t0)
            if k - s >= self.horizon:
                continue
            nxt = []
            if free(u, k, k + 1):
                nxt.append((u, k + 1))                     # 기다림
            for w, d in graph.adj[u]:
                if w in req.blocked or w not in h:
                    continue
                n = max(1, math.ceil(req.segment_time(d) / dt))
                if free(u, k, k + n) and free(w, k, k + n):
                    nxt.append((w, k + n))
            for st in nxt:
                if st not in g:
                    g[st] = st[1]
                    parent[st] = (u, k)
                    heapq.heappush(pq, (st[1] + h[st[0]] / v / dt,
                                        st[1], st[0]))
        return None

    def _steps(self, route: _Route, req: PlanRequest,
               base: float) -> list[Step]:
        """상태 열을 list[Step] 으로 바꾼다(같은 노드는 기다림)."""
        dt = self.dt
        out: list[Step] = []
        for n, k in route.seq:
            t = base + k * dt
            if out and out[-1].node == n:
                out[-1].depart = t
            else:
                out.append(Step(n, t, t))
        out[0].arrive = min(out[0].arrive, req.t0)
        hold = req.goal_hold
        out[-1].depart = out[-1].arrive + (hold if hold < INF else 0.0)
        return out

    @staticmethod
    def _conflict(graph, occ: dict[str, dict[int, list[str]]]):
        """가장 이른 칸의 충돌 한 개: 같은 칸에 같은·가까운 노드 점유.

        Args:
            graph: 로드맵(conflict: 가까운 노드 집합).
            occ: 로봇 -> (칸 -> 노드 목록).

        Returns:
            tuple | None: (칸, a, na, b, nb).
        """
        ticks = sorted({k for o in occ.values() for k in o})
        for k in ticks:
            for a, b in itertools.combinations(occ, 2):
                for na in occ[a].get(k, ()):
                    near = graph.conflict.get(na, ())
                    for nb in occ[b].get(k, ()):
                        if nb == na or nb in near:
                            return k, a, na, b, nb
        return None

    def plan_joint(self, graph, reqs, static):
        """움직이는 로봇 전체를 함께 계획한다(CBS 상위 탐색).

        Args:
            graph: 로드맵.
            reqs: list[PlanRequest]. 첫 항목이 계획을 요청한 로봇.
            static: 함께 계획하지 않는 로봇들의 예약.

        Returns:
            dict[str, list[Step]] | None: 로봇 -> 경로. 상한 안에 충돌
            없는 해를 못 찾으면 None.
        """
        t_start = time.perf_counter()
        base = min(r.t0 for r in reqs)  # 칸 0 의 시각(모든 로봇 공통)
        by_id = {r.robot_id: r for r in reqs}
        routes = {}
        for r in reqs:
            rt = self._low(graph, r, static, frozenset(), base)
            if rt is None:
                return None
            routes[r.robot_id] = rt

        def cost(rs):
            return sum(x.cost for x in rs.values())

        tie = itertools.count()
        root = {r.robot_id: frozenset() for r in reqs}
        heap = [(cost(routes), next(tie), root, routes)]
        n = 0
        while (heap and n < self.max_nodes
               and time.perf_counter() - t_start < self.time_limit):
            _, _, cons, routes = heapq.heappop(heap)
            n += 1
            end = max(x.last_tick() for x in routes.values()) + 1
            occ = {k: x.occupancy(end) for k, x in routes.items()}
            c = self._conflict(graph, occ)
            if c is None:
                return {k: self._steps(x, by_id[k], base)
                        for k, x in routes.items()}
            k, a, na, b, nb = c
            # 가지마다 한 로봇이 그 칸에 그 노드를 쓰지 않음
            for who, con in ((a, (na, k)), (b, (nb, k))):
                nc = dict(cons)
                nc[who] = cons[who] | {con}
                rt = self._low(graph, by_id[who], static, nc[who], base)
                if rt is None:
                    continue
                nr = dict(routes)
                nr[who] = rt
                heapq.heappush(heap, (cost(nr), next(tie), nc, nr))
        return None
