"""OD+ID: 연산자 분해 + 독립 검출(Standley, AAAI 2010), 시간 격자.

Operator Decomposition + Independence Detection. Robots are planned in
groups. Every robot starts in its own group. When the plans of two groups
conflict, ID first looks for another plan of the same cost that avoids the
other group (both ways, once per pair of groups) and merges the two groups
when there is none. A group is planned by A* in the joint space where one
operator assigns an action to one robot (OD).

비교용 플래너(작업 지시 56). 시간 격자, 점유 규칙, 고정 예약, 비용은
cbs.py 와 같으므로 한도가 없으면 cbs 와 비용이 같다. 논문의 Algorithm 2
(ID)와 충돌 회피표(CAT, 비용이 같은 경로 중 다른 그룹과 덜 부딪히는 것을
고름)를 따르고, 다음 두 가지만 이 로드맵에 맞춘다.

- 구간마다 걸리는 칸 수가 달라 로봇마다 다음에 행동을 정할 칸이 다르다.
  상태에 로봇별 (떠난 노드, 닿을 노드, 닿는 칸)을 넣고, 그 칸이 가장 이른
  로봇부터(같으면 요청 순서로) 행동을 하나 정한다. 칸마다 모든 로봇이
  행동을 정하는 논문의 격자에서는 논문과 같은 순서가 된다.
- 이동하는 동안 떠나는 노드와 닿을 노드를 모두 점유한다(락 규칙). 아직
  행동을 정하지 않은 로봇도 그 칸에는 지금 노드를 반드시 점유하므로, 그
  노드로 들어가는 행동은 바로 버린다(논문의 격자에서는 허용).

목적 노드에 닿은 로봇은 "끝냄" 행동으로 경로를 마치고 goal_hold 동안 그
노드를 점유한다. 상한 안에 해를 못 찾으면 None 을 돌려주고, 관제가
plan()(cbs 와 같은 시간 격자 A*)으로 혼자 다시 계획한다.
"""
# [수정 2026-12-15] 작업 지시 56: 신규
import heapq
import itertools
import math
import time

from .base import INF
from .base import PlanRequest
from .base import ReservationTable
from .base import start_interval_end
from .cbs import CbsPlanner
from .cbs import _Route

# 로봇 한 대의 상태: (떠난 노드, 닿을 노드, 다음에 행동을 정할 칸).
# 경로를 끝낸 로봇은 칸에 _DONE + (점유가 끝나는 칸)을 넣음
RobotState = tuple[str, str, int]
_DONE = 10 ** 9
_FOREVER = 2 * 10 ** 9  # 목적 노드에 계속 머묾
_GONE: RobotState = ('', '', 3 * 10 ** 9)  # 점유가 끝나 사라진 로봇
_CHECK_EVERY = 32  # 이만큼 펼칠 때마다 벽시계 상한을 봄


class _LimitError(Exception):
    """벽시계 시간 상한에 걸림."""


class _Robot:
    """로봇 한 대의 문제(다른 로봇과 무관한 부분).

    Attributes:
        req: 계획 요청.
        start_tick: 출발 노드를 떠날 수 있는 첫 칸.
        hold_ticks: 도착 뒤 점유하는 칸 수. None 이면 계속.
        h: 노드 -> 목적 노드까지 남은 최소 칸 수(예약은 보지 않음).
    """

    def __init__(self, graph, req: PlanRequest, static: ReservationTable,
                 base: float, dt: float, horizon: int):
        self.req = req
        self._graph, self._static = graph, static
        self._base, self._dt, self._horizon = base, dt, horizon
        self.start_tick = max(0, math.ceil((req.t0 - base) / dt - 1e-9))
        hold = req.goal_hold
        self.hold_ticks = (None if hold == INF
                           else max(1, math.ceil(hold / dt)))
        self._start_end = start_interval_end(static, req.start, req.t0)
        self.h = self._ticks_to_goal()
        self._actions: dict[tuple[str, int], list[tuple[str, int]]] = {}
        self._finish: dict[int, bool] = {}

    def _ticks(self, dist: float) -> int:
        """구간 하나를 가는 칸 수(cbs 와 같은 올림)."""
        return max(1, math.ceil(self.req.segment_time(dist) / self._dt))

    def _ticks_to_goal(self) -> dict[str, int]:
        """목적 노드에서 거꾸로 구한 노드별 최소 칸 수."""
        goal, blocked = self.req.goal, self.req.blocked
        out = {goal: 0}
        pq = [(0, goal)]
        while pq:
            d, w = heapq.heappop(pq)
            # w 로 들어갈 수 없으면 w 를 거치는 길은 없음
            if d > out[w] or w in blocked:
                continue
            for u, dist in self._graph.adj[w]:  # 통로는 양방향
                nd = d + self._ticks(dist)
                if nd < out.get(u, _DONE):
                    out[u] = nd
                    heapq.heappush(pq, (nd, u))
        return out

    def _free(self, node: str, k0: int, k1: int) -> bool:
        """칸 k0..k1-1 동안 고정 예약과 겹치지 않는지(cbs._low 와 같음)."""
        a, b = self._base + k0 * self._dt, self._base + k1 * self._dt
        if node == self.req.start and b <= self._start_end:
            return True
        return self._static.is_free(node, a, b)

    def actions(self, u: str, k: int) -> list[tuple[str, int]]:
        """칸 k 에 노드 u 에서 할 수 있는 행동 (다음 노드, 걸리는 칸 수).

        다음 노드가 u 이면 한 칸 기다림이다. 다른 로봇은 보지 않는다.
        """
        key = (u, k)
        out = self._actions.get(key)
        if out is not None:
            return out
        out = []
        if k - self.start_tick < self._horizon:
            if self._free(u, k, k + 1):
                out.append((u, 1))
            for w, dist in self._graph.adj[u]:
                if w in self.req.blocked or w not in self.h:
                    continue
                n = self._ticks(dist)
                if self._free(u, k, k + n) and self._free(w, k, k + n):
                    out.append((w, n))
        self._actions[key] = out
        return out

    def can_finish(self, k: int) -> bool:
        """칸 k 에 목적 노드에서 경로를 끝내도 고정 예약과 안 겹치는지."""
        ok = self._finish.get(k)
        if ok is None:
            goal = self.req.goal
            if self.hold_ticks is None:
                t = self._base + k * self._dt
                ok = (self._static.first_block_after(goal, t) == INF
                      and self._free(goal, k, k + 1))
            else:
                ok = self._free(goal, k, k + self.hold_ticks)
            self._finish[k] = ok
        return ok


class _Table:
    """다른 그룹이 쓰는 (칸, 노드) 표. 가까운 노드까지 넣어 둠.

    논문의 illegal move table 과 conflict avoidance table 에 함께 쓴다.
    """

    def __init__(self, near: dict[str, frozenset], routes: list[_Route]):
        self._at: dict[int, set[str]] = {}
        self._from: dict[str, int] = {}  # 노드 -> 이 칸부터 계속 점유
        for route in routes:
            for k, nodes in route.occupancy(0).items():
                at = self._at.setdefault(k, set())
                for n in nodes:
                    at |= near[n]
            if route.hold_ticks is None:
                goal, k = route.seq[-1]
                for n in near[goal]:
                    self._from[n] = min(k, self._from.get(n, k))
        self._last = max(self._at, default=-1)

    def hits(self, u: str, w: str, k0: int, k1: int) -> int:
        """칸 k0..k1-1 중 u 나 w 가 표와 겹치는 칸 수."""
        since = min(self._from.get(u, k1), self._from.get(w, k1))
        count = max(0, k1 - max(k0, since))
        for k in range(k0, min(k1, self._last + 1, max(k0, since))):
            at = self._at.get(k)
            if at and (u in at or w in at):
                count += 1
        return count


class OdIdPlanner(CbsPlanner):
    """OD+ID 플래너(PLANNERS['od_id']).

    한 대만 다시 계획하는 plan() 은 CbsPlanner 의 것을 그대로 쓴다.

    Args:
        dt: 시간 격자 한 칸(초).
        horizon: 로봇마다 볼 최대 칸 수(출발 칸부터).
        time_limit: plan_joint 한 번의 벽시계 시간 상한(초).

    Attributes:
        last_stats: 마지막 plan_joint 의 기록. expanded(펼친 상태 수),
            max_group(함께 계획한 가장 큰 그룹의 로봇 수),
            result('ok', 'limit' 상한에 걸림, 'none' 해 없음).
    """

    name = 'od_id'
    # [수정 2026-12-15] 작업 지시 58: coordinated 속성 삭제(base.py 참고)
    joint = True
    description = ('OD+ID: 충돌하는 로봇만 그룹으로 묶어 함께 탐색 '
                   '(연산자 분해 + 독립 검출, 비교용)')

    def __init__(self, dt: float = 0.5, horizon: int = 600,
                 time_limit: float = 0.25):
        super().__init__(dt=dt, horizon=horizon, time_limit=time_limit)
        self.last_stats: dict = {}
        self._deadline = INF
        self._near: dict[str, frozenset] = {}

    def plan_joint(self, graph, reqs, static):
        """움직이는 로봇 전체를 함께 계획한다(ID).

        Args:
            graph: 로드맵.
            reqs: list[PlanRequest]. 첫 항목이 계획을 요청한 로봇.
            static: 함께 계획하지 않는 로봇들의 예약.

        Returns:
            dict[str, list[Step]] | None: 로봇 -> 경로. 해가 없거나 상한
            안에 못 찾으면 None.
        """
        self._deadline = time.perf_counter() + self.time_limit
        self.last_stats = dict(expanded=0, max_group=1, result='none')
        self._near = {n: frozenset(graph.conflict.get(n, ())) | {n}
                      for n in graph.nodes}
        base = min(r.t0 for r in reqs)  # 칸 0 의 시각(모든 로봇 공통)
        robots = {r.robot_id: _Robot(graph, r, static, base, self.dt,
                                     self.horizon) for r in reqs}
        try:
            routes = self._detect(graph, robots)
        except _LimitError:
            self.last_stats['result'] = 'limit'
            return None
        if routes is None:
            return None
        self.last_stats['result'] = 'ok'
        return {r.robot_id: self._steps(routes[r.robot_id], r, base)
                for r in reqs}

    def _detect(self, graph,
                robots: dict[str, _Robot]) -> dict[str, _Route] | None:
        """독립 검출(논문 Algorithm 2).

        Args:
            graph: 로드맵.
            robots: 로봇 이름 -> 문제.

        Returns:
            dict[str, _Route] | None: 서로 충돌이 없는 경로, 없으면 None.

        Raises:
            _LimitError: 벽시계 상한에 걸림.
        """
        groups = {i: (rid,) for i, rid in enumerate(robots)}
        routes: dict[str, _Route] = {}
        for members in groups.values():
            # 먼저 계획한 그룹은 충돌 회피표에 들어감
            found = self._search(robots, members, self._others(routes, ()))
            if found is None:
                return None
            routes.update(found)
        met = set()  # 이미 한 번 충돌한 그룹 쌍
        new_id = itertools.count(len(groups))
        while True:
            end = max(x.last_tick() for x in routes.values()) + 1
            occ = {rid: x.occupancy(end) for rid, x in routes.items()}
            hit = self._conflict(graph, occ)
            if hit is None:
                return routes
            g1 = next(g for g, m in groups.items() if hit[1] in m)
            g2 = next(g for g, m in groups.items() if hit[3] in m)
            found = None
            if (g1, g2) not in met and (g2, g1) not in met:
                met.add((g1, g2))
                for mine, other in ((g1, g2), (g2, g1)):
                    found = self._search(
                        robots, groups[mine],
                        self._others(routes, groups[mine]),
                        illegal=_Table(self._near, [routes[r] for r in
                                                    groups[other]]),
                        bound=sum(self._route_ticks(routes[r])
                                  for r in groups[mine]))
                    if found is not None:
                        break
            if found is None:
                merged = tuple(r for r in robots
                               if r in groups[g1] or r in groups[g2])
                del groups[g1], groups[g2]
                groups[next(new_id)] = merged
                self.last_stats['max_group'] = max(
                    self.last_stats['max_group'], len(merged))
                found = self._search(robots, merged,
                                     self._others(routes, merged))
                if found is None:
                    return None
            routes.update(found)

    def _others(self, routes: dict[str, _Route], members) -> _Table:
        """이 그룹 밖 로봇들의 경로로 만든 충돌 회피표."""
        return _Table(self._near, [x for rid, x in routes.items()
                                   if rid not in members])

    @staticmethod
    def _route_ticks(route: _Route) -> int:
        """경로의 비용(칸 수)."""
        return route.seq[-1][1] - route.start_tick

    def _search(self, robots: dict[str, _Robot], members: tuple[str, ...],
                avoid: _Table, illegal: _Table | None = None,
                bound: float = INF) -> dict[str, _Route] | None:
        """한 그룹을 함께 계획한다(연산자 분해 A*).

        Args:
            robots: 로봇 이름 -> 문제.
            members: 그룹의 로봇 이름.
            avoid: 충돌 회피표. 비용이 같을 때만 봄.
            illegal: 겹치면 안 되는 표(다른 경로를 찾을 때). None 이면 없음.
            bound: 비용 상한(칸). 넘는 경로는 버림.

        Returns:
            dict[str, _Route] | None: 비용 합이 가장 작은 경로, 없으면 None.

        Raises:
            _LimitError: 벽시계 상한에 걸림.
        """
        group = [robots[m] for m in members]
        if any(r.req.start not in r.h for r in group):
            return None
        root = tuple((r.req.start, r.req.start, r.start_tick) for r in group)
        if not self._root_ok(root, illegal):
            return None
        near = self._near
        order = itertools.count()
        # 펼친 기록: (이전 기록 번호, 로봇 번호, 노드, 칸). 경로 복원용
        trail: list[tuple[int, int, str, int]] = []
        best = {root: (0, 0)}  # 상태 -> (비용, 회피표와 겹친 칸 수)
        f0 = sum(r.h[r.req.start] for r in group)
        # (비용 + 남은 칸, 겹친 칸 수, 남은 칸, 순번, 비용, 상태, 기록)
        heap = [(f0, 0, f0, next(order), 0, root, -1)]
        while heap:
            f, v, h, _, g, state, at = heapq.heappop(heap)
            if (g, v) > best[state]:
                continue
            # 다음에 행동을 정할 로봇: 칸이 가장 이른 로봇, 같으면 앞 로봇
            i = min(range(len(state)), key=lambda j: state[j][2])
            _, u, k = state[i]
            if k >= _DONE:
                return self._restore(group, members, trail, at)
            self.last_stats['expanded'] += 1
            if (self.last_stats['expanded'] % _CHECK_EVERY == 0
                    and time.perf_counter() >= self._deadline):
                raise _LimitError
            # 칸 k 에 다른 로봇이 점유한 노드(가까운 노드 포함). 이미 정한
            # 행동은 칸 k 를 포함하므로 겹침은 이 칸만 보면 됨
            taken: set[str] = set()
            for j, (uj, wj, _) in enumerate(state):
                if j != i and wj:
                    taken |= near[uj] | near[wj]
            if u in taken:
                continue
            robot = group[i]
            nxt = []
            if u == robot.req.goal and robot.can_finish(k):
                hold = robot.hold_ticks
                until = _FOREVER if hold is None else _DONE + k + hold
                stop = max(k, avoid._last) + 1 if hold is None else k + hold
                nxt.append((u, until, 0, stop))
            for w, n in robot.actions(u, k):
                if w not in taken:
                    nxt.append((w, k + n, n, k + n))
            for w, until, cost, stop in nxt:
                g2 = g + cost
                h2 = h - robot.h[u] + robot.h[w]
                if g2 + h2 > bound:
                    continue
                if illegal is not None:
                    last = stop
                    if until == _FOREVER:
                        # 계속 머묾: 표의 마지막 칸과 계속 점유까지 봄
                        last = max(k, illegal._last) + 1
                        if u in illegal._from:
                            continue
                    if illegal.hits(u, w, k, last):
                        continue
                new = self._settle(state, i, (u, w, until))
                v2 = v + avoid.hits(u, w, k, stop)
                old = best.get(new)
                if old is not None and old <= (g2, v2):
                    continue
                best[new] = (g2, v2)
                # 끝냄 행동은 노드가 바뀌지 않으므로 기록하지 않음
                ref = at
                if until < _DONE:
                    ref = len(trail)
                    trail.append((at, i, w, until))
                heapq.heappush(heap, (g2 + h2, v2, h2, next(order), g2,
                                      new, ref))
        return None

    def _root_ok(self, root: tuple[RobotState, ...],
                 illegal: _Table | None) -> bool:
        """출발 전 칸(0..출발 칸)에 출발 노드끼리 겹치지 않는지."""
        for (a, _, ka), (b, _, kb) in itertools.combinations(root, 2):
            if min(ka, kb) > 0 and b in self._near[a]:
                return False
        return illegal is None or not any(illegal.hits(a, a, 0, k)
                                          for a, _, k in root)

    @staticmethod
    def _settle(state: tuple[RobotState, ...], i: int,
                mine: RobotState) -> tuple[RobotState, ...]:
        """로봇 i 의 상태를 바꾸고, 지나간 점유를 지운 상태를 만든다.

        다음에 볼 칸 전에 끝난 이동의 떠난 노드와 점유가 끝난 로봇을
        지워, 앞으로 할 수 있는 일이 같은 상태를 하나로 합친다.
        """
        new = list(state)
        new[i] = mine
        now = min(s[2] for s in new)
        if now >= _DONE:
            return tuple(new)
        for j, (u, w, k) in enumerate(new):
            if k == now:
                if u != w:
                    new[j] = (w, w, k)
            elif _DONE <= k < _FOREVER and k - _DONE <= now:
                new[j] = _GONE
        return tuple(new)

    def _restore(self, group: list[_Robot], members: tuple[str, ...],
                 trail: list[tuple[int, int, str, int]],
                 at: int) -> dict[str, _Route]:
        """기록을 거슬러 로봇별 경로를 만든다."""
        seqs: list[list] = [[] for _ in group]
        while at >= 0:
            at, i, node, k = trail[at]
            seqs[i].append((node, k))
        out = {}
        for rid, robot, seq in zip(members, group, seqs, strict=True):
            seq.append((robot.req.start, robot.start_tick))
            seq.reverse()
            cost = robot._base + seq[-1][1] * self.dt - robot.req.t0
            out[rid] = _Route(seq, robot.start_tick, robot.hold_ticks, cost)
        return out
