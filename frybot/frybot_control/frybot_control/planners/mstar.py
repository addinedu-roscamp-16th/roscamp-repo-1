"""M*: 부분 차원 확장(Wagner·Choset, Artificial Intelligence 2015), 시간 격자.

Subdimensional expansion. Every robot follows its own optimal policy. The
joint search (A*) lets a robot try all of its actions only at the states
whose collision set contains that robot. A collision found at a successor
is propagated back along the back-propagation sets and those states are
opened again (Algorithms 1 and 2 of the paper). Basic M* only: no rM*,
no ODrM*.

비교용 플래너(작업 지시 56). 시간 격자, 점유 규칙, 고정 예약, 비용은
cbs.py 와 같으므로 한도가 없으면 cbs 와 비용이 같다. 논문의 Algorithm 1
(backprop)과 Algorithm 2(M*)를 따르고, 다음만 이 로드맵에 맞춘다.

- 로봇 한 대의 그래프 정점은 (노드, 칸)이다. 고정 예약이 시각마다
  달라서 개별 정책도 (노드, 칸)별로 구해 저장한다(필요할 때 시간 격자
  A* 로 구하고 그 경로 위의 상태를 모두 저장).
- 구간마다 걸리는 칸 수가 달라, 합동 상태에 이동 중인 로봇의 (떠난 노드,
  닿을 노드, 닿는 칸)을 넣는다. 이동 중인 로봇은 닿을 때까지 행동을
  고르지 않는다. 행동을 고를 로봇이 없으면 가장 이른 도착 칸으로 건너뜀.
- 충돌은 정점이 아니라 전이(한 칸 동안의 점유)에서 판정한다. 이동하는
  동안 떠나는 노드와 닿을 노드를 모두 점유하기 때문이다(락 규칙). 논문은
  "구간에서 나는 충돌은 정점을 끼워 넣어 표현"한다고 했고, 여기서는 충돌이
  난 전이를 펼치지 않는 정점으로 보아 그 충돌 로봇을 떠난 상태의 충돌
  집합에 넣고 거슬러 전달한다.
- 목적 노드에 닿은 로봇은 "끝냄" 행동으로 경로를 마치고 goal_hold 동안 그
  노드를 점유한다. 끝낸 로봇은 비용이 늘지 않는다(논문의 목적지 대기
  비용 0 과 같음).

상한 안에 해를 못 찾으면 None 을 돌려주고, 관제가 plan()(cbs 와 같은
시간 격자 A*)으로 혼자 다시 계획한다.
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

# 로봇 한 대의 행동: (닿을 노드, 걸리는 칸 수). 기다림은 (지금 노드, 1)
Action = tuple[str, int]
_FINISH: Action = ('', 0)  # 목적 노드에서 경로를 끝냄
# 로봇 한 대의 상태(합동 상태의 한 칸):
#   ('a', 노드)                        그 칸에 행동을 고름
#   ('m', 떠난 노드, 닿을 노드, 닿는 칸)  이동 중(출발 전 대기는 같은 노드)
#   ('d', 점유가 끝나는 칸)              끝냄, 목적 노드 점유 중
#   ('g',)                              끝내고 점유도 끝남
_FOREVER = -1  # 'd' 의 끝 칸: 목적 노드에 계속 머묾
_GONE = ('g',)
# 합동 상태: (칸, 로봇별 상태)
Vertex = tuple[int, tuple]


class _Robot:
    """로봇 한 대의 문제와 개별 정책(다른 로봇과 무관한 부분).

    Attributes:
        req: 계획 요청.
        start_tick: 출발 노드를 떠날 수 있는 첫 칸.
        hold_ticks: 도착 뒤 점유하는 칸 수. None 이면 계속.
        feasible: 목적 노드까지 길이 있는지.
    """

    def __init__(self, graph, req: PlanRequest, static: ReservationTable,
                 base: float, dt: float, horizon: int):
        self.req = req
        self._graph, self._static = graph, static
        self._base, self._dt, self._horizon = base, dt, horizon
        self._h = graph.sp_from(req.goal)  # 목적까지의 정적 최단 거리
        self.feasible = req.start in self._h
        self.start_tick = max(0, math.ceil((req.t0 - base) / dt - 1e-9))
        # 고정 예약은 출발 노드에서만 grace 를 줌(cbs._low 와 같음)
        self._s_end = start_interval_end(static, req.start, req.t0)
        hold = req.goal_hold
        self.hold_ticks = (None if hold == INF
                           else max(1, math.ceil(hold / dt)))
        # (노드, 칸) -> (끝낼 때까지 남은 칸 수, 최적 행동). 길이 없으면
        # (INF, None)
        self._memo: dict[tuple[str, int], tuple] = {}
        self._acts: dict[tuple[str, int], tuple[Action, ...]] = {}

    def initial(self) -> tuple:
        """칸 0 의 상태(출발 칸 전에는 출발 노드에 서 있음)."""
        start = self.req.start
        if self.start_tick == 0:
            return ('a', start)
        return ('m', start, start, self.start_tick)

    def _free(self, node: str, k0: int, k1: int) -> bool:
        """칸 k0 .. k1-1 동안 node 를 점유해도 되는지(고정 예약)."""
        b = self._base + k1 * self._dt
        if node == self.req.start and b <= self._s_end:
            return True
        return self._static.is_free(node, self._base + k0 * self._dt, b)

    def can_finish(self, k: int) -> bool:
        """칸 k 에 목적 노드에서 경로를 끝내도 되는지(cbs._low 와 같음)."""
        goal = self.req.goal
        if self.hold_ticks is None:
            t = self._base + k * self._dt
            return (self._static.first_block_after(goal, t) == INF
                    and self._free(goal, k, k + 1))
        return self._free(goal, k, k + self.hold_ticks)

    def actions(self, u: str, k: int) -> tuple[Action, ...]:
        """칸 k 에 노드 u 에서 고를 수 있는 행동(고정 예약만 봄).

        Args:
            u: 지금 노드.
            k: 지금 칸.

        Returns:
            tuple[Action, ...]: 끝냄(될 때만), 기다림, 이웃 노드로 이동.
        """
        key = (u, k)
        out = self._acts.get(key)
        if out is not None:
            return out
        acts: list[Action] = []
        req = self.req
        if u == req.goal and self.can_finish(k):
            acts.append(_FINISH)
        if k - self.start_tick < self._horizon:
            if self._free(u, k, k + 1):
                acts.append((u, 1))
            for w, d in self._graph.adj[u]:
                if w in req.blocked or w not in self._h:
                    continue
                n = max(1, math.ceil(req.segment_time(d) / self._dt))
                if self._free(u, k, k + n) and self._free(w, k, k + n):
                    acts.append((w, n))
        out = self._acts[key] = tuple(acts)
        return out

    def policy(self, u: str, k: int) -> tuple:
        """개별 정책: (u, k) 에서 끝낼 때까지 남은 칸 수와 최적 행동.

        Args:
            u: 노드.
            k: 칸.

        Returns:
            tuple: (남은 칸 수, 행동). 끝낼 길이 없으면 (INF, None).
        """
        hit = self._memo.get((u, k))
        if hit is None:
            self._solve(u, k)
            hit = self._memo[(u, k)]
        return hit

    def _solve(self, u0: str, k0: int) -> None:
        """(u0, k0) 에서 시간 격자 A* 를 돌려 경로 위의 정책을 저장한다.

        이미 정책을 아는 상태는 남은 칸 수가 정확하므로 그 값을 추정값으로
        쓰고, 그 상태가 뽑히면 거기서 끝낸다.
        """
        memo = self._memo
        scale = self.req.speed * self._dt
        h = self._h
        parent: dict[tuple[str, int], tuple[str, int] | None] = {
            (u0, k0): None}
        pq = [(k0 + h[u0] / scale, k0, u0)]
        end = None
        while pq:
            _, k, u = heapq.heappop(pq)
            if (u, k) in memo:
                end = (u, k)
                break
            acts = self.actions(u, k)
            if acts and acts[0] == _FINISH:
                memo[(u, k)] = (0, _FINISH)
                end = (u, k)
                break
            for w, n in acts:
                st = (w, k + n)
                if st in parent:
                    continue
                known = memo.get(st)
                if known is None:
                    f = st[1] + h[w] / scale
                elif known[0] == INF:
                    continue
                else:
                    f = st[1] + known[0]
                parent[st] = (u, k)
                heapq.heappush(pq, (f, st[1], w))
        if end is None:
            # 끝낼 길이 없음: 여기서 닿은 상태도 모두 길이 없음
            for st in parent:
                memo[st] = (INF, None)
            return
        child = end
        while parent[child] is not None:
            par = parent[child]
            n = child[1] - par[1]
            memo[par] = (memo[child][0] + n, (child[0], n))
            child = par


class _Node:
    """합동 탐색의 정점 기록(논문 Algorithm 2 의 vk).

    Attributes:
        g: 지금까지 찾은 가장 싼 비용(칸 수의 합).
        h: 남은 비용 추정값(로봇별 개별 정책 비용의 합).
        parent: g 를 준 앞 정점.
        cset: 충돌 집합(로봇 번호).
        back: 거슬러 전달할 정점들(이 정점을 이웃으로 펼친 정점).
        is_open: 열린 목록에 있는지.
    """

    __slots__ = ('g', 'h', 'parent', 'cset', 'back', 'is_open')

    def __init__(self, g: float, h: float):
        self.g, self.h = g, h
        self.parent: Vertex | None = None
        self.cset: set[int] = set()
        self.back: set[Vertex] = set()
        self.is_open = False


class MstarPlanner(CbsPlanner):
    """M* 플래너(PLANNERS['mstar']).

    한 대만 다시 계획하는 plan() 은 CbsPlanner 의 것을 그대로 쓴다.

    Args:
        dt: 시간 격자 한 칸(초).
        horizon: 로봇마다 볼 최대 칸 수(출발 칸부터).
        time_limit: plan_joint 한 번의 벽시계 시간 상한(초).

    Attributes:
        last_stats: 마지막 plan_joint 의 기록. expanded(펼친 상태 수),
            max_group(가장 큰 충돌 집합의 로봇 수, 충돌이 없으면 0.
            od_id 의 기록과 같은 이름),
            result('ok', 'limit' 상한에 걸림, 'none' 해 없음).
    """

    name = 'mstar'
    # [수정 2026-12-15] 작업 지시 58: coordinated 속성 삭제(base.py 참고)
    joint = True
    description = ('M*: 로봇마다 자기 최적 경로를 따르다 충돌한 로봇만 '
                   '함께 탐색 (부분 차원 확장, 비교용)')

    def __init__(self, dt: float = 0.5, horizon: int = 600,
                 time_limit: float = 0.25):
        super().__init__(dt=dt, horizon=horizon, time_limit=time_limit)
        self.last_stats: dict = {}

    def plan_joint(self, graph, reqs, static):
        """움직이는 로봇 전체를 함께 계획한다(M*).

        Args:
            graph: 로드맵.
            reqs: list[PlanRequest]. 첫 항목이 계획을 요청한 로봇.
            static: 함께 계획하지 않는 로봇들의 예약.

        Returns:
            dict[str, list[Step]] | None: 로봇 -> 경로. 해가 없거나 상한
            안에 못 찾으면 None.
        """
        deadline = time.perf_counter() + self.time_limit
        stats = self.last_stats = dict(
            expanded=0, max_group=0, result='none')
        base = min(r.t0 for r in reqs)  # 칸 0 의 시각(모든 로봇 공통)
        robots = [_Robot(graph, r, static, base, self.dt, self.horizon)
                  for r in reqs]
        if not all(rb.feasible for rb in robots):
            return None
        start: Vertex = (0, tuple(rb.initial() for rb in robots))
        h0 = self._heuristic(robots, start)
        if h0 == INF:
            return None
        nodes: dict[Vertex, _Node] = {start: _Node(0, h0)}
        nodes[start].is_open = True
        tie = itertools.count()
        # 열린 목록의 키: (f, h, 순번). f 가 같으면 남은 비용이 작은 것부터
        # 펼침(od_id·cbs 하위 탐색과 같은 순서 기준)
        heap = [(h0, h0, next(tie), start)]

        def backprop(v: Vertex, cl: set[int]) -> None:
            # 논문 Algorithm 1: 충돌 집합이 커진 정점을 다시 열고, 그
            # 정점을 이웃으로 펼친 정점들로 거슬러 전달
            stack = [(v, cl)]
            while stack:
                x, c = stack.pop()
                nx = nodes[x]
                if c <= nx.cset:
                    continue
                nx.cset |= c
                stats['max_group'] = max(
                    stats['max_group'], len(nx.cset))
                if not nx.is_open:
                    nx.is_open = True
                    heapq.heappush(
                        heap, (nx.g + nx.h, nx.h, next(tie), x))
                stack.extend((m, nx.cset) for m in nx.back)

        while heap:
            if time.perf_counter() > deadline:
                stats['result'] = 'limit'
                return None
            _, _, _, v = heapq.heappop(heap)
            nv = nodes[v]
            if not nv.is_open:
                continue
            nv.is_open = False
            if all(st[0] in 'dg' for st in v[1]):
                stats['result'] = 'ok'
                return self._restore(nodes, v, robots, base)
            stats['expanded'] += 1
            for vl, cost, psi in self._neighbors(graph, robots, v,
                                                 frozenset(nv.cset)):
                if psi:
                    # 충돌이 난 전이: 펼치지 않는 정점으로 보고 충돌 로봇을
                    # v 의 충돌 집합에 넣어 거슬러 전달
                    backprop(v, psi)
                    continue
                nl = nodes.get(vl)
                if nl is None:
                    hl = self._heuristic(robots, vl)
                    if hl == INF:
                        continue
                    nl = nodes[vl] = _Node(INF, hl)
                nl.back.add(v)
                backprop(v, nl.cset)
                if nv.g + cost < nl.g:
                    nl.g, nl.parent = nv.g + cost, v
                    nl.is_open = True
                    heapq.heappush(
                        heap, (nl.g + nl.h, nl.h, next(tie), vl))
        return None

    @staticmethod
    def _heuristic(robots: list[_Robot], v: Vertex) -> float:
        """남은 비용 추정값: 로봇별 개별 정책 비용(칸 수)의 합."""
        k, sts = v
        total = 0
        for rb, st in zip(robots, sts, strict=True):
            if st[0] == 'a':
                total += rb.policy(st[1], k)[0]
            elif st[0] == 'm':
                total += st[3] - k + rb.policy(st[2], st[3])[0]
        return total

    @staticmethod
    def _neighbors(graph, robots: list[_Robot], v: Vertex,
                   cset: frozenset):
        """제한된 이웃(논문 식 (3))과 전이 비용, 전이의 충돌 로봇.

        충돌 집합에 든 로봇은 고를 수 있는 모든 행동을, 나머지는 개별
        정책의 행동만 한다. 이동 중이거나 끝낸 로봇은 고를 것이 없다.

        Args:
            graph: 로드맵(conflict: 가까운 노드 집합).
            robots: 로봇별 문제.
            v: 펼칠 정점.
            cset: v 의 충돌 집합.

        Yields:
            tuple: (이웃 정점, 전이 비용(칸 수의 합), 충돌 로봇 집합).
        """
        k, sts = v
        acting = any(st[0] == 'a' for st in sts)
        # 행동을 고를 로봇이 없으면 가장 이른 도착 칸으로 건너뜀
        dk = 1 if acting else min(st[3] for st in sts if st[0] == 'm') - k
        k2 = k + dk
        # 로봇별 선택지: (다음 상태, 이 칸에 점유하는 노드, 비용을 내는지)
        options = []
        for i, (rb, st) in enumerate(zip(robots, sts, strict=True)):
            kind = st[0]
            if kind == 'a':
                u = st[1]
                if i in cset:
                    acts = rb.actions(u, k)
                else:
                    act = rb.policy(u, k)[1]
                    acts = () if act is None else (act,)
                opts = []
                for w, n in acts:
                    if n == 0:  # 끝냄
                        hold = rb.hold_ticks
                        if hold is None:
                            new = ('d', _FOREVER)
                        elif k + hold <= k2:
                            new = _GONE
                        else:
                            new = ('d', k + hold)
                        opts.append((new, (u,), 0))
                    elif w == u:
                        opts.append((st, (u,), 1))
                    elif n == 1:
                        opts.append((('a', w), (u, w), 1))
                    else:
                        opts.append((('m', u, w, k + n), (u, w), 1))
            elif kind == 'm':
                new = ('a', st[2]) if st[3] == k2 else st
                occ = (st[1],) if st[1] == st[2] else (st[1], st[2])
                opts = [(new, occ, 1)]
            elif kind == 'd':
                gone = st[1] != _FOREVER and st[1] <= k2
                opts = [(_GONE if gone else st, (rb.req.goal,), 0)]
            else:
                opts = [(st, (), 0)]
            if not opts:
                return
            options.append(opts)
        near = graph.conflict
        for combo in itertools.product(*options):
            psi: set[int] = set()
            for a, b in itertools.combinations(range(len(combo)), 2):
                occ_b = combo[b][1]
                for na in combo[a][1]:
                    close = near.get(na, ())
                    if any(nb == na or nb in close for nb in occ_b):
                        psi.update((a, b))
                        break
            cost = dk * sum(c[2] for c in combo)
            yield (k2, tuple(c[0] for c in combo)), cost, psi

    def _restore(self, nodes: dict[Vertex, _Node], goal: Vertex,
                 robots: list[_Robot], base: float) -> dict:
        """찾은 정점 열을 로봇별 경로(list[Step])로 바꾼다."""
        path = []
        v: Vertex | None = goal
        while v is not None:
            path.append(v)
            v = nodes[v].parent
        path.reverse()
        out = {}
        for i, rb in enumerate(robots):
            # 행동을 고른 칸의 (노드, 칸)이 cbs 의 상태 열과 같음
            seq = [(sts[i][1], k) for k, sts in path if sts[i][0] == 'a']
            cost = base + seq[-1][1] * self.dt - rb.req.t0
            route = _Route(seq, rb.start_tick, rb.hold_ticks, cost)
            out[rb.req.robot_id] = self._steps(route, rb.req, base)
        return out
