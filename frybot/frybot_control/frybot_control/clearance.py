"""옆 홈에 로봇이 주차해 있을 때 그 앞에서 돌지 않게 하는 자리 잡기.

[수정 2026-12-21] 작업 지시 94(T-153): 신규. 홈 앞 자리(v08: B5·A5)에서 홈을
등지고 돌면 트레이가 주차한 로봇에 닿는다(계산 -2.9 cm). 옆 홈이 차 있으면
다음 자리(B4·A4)까지 홈을 본 채 후진시키고 거기서 돌게 한다. 그동안 떠나온
자리와 그 옆 통로 자리(C3)는 다른 로봇에 주지 않는다.

후진은 두 노드짜리 YIELD 경로로 시킨다(필드는 그대로). 관제의 경로(r.route)와
모드는 원래대로 두므로 비켜 서기(yield_to, RETREAT)로 세지 않는다. 옆 홈이 비어
있거나 로봇이 이미 갈 쪽을 보고 있으면 아무 일도 하지 않는다.
"""
from __future__ import annotations

import dataclasses
import math

SQUARE = math.radians(10.0)  # 홈 쪽에서 이 안이면 맞추는 회전이 없다고 봄
FACING = math.radians(25.0)  # 갈 쪽에서 이 안이면 이미 돌아 있다고 봄
TAIL = math.radians(75.0)  # 옆 로봇의 등이 이쪽에서 이 안이면 돌 때 닿음
ALIGNED = math.radians(15.0)  # 다음 구간 쪽에서 이 안이면 회전이 끝남
ASK_AFTER = 2.0  # 옆 로봇에 비켜 달라고 하기까지 기다리는 시간(초)
ASK_EVERY = 5.0  # 다시 부탁하는 간격(초)
REPLAN_WAIT = 1.0  # 후진 뒤 새 계획을 기다리는 시간(초)
TURN_EST = 4.0  # 다음 자리에서 도는 예상 시간(초, 다른 로봇의 계획용)
BACK, TURN, STOP = 'BACK', 'TURN', 'STOP'


@dataclasses.dataclass
class _Hold:
    """로봇 하나의 후진과 그동안 잡은 자리."""

    pv: int  # 후진 경로의 번호
    goal: str  # 후진해 갈 자리
    keep: set  # 다른 로봇에 주지 않는 자리
    split: bool  # 원래 경로를 잘라 보냈는지(물러서기 경로면 False)
    frozen: set  # 옆 자리에 이미 서 있어 움직이지 않게 한 로봇
    stage: str = BACK
    since: float = 0.0  # 다음 자리에 닿은 시각


class Clearance:
    """홈 앞 자리에서의 후진과 자리 잡기를 맡는다.

    Attributes:
        holds: 로봇 id -> 진행 중인 후진.
    """

    def __init__(self, core) -> None:
        """관제를 받는다."""
        self.core = core
        self.holds: dict[str, _Hold] = {}
        self._wait: dict[str, list] = {}  # 로봇 -> [시작, 마지막 부탁]

    # ------------------------------------------------------------ 상태 읽기
    def nodes(self, rid: str) -> set:
        """로봇이 후진·회전 때문에 더 잡고 있는 자리."""
        hold = self.holds.get(rid)
        return hold.keep if hold else set()

    def active(self, r) -> bool:
        """로봇이 홈을 본 채 후진하는 중인지(다시 계획하면 안 됨)."""
        hold = self.holds.get(r.id)
        return bool(hold and hold.stage == BACK and r.route
                    and hold.pv == r.plan_version)

    def until(self, r) -> float:
        """잡은 자리를 놓을 것으로 보는 시각(다른 로봇의 계획용)."""
        c, hold = self.core, self.holds[r.id]
        left = 0.0
        if hold.stage == BACK:
            left = c.plan_overhead + math.dist(
                (r.x, r.y), c.graph.nodes[hold.goal]) / c.guide_speed
        return c.now + left + TURN_EST

    def _taken(self, node: str, rid: str) -> str | None:
        """자리를 잡았거나 그 위에 벗어나 서 있는 다른 로봇."""
        owner = self.core.locks.get(node)
        return owner if owner not in (None, rid) \
            else self.core._pos_blocker(node, rid)

    def _must_back(self, r, pos: tuple, nxt: str) -> bool:
        """지금 자리에서 nxt 쪽으로 돌면 주차한 로봇에 닿는지."""
        to = self.core.graph.nodes[nxt]
        home = self.core.graph.home_behind(*pos, *to)
        if not home or self._taken(home, r.id) is None:
            return False
        ahead = math.atan2(to[1] - pos[1], to[0] - pos[0])
        return abs(math.remainder(ahead - r.yaw, math.tau)) > FACING

    # ------------------------------------------------------------ 허가
    def allow(self, r, nxt: str) -> bool:
        """다음 자리 허가를 지금 내도 되는지. 필요하면 후진을 시작한다.

        Args:
            r: 허가를 기다리는 로봇.
            nxt: 다음 노드(다른 로봇이 막지 않음을 이미 확인함).

        Returns:
            옆 자리가 비기를 기다려야 하면 False. 이때 돌지 않고 서 있다.
        """
        if any(r.id in h.frozen and h.stage != TURN
               for h in self.holds.values()):
            return False
        c = self.core
        here = c.graph.nodes[r.node]
        if r.mode == 'GUIDE' or not self._must_back(r, here, nxt):
            self._wait.pop(r.id, None)
            return True
        to = c.graph.nodes[nxt]
        square = math.atan2(here[1] - to[1], here[0] - to[0])
        sides = {n for n, _ in c.graph.adj[r.node]
                 if n != nxt and len(c.graph.adj[n]) > 1}
        frozen = set()
        if abs(math.remainder(square - r.yaw, math.tau)) > SQUARE:
            for n in sorted(sides):
                who = self._taken(n, r.id)
                if who is None:
                    continue
                if not self._harmless(c.robots[who], r.node, n):
                    self._ask(r, c.robots[who], n)
                    return False
                frozen.add(who)
        self._wait.pop(r.id, None)
        self._begin(r, nxt, sides, frozen)
        return True

    def _harmless(self, o, node: str, side: str) -> bool:
        """옆 자리에 가만히 서 있고 등이 이쪽이 아닌 로봇인지."""
        if o.node != side or o.heading or not o.online:
            return False
        a, b = self.core.graph.nodes[node], self.core.graph.nodes[side]
        away = math.atan2(b[1] - a[1], b[0] - a[0])
        return abs(math.remainder(o.yaw - away, math.tau)) > TAIL

    def _ask(self, r, o, side: str) -> None:
        """기다린다. 상대도 나를 기다리면 다른 자리로 비키게 한다."""
        c = self.core
        wait = self._wait.setdefault(r.id, [c.now, -ASK_EVERY])
        if wait[1] < 0 and wait[0] == c.now:
            c.io.log('BACK_HOLD', robot_id=r.id, zone_id=r.node,
                     result='WAIT', reason=f'held_by={o.id} at={side}')
        if c.now - wait[0] < ASK_AFTER or c.now - max(wait[1], 0) < ASK_EVERY:
            return
        # 움직이는 중이거나 스스로 비킬 수 없는 로봇은 기다리기만 함
        if o.heading or not o.online or o.estop or o.arm_busy or o.yield_to \
                or (o.task and o.task.state == 'SUSPENDED'):
            return
        wait[1] = c.now
        idle = o.task is None and not o.route and not o.pending_goal
        goal, mode = ((o.pending_goal[0], o.pending_goal[1])
                      if o.pending_goal else (o.goal, o.mode))
        done = c._retreat(o, r, stay=True, back=True) if idle \
            else c._retreat(o, r, goal=goal, mode=mode)
        c.io.log('BACK_HOLD', robot_id=r.id, zone_id=r.node, result='ASK',
                 reason=f'{o.id} at={side} moved={bool(done)}')

    def _begin(self, r, nxt: str, sides: set, frozen: set) -> None:
        """자리를 잡고, 후진할 두 노드만 YIELD 경로로 다시 보낸다."""
        c = self.core
        free = {n for n in sides if self._taken(n, r.id) is None}
        # 비켜 서는 중(pending_goal)이면 이미 YIELD 경로를 가고 있음
        hold = _Hold(r.plan_version, nxt, {r.node, *free},
                     r.mode != 'YIELD' and r.pending_goal is None, frozen)
        for n in hold.keep:
            c.locks[n] = r.id
        if hold.split:
            r.plan_version += 1
            hold.pv = r.plan_version
            r.route, r.idx, r.granted = r.route[r.idx:], 0, 0
            self._send(r, r.route[:2])
        self.holds[r.id] = hold
        c.io.log('BACK_HOLD', robot_id=r.id, zone_id=r.node, result='BACK',
                 plan_version=r.plan_version,
                 reason=f'to={nxt} with={",".join(sorted(free))}'
                 + (f' frozen={",".join(sorted(frozen))}' if frozen else ''))

    def _send(self, r, steps: list) -> None:
        self.core.io.send_route(r.id, r.task.id if r.task else 'RETURN',
                                r.plan_version, 'YIELD', 0, steps)

    # ------------------------------------------------------------ 진행
    def reached(self, r) -> None:
        """노드 도착: 후진이 끝났으면 나머지 경로를 보낸다."""
        c, hold = self.core, self.holds.get(r.id)
        if hold is None or hold.stage != BACK or r.node != hold.goal \
                or r.plan_version != hold.pv:
            return
        if not hold.split:  # 물러서기: 그대로 후진하므로 돌지 않음
            self._release(r)
            return
        hold.stage, hold.since = TURN, c.now
        if r.idx >= len(r.route) - 1:
            return
        if r.pending_goal:  # 후진하는 동안 목적지가 바뀜: 여기서 다시 계획
            r.route = None
            return
        r.plan_version += 1
        r.route, r.idx, r.granted = r.route[r.idx:], 0, 0
        c.io.send_route(r.id, r.task.id if r.task else 'RETURN',
                        r.plan_version, r.mode,
                        r.task.visit_id if r.task else 0, r.route)

    def tick(self) -> None:
        """회전이 끝났거나 자리를 떠난 로봇의 자리를 놓는다(관제 주기마다)."""
        for rid in list(self.holds):
            r, hold = self.core.robots[rid], self.holds[rid]
            # 끊긴 로봇은 어디 있는지 모르므로 자리를 그대로 둠
            if r.online and self._over(r, hold):
                self._release(r)

    def _over(self, r, hold: _Hold) -> bool:
        """자리를 놓아도 되는지."""
        if hold.stage == BACK and (r.plan_version != hold.pv or not r.route):
            hold.stage = STOP  # 정지·실패·새 경로
        if hold.stage == BACK:
            return False
        if hold.stage == STOP:
            return not r.heading  # 구간 중간이면 아직 필요함
        if r.node != hold.goal:
            return True
        if not r.route:  # 바뀐 목적지의 계획을 잠깐 기다림
            return not r.pending_goal \
                or self.core.now - hold.since > REPLAN_WAIT
        if r.idx < 0 or r.idx + 1 >= len(r.route):
            return False
        a, b = (self.core.graph.nodes[r.route[i].node]
                for i in (r.idx, r.idx + 1))
        ahead = math.atan2(b[1] - a[1], b[0] - a[0])
        return abs(math.remainder(ahead - r.yaw, math.tau)) <= ALIGNED

    def _release(self, r) -> None:
        """더 잡은 자리를 놓는다(지나는 중이거나 선 자리의 락은 둠)."""
        c, hold = self.core, self.holds.pop(r.id)
        for n in hold.keep:
            if c.locks.get(n) == r.id and n not in r.held \
                    and n not in c.greet.side_nodes(r.id):
                del c.locks[n]
        c.io.log('BACK_HOLD', robot_id=r.id, zone_id=r.node,
                 result='RELEASE', reason=f'after={hold.stage}')
