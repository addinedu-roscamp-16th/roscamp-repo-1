"""조리대 차례와 대기 자리(작업 지시 72).

[수정 2026-12-17] 작업 지시 72: 신규. 조리대(D1_STOP)에는 한 대만 들어가므로
차례를 한 로봇에게만 준다. 차례가 없는 로봇은 대기 자리(N1·N2)에서 기다리다,
앞 로봇이 도킹 시작 노드(D1_IN)를 떠나 통로로 나갈 때 바로 들어간다. 대기
줄이 없는 지도(layout.COUNTER_QUEUE_BY_MAP 에 없음)에서는 아무 일도 하지 않는다.

기다리는 단계는 임무 단계 목록의 조리대 이동 바로 앞에 끼워 넣고, 네 번째
값 MARK 로 원래 단계와 구분한다.
"""
from __future__ import annotations

MARK = 'Q'


def is_mark(ph: tuple) -> bool:
    """끼워 넣은 대기 단계인지."""
    return len(ph) > 3 and ph[3] == MARK


class CounterQueue:
    """조리대 차례를 관리한다.

    Attributes:
        owner: 차례를 가진 로봇 id('' = 없음).
        been: 차례를 가진 로봇이 도킹 시작 노드나 조리대에 닿았는지.
        arrived: 기다리는 로봇 id -> 기다리기 시작한 시각(줄 순서).
    """

    def __init__(self, core) -> None:
        """줄을 쓰는 관제(FleetCore)를 받는다."""
        self.core = core
        self.spec = core.graph.queue
        self.owner, self.been, self.arrived = '', False, {}
        spec = self.spec or {}
        self.spots = tuple(spec.get('spots', ()))
        self.exits = tuple(spec.get('exits', ()))
        self.inner = ({spec['dock'], spec['approach']} if spec else set())

    # ------------------------------------------------------------ 상태 읽기
    def closed(self, r, goal: str) -> frozenset:
        """로봇 r 이 goal 로 갈 때 쓰지 못하는 노드.

        대기 자리는 그곳이 목적지일 때만 지난다. 조리대 안쪽은 다른 로봇이
        차례를 가진 동안 막는다. 차례가 비면 D1_IN 을 지나갈 수 있다(A 통로와
        B 통로를 잇는 서쪽 길이 이것뿐이라, 늘 막으면 로봇이 통로에 갇힘).
        조리대를 목적지로 정하는 것은 gate 가 막는다.

        Args:
            r: 로봇.
            goal: 목적 노드('' = 정해지지 않음).

        Returns:
            노드 집합.
        """
        out = set(self.spots) - {goal}
        if self.owner not in ('', r.id) and goal not in self.inner:
            out |= self.inner
        return frozenset(out)

    def inside(self, r) -> bool:
        """조리대 안쪽에 있거나 들어가는 중인지(통로로 나가는 중이면 거짓)."""
        return (r.heading or r.node) in self.inner

    def _target(self, t) -> bool:
        """임무의 다음 원래 단계가 조리대로 가는 이동인지."""
        for ph in t.phases[t.pi:]:
            if not is_mark(ph):
                return (ph[0] == 'move'
                        and self.core.graph.resolve(ph[1]) in self.inner)
        return False

    def _wants(self, r) -> bool:
        """조리대에 가야 하는 임무를 진행 중이거나 보류 중인지."""
        t = r.task
        return (t is not None and t.state in ('IN_PROGRESS', 'SUSPENDED')
                and self._target(t))

    def _active(self, r) -> bool:
        """차례를 받아 움직일 수 있는 로봇인지."""
        return (r.online and not r.estop and r.task is not None
                and r.task.state == 'IN_PROGRESS' and self._target(r.task))

    def _waiting(self, r) -> bool:
        """기다리는 단계에 있는지."""
        t = r.task
        return (t is not None and t.pi < len(t.phases)
                and t.phases[t.pi][0] == 'queue')

    def _ready(self, skip: str = '') -> list:
        """줄에 서 있고 음식도 준비된 로봇(먼저 온 순서)."""
        c = self.core
        dock = self.spec['dock']
        out = [r for r in c.robots.values()
               if r.id != skip and r.id in self.arrived and self._waiting(r)
               and self._active(r) and c.food_ready(r.task)]
        return sorted(out, key=lambda r: (
            self.arrived[r.id], c.graph.shortest_dist(r.node, dock), r.id))

    def busy(self, rid: str) -> bool:
        """차례를 가졌거나 줄에 서 있는 로봇인지(재배정하지 않음)."""
        return bool(self.spec) and (rid == self.owner or rid in self.arrived)

    def state(self) -> dict | None:
        """화면용 상태(대기 줄이 없는 지도는 None)."""
        if not self.spec:
            return None
        return {'owner': self.owner, 'docked': self.been,
                'waiting': sorted(self.arrived, key=self.arrived.get)}

    # ------------------------------------------------------------ 단계 바꾸기
    def strip(self, t) -> None:
        """임무에서 끼워 넣은 대기 단계를 모두 뺀다."""
        before = sum(is_mark(ph) for ph in t.phases[:t.pi])
        t.phases = [ph for ph in t.phases if not is_mark(ph)]
        t.pi -= before

    def _insert(self, t, *nodes: str) -> None:
        """지금 단계 앞에 nodes 를 차례로 들러 기다리는 단계를 넣는다."""
        t.phases[t.pi:t.pi] = [
            *(('move', n, 'NORMAL', MARK) for n in nodes),
            ('queue', 'COUNTER', 0.0, MARK)]

    def _spot(self, r) -> str:
        """로봇이 기다릴 자리. 모두 찼으면 ''."""
        c = self.core
        taken = set()
        for o in c.robots.values():
            if o.id == r.id:
                continue
            if o.task is not None:
                taken |= {ph[1] for ph in o.task.phases if is_mark(ph)}
            # 차례를 받아 떠나는 로봇의 자리는 곧 빔
            if o.node in self.spots and o.id != self.owner:
                taken.add(o.node)
        here = {o.node for o in c.robots.values() if o.id != r.id}
        free = [n for n in self.spots if n not in taken]
        return min(free, default='', key=lambda n: (
            n in here, c.graph.shortest_dist(r.heading or r.node, n), n))

    def gate(self, r) -> None:
        """조리대로 가는 단계를 시작하기 전에 차례를 보고 단계를 고친다.

        차례를 받을 수 있으면 바로 가게 두고, 아니면 대기 자리를 들르는
        단계를 끼워 넣는다. 이미 끼워 넣었으면 다시 판단한다.

        Args:
            r: 로봇(임무 진행 중).
        """
        t = r.task
        if not self.spec or not self._target(t):
            return
        self.strip(t)
        ready = self.core.food_ready(t)
        if self.inside(r) and self.owner in ('', r.id):
            self.owner, self.been = r.id, True
            if ready:
                return
            # 조리대에 서서 다음 음식을 기다림. 음식이 준비된 로봇이 줄에
            # 있으면 통로로 나가 자리를 비움
            spot = self._spot(r) if self._ready(r.id) else ''
            if not spot:
                self._insert(t)
                return
            near = self.core.graph.dist
            self._insert(t, min(self.exits, key=lambda n: near(n, spot)),
                         spot)
            return
        if self.owner == r.id and ready:
            return
        if (not self.owner and ready and not self._ready(r.id)
                and not any(self.inside(o) for o in self.core.robots.values()
                            if o.id != r.id)):
            self._take(r, 'free')
            return
        spot = self._spot(r)
        self._insert(t, *([spot] if spot else []))

    def wait(self, r) -> None:
        """기다리는 단계를 시작한다(줄 순서는 처음 온 시각)."""
        if r.id not in self.arrived:
            self.arrived[r.id] = self.core.now
            self.core.io.log('COUNTER_WAIT', robot_id=r.id, zone_id=r.node,
                             task_id=r.task.id,
                             reason=f'owner={self.owner or "none"} '
                             f'food={self.core.food_ready(r.task)}')

    # ------------------------------------------------------------ 차례
    def _take(self, r, why: str) -> None:
        """차례를 준다."""
        self.owner, self.been = r.id, False
        since = self.arrived.pop(r.id, None)
        waited = '' if since is None else f' waited={self.core.now - since:.1f}'
        self.core.io.log('COUNTER_TURN', robot_id=r.id, zone_id=r.node,
                         task_id=r.task.id, reason=why + waited)

    def _drop(self, why: str) -> None:
        """차례를 거둔다."""
        r = self.core.robots[self.owner]
        self.core.io.log('COUNTER_FREE', robot_id=r.id, zone_id=r.node,
                         task_id=r.task.id if r.task else '', reason=why)
        self.owner, self.been = '', False

    def _go(self, r, why: str) -> None:
        """줄에 선 로봇에게 차례를 주고 바로 보낸다."""
        self._take(r, why)
        self.strip(r.task)
        self.core._run_phase(r)

    def _requeue(self, r) -> None:
        """차례를 놓은 로봇을 줄 뒤로 보낸다.

        보류 중이면 재개할 때 gate 가 다시 판단하므로 그대로 둔다. 끊긴
        로봇은 다시 연결되면 대기 자리로 가도록 목적지만 바꾼다.
        """
        c, t = self.core, r.task
        self.arrived.pop(r.id, None)
        if not self._wants(r) or t.state != 'IN_PROGRESS':
            return
        if r.online and not r.estop:
            c._run_phase(r)
            return
        self.strip(t)
        spot = self._spot(r)
        self._insert(t, *([spot] if spot else []))
        if r.route:
            c._stop_route(r)
        r.yield_to = r.yield_from = ''
        r.pending_goal = (spot or r.node, 'NORMAL', c.now)

    def _lost(self, o) -> str:
        """조리대 안쪽에 들어가지 않은 로봇이 차례를 놓아야 하는 이유."""
        t = o.task
        if t is None or t.state not in ('IN_PROGRESS', 'SUSPENDED'):
            return 'task_ended'
        if not o.online:
            return 'offline'
        if o.estop:
            return 'stopped'
        if t.state == 'SUSPENDED':
            return f'suspended={t.reason}'
        return '' if self._target(t) else 'task_changed'

    def tick(self) -> None:
        """차례를 거두고, 바꾸고, 다음 로봇에게 준다(관제 주기마다)."""
        if not self.spec:
            return
        robots = self.core.robots
        for rid in list(self.arrived):
            if not self._waiting(robots[rid]):
                del self.arrived[rid]
        o = robots.get(self.owner)
        if o is not None:
            if self.inside(o):
                # 들어가는 중이거나 안에 서 있으면, 멈췄거나 끊겼어도 길이
                # 막힌 것이므로 차례를 거두지 않음
                self.been = self.been or o.node in self.inner
            else:
                why = 'left' if self.been else self._lost(o)
                if why:
                    self._drop(why)
                    self._requeue(o)
        if not self.owner:
            # 차례 없이 안쪽에 선 로봇(관제를 다시 켠 뒤 등)이 있으면 그 로봇
            for r in robots.values():
                if self.inside(r):
                    self.owner, self.been = r.id, r.node in self.inner
                    break
        self._move_waiters()
        o, ready = robots.get(self.owner), self._ready(self.owner)
        if o is not None and ready and not self.been:
            far = not {o.node, o.heading} & (
                self.inner | set(self.exits) | set(self.spots))
            if far:  # 아직 멀면 먼저 와서 기다리는 로봇에게
                self._drop('far')
                self._go(ready[0], f'swap_from={o.id}')
                self._requeue(o)
        elif o is not None and ready and self._waiting(o):
            self.core._run_phase_again(o)  # 조리대에 서서 음식을 기다리던 로봇
        if not self.owner:
            self._next()

    def _move_waiters(self) -> None:
        """조리대에서 기다리던 로봇의 음식이 되면 잇고, 자리가 나면 옮긴다."""
        c = self.core
        for r in c.robots.values():
            if not self._waiting(r) or not self._active(r):
                continue
            if self.inside(r):
                if self.owner == r.id and c.food_ready(r.task):
                    self.arrived.pop(r.id, None)
                    c._run_phase_again(r)
            elif r.node not in self.spots and not r.route \
                    and not r.pending_goal and self._spot(r):
                c._run_phase_again(r)

    def _next(self) -> None:
        """비어 있는 차례를 줄 앞 로봇, 없으면 오는 중인 로봇에게 준다."""
        c = self.core
        ready = self._ready()
        if ready:
            self._go(ready[0], 'queue')
            return
        coming = [r for r in c.robots.values()
                  if self._active(r) and not self._waiting(r)
                  and is_mark(r.task.phases[r.task.pi])
                  and c.food_ready(r.task) and not r.yield_to]
        if coming:
            self._go(min(coming, key=lambda r: (c.graph.shortest_dist(
                r.heading or r.node, self.spec['approach']), r.id)), 'coming')
