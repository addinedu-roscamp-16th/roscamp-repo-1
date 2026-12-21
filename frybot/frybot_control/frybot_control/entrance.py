"""입구 자리(ENTRANCE)에서 손님 쪽으로 돌고 인사하는 동안의 자리 잡기.

[수정 2026-12-21] 작업 지시 93(T-152): 신규. 입구 자리에서 돌면 트레이가 옆
자리(v08: C3·B4)의 로봇에 닿을 수 있어, 안내 로봇에 입구 허가를 줄 때 바로
이어진 자리를 함께 잡고 입구를 떠날 때까지 놓지 않는다. 옆 자리가 오래 차
있으면 잡지 않고 들어가 돌지 않고 인사한다.

도는 것은 로봇이 한다. 관제는 입구 한 노드짜리 GUIDE 경로를 보내고 그 결과를
기다린다(예전 판 로봇은 돌지 않고 바로 끝냄). 손님을 볼 방향은 roadmap.json 의
stations.greet_yaw_deg 이고, 없는 지도에서는 아무 일도 하지 않는다.
"""
from __future__ import annotations

import dataclasses
import math

from .planners.base import Step

TURN_EST = 3.0  # 도는 데 걸리는 예상 시간(초, 다른 로봇의 계획용)
TURN_LIMIT = 12.0  # 이 시간(초) 안에 결과가 없으면 돌지 않고 인사
CANCEL_WAIT = 2.0  # 회전을 취소한 뒤 결과를 기다리는 최대 시간(초)
RESEND_SEC = 0.5  # 정지 해제 직후 되돌아온 회전을 다시 보내기까지(초)
RESEND_MAX = 5  # 다시 보내는 최대 횟수
NEAR = 0.10  # 입구에서 이보다 멀면(m) 돌지 않음
STOPPED = ('E_STOP', 'FMS_RESTART', 'PREEMPTED', 'CANCELED')


@dataclasses.dataclass
class _Turn:
    """로봇에 보낸 회전 하나."""

    pv: int  # 경로 번호
    left: float = TURN_LIMIT  # 남은 제한 시간(초, 끊긴 동안은 줄지 않음)
    canceled: float | None = None  # 취소를 보낸 시각


class Entrance:
    """안내 로봇의 입구 옆 자리 잡기와 회전 단계를 맡는다.

    Attributes:
        node: 입구 노드('' = 이 지도에서는 쓰지 않음).
        sides: 함께 잡는 자리. 입구를 거쳐야만 드나드는 자리(H1)는 뺀다.
        held: 로봇 id -> 지금 함께 잡고 있는지(자리 전체를 한 번에 잡음).
    """

    def __init__(self, core, wait_sec: float, tol_deg: float) -> None:
        """관제와 설정을 받는다.

        Args:
            core: FleetCore.
            wait_sec: 옆 자리가 비기를 기다리는 최대 시간(초).
            tol_deg: 손님 쪽에서 벗어난 각이 이 안이면 돌지 않음(도).
        """
        self.core, self.wait_sec = core, wait_sec
        self.tol = math.radians(tol_deg)
        g = core.graph
        self.yaw = g.greet_yaw
        self.node = g.resolve('ENTRANCE') if self.yaw is not None else ''
        self.sides = tuple(sorted(
            n for n, _ in g.adj.get(self.node, ()) if len(g.adj[n]) > 1))
        self.held: set[str] = set()
        self._wait: dict[str, list] = {}  # 로봇 -> [임무, 기다린 초, 시각]
        self._skip: dict[str, str] = {}  # 로봇 -> 잡지 않기로 한 임무
        self._turns: dict[str, _Turn] = {}
        self._last: dict[str, int] = {}  # 로봇 -> 마지막 회전의 경로 번호
        self._again: dict[str, tuple] = {}  # 로봇 -> (횟수, 다시 보낼 시각)

    # ------------------------------------------------------------ 상태 읽기
    def phases(self) -> list:
        """안내 임무에 넣을 회전 단계(쓰지 않는 지도는 빈 목록)."""
        return [('turn', 'GREET', TURN_EST)] if self.node else []

    def side_nodes(self, rid: str) -> tuple:
        """로봇이 함께 잡고 있는 자리."""
        return self.sides if rid in self.held else ()

    def _guiding(self, r) -> bool:
        """안내 임무를 진행 중인 로봇인지."""
        return (r.task is not None and r.task.type == 'GUIDE'
                and r.task.state == 'IN_PROGRESS' and not r.estop)

    def _in_turn(self, r) -> bool:
        """회전 단계에 있는지."""
        t = r.task
        return (self._guiding(r) and t.pi < len(t.phases)
                and t.phases[t.pi][0] == 'turn')

    def _skipped(self, r) -> bool:
        """이번 임무에서는 옆 자리를 잡지 않기로 했는지."""
        return r.task is not None and self._skip.get(r.id) == r.task.id

    def _blocker(self, r) -> str | None:
        """옆 자리를 잡았거나 그 위에 벗어나 서 있는 다른 로봇."""
        for n in self.sides:
            owner = self.core.locks.get(n)
            if owner not in (None, r.id):
                return owner
            owner = self.core._pos_blocker(n, r.id)
            if owner is not None:
                return owner
        return None

    def _useless(self, r, who: str) -> bool:
        """기다려도 옆 자리가 비지 않는지(막은 로봇도 입구로 오려 함).

        내가 입구에 서 있거나, 둘 다 옆 자리에서 안내로 입구에 들어가려고
        서로를 기다리면 빌 수 없다. 뒤의 경우 우선순위가 높은 쪽만 먼저
        들어가고, 다른 쪽은 그 뒤에 자리를 잡고 돈다.
        """
        o = self.core.robots[who]
        if not o.route or not 0 <= o.idx < len(o.route) - 1 \
                or o.idx != o.granted \
                or o.route[o.idx + 1].node != self.node:
            return False
        if r.node == self.node:
            return True
        return (r.node in self.sides and o.goal == self.node
                and self._guiding(o)
                and self.core._rank(r) > self.core._rank(o))

    def until(self, o) -> float:
        """로봇 o 가 옆 자리를 놓을 것으로 보는 시각(다른 로봇의 계획용)."""
        c = self.core
        if not o.route:
            return c.now + c._hold_estimate(o)
        ahead = o.route[max(o.idx, 0):]
        if ahead[-1].node == self.node:  # 입구로 가는 중
            return ahead[-1].arrive + c._hold_estimate(o, at_goal=True)
        # 입구를 떠나는 중: 다음 자리에 닿을 때
        return ahead[1].arrive if len(ahead) > 1 else c.now + 4.0

    # ------------------------------------------------------------ 자리 잡기
    def allow(self, r, nxt: str) -> bool:
        """입구 허가를 지금 내도 되는지. 되면 옆 자리도 함께 잡는다.

        Args:
            r: 허가를 기다리는 로봇.
            nxt: 다음 노드(다른 로봇이 막지 않음을 이미 확인함).

        Returns:
            허가를 미뤄야 하면 False. 안내로 입구에 가는 로봇이 아니면
            늘 True.
        """
        if (not self.node or nxt != self.node or r.goal != self.node
                or r.mode != 'NORMAL' or not self._guiding(r)):
            return True
        return self._take_or_wait(r)

    def _take(self, r) -> None:
        for n in self.sides:
            self.core.locks[n] = r.id
        self.held.add(r.id)
        self._wait.pop(r.id, None)
        self.core.io.log('GREET_HOLD', robot_id=r.id, zone_id=self.node,
                         task_id=r.task.id, result='OK',
                         reason='with=' + ','.join(self.sides))

    def _take_or_wait(self, r) -> bool:
        """자리를 잡았거나 포기했으면 True, 더 기다려야 하면 False."""
        if r.id in self.held or self._skipped(r):
            return True
        who, now = self._blocker(r), self.core.now
        if who is None:
            self._take(r)
            return True
        w = self._wait.get(r.id)
        if w is None or w[0] != r.task.id:
            w = self._wait[r.id] = [r.task.id, 0.0, now]
            self.core.io.log('GREET_HOLD', robot_id=r.id, zone_id=self.node,
                             task_id=r.task.id, result='WAIT',
                             reason=f'held_by={who}')
        # 정지·끊김으로 묻지 않은 동안은 기다린 시간에 넣지 않음
        w[1] += min(now - w[2], 0.5)
        w[2] = now
        if w[1] < self.wait_sec and not self._useless(r, who):
            return False
        self._wait.pop(r.id)
        self._skip[r.id] = r.task.id
        self.core.io.log('GREET_HOLD', robot_id=r.id, zone_id=self.node,
                         task_id=r.task.id, result='SKIP',
                         reason=f'held_by={who} waited={w[1]:.1f}s')
        return True

    def _release(self, r) -> None:
        """함께 잡은 자리를 놓는다(지나는 중이거나 선 자리의 락은 둠)."""
        self.held.discard(r.id)
        for n in self.sides:
            if self.core.locks.get(n) == r.id and n not in r.held \
                    and n not in self.core.clear.nodes(r.id):
                del self.core.locks[n]
        self.core.io.log('GREET_HOLD', robot_id=r.id, zone_id=self.node,
                         result='RELEASE', reason='')

    def _keep(self, r) -> None:
        """떠났거나 안내가 끝났으면 놓고, 이어 가는 안내면 다시 잡는다."""
        # 끊긴 로봇은 어디 있는지 모르고, 도는 중이면 아직 자리가 필요함
        if not r.online or r.id in self._turns:
            return
        # 입구에서 홈으로 들어가는 중에 안내를 맡은 로봇은 다시 올 때 잡음
        near = (r.heading == self.node or r.node == self.node
                and (not r.heading or r.mode == 'GUIDE'))
        want = near and self._guiding(r) and not self._skipped(r)
        if r.id in self.held and (not want or any(
                self.core.locks.get(n) != r.id for n in self.sides)):
            self._release(r)
        if want and r.id not in self.held and self._blocker(r) is None:
            self._take(r)

    # ------------------------------------------------------------ 회전
    def tick(self, dt: float) -> None:
        """회전 단계를 진행하고, 잡은 자리를 확인한다(관제 주기마다).

        Args:
            dt: 지난 주기부터의 시간(초).
        """
        if not self.node:
            return
        for r in self.core.robots.values():
            turn = self._turns.get(r.id)
            if turn and (r.plan_version != turn.pv or (
                    turn.canceled is not None
                    and self.core.now - turn.canceled > CANCEL_WAIT)):
                self._turns.pop(r.id)  # 새 경로가 선점했거나 결과가 안 옴
            elif turn and turn.canceled is None and not self._in_turn(r):
                turn.canceled = self.core.now  # 정지·보류·취소: 바로 멈춤
                self.core.io.cancel_route(r.id)
            if not self._in_turn(r):
                self._again.pop(r.id, None)
            elif r.online:
                self._turn(r, dt)
            self._keep(r)

    def _turn(self, r, dt: float) -> None:
        """회전 단계 한 주기: 자리를 잡고, 필요하면 회전을 보낸다."""
        c, turn = self.core, self._turns.get(r.id)
        if turn:
            turn.left -= dt
            if turn.canceled is None and turn.left <= 0:
                c.io.cancel_route(r.id)
                self._done(r, 'TIMEOUT')
            return
        if c.now < self._again.get(r.id, (0, 0.0))[1]:
            return
        off = math.dist((r.x, r.y), c.graph.nodes[self.node])
        if off > NEAR:
            self._done(r, 'OFF_NODE', f'off={off:.2f}m')
            return
        if not self._take_or_wait(r):
            return
        err = abs(math.remainder(self.yaw - r.yaw, math.tau))
        if self._skipped(r):
            self._done(r, 'SKIP')
        elif err <= self.tol:
            self._done(r, 'NO_NEED', f'off={math.degrees(err):.0f}deg')
        else:
            r.plan_version += 1
            self._last[r.id] = r.plan_version
            self._turns[r.id] = _Turn(r.plan_version)
            c.io.log('GREET_TURN', robot_id=r.id, zone_id=self.node,
                     task_id=r.task.id, plan_version=r.plan_version,
                     result='START', reason=f'off={math.degrees(err):.0f}deg')
            c.io.send_route(r.id, r.task.id, r.plan_version, 'GUIDE',
                            r.task.visit_id, [Step(self.node, c.now, c.now)])

    def _done(self, r, result: str, reason: str = '') -> None:
        """회전 단계를 끝내고 다음 단계(인사)로 넘긴다."""
        self._turns.pop(r.id, None)
        self._again.pop(r.id, None)
        self.core.io.log('GREET_TURN', robot_id=r.id, zone_id=self.node,
                         task_id=r.task.id, result=result, reason=reason)
        r.task.pi += 1
        self.core._run_phase(r)

    def result(self, r, pv: int, success: bool, reason: str) -> bool:
        """로봇의 경로 결과가 회전의 것이면 처리한다.

        실패해도 임무를 보류하지 않고 인사로 넘어간다. 정지가 막 풀린
        로봇이 돌려준 것은 잠시 뒤 다시 보낸다.

        Args:
            r: 로봇.
            pv: 결과가 속한 경로 번호.
            success: 성공 여부.
            reason: 실패 이유.

        Returns:
            회전의 결과였으면 True(다른 경로로 다루지 않음).
        """
        if self._last.get(r.id) != pv:
            return False
        turn = self._turns.pop(r.id, None)
        if turn is None or turn.canceled is not None or not self._in_turn(r):
            return True
        tries = self._again.get(r.id, (0, 0.0))[0] + 1
        if success:
            self._done(r, 'OK')
        elif reason in STOPPED and tries <= RESEND_MAX:
            self._again[r.id] = (tries, self.core.now + RESEND_SEC)
        else:
            self._done(r, 'FAIL', reason)
        return True
