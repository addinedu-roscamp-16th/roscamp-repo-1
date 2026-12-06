"""출발 전 실패한 경로 뒤 홈 이탈 시험(작업 지시 36, B-13, T-100).

[수정 2026-12-05] 작업 지시 36 신규: 홈에 선 로봇이 첫 허가를 받은 뒤 한
구간도 가지 않고 경로가 실패(ARM_OFFLINE 등)하면 heading 이 허가한 노드로
남아, 취소(CANCEL_TASK) 뒤 홈 복귀 경로가 그 노드(B5)에서 시작했다. 로봇은
경로 첫 노드까지 허가 없이 가므로 홈을 나갔다 돌아왔다(3차 연동테스트).
구간 중간에 선 로봇의 heading 은 그대로 써야 한다.
"""
import math

import pytest

from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel

V07 = 'test_map_v07'
HOMES = {'pinky1': 'H1', 'pinky2': 'H2', 'pinky3': 'H3'}


@pytest.fixture(autouse=True)
def _v07(monkeypatch: pytest.MonkeyPatch) -> None:
    """시험 동안 FRYBOT_MAP_ID 를 test_map_v07 로 둔다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', V07)


class _StartFailFleet(MockFleet):
    """허가를 받은 로봇의 경로를 정한 곳에서 실패로 끝내는 모의.

    Attributes:
        fail_reason: 돌려줄 실패 이유('' 이면 주입 안 함).
        fail_after: 출발 노드에서 이 거리(m) 넘게 간 뒤 실패(0 이면 출발 전).
        sent: 관제가 보낸 경로 (로봇, 경로 번호, 노드 목록).
        hits: 주입한 실패 (로봇, 경로 번호, 그때 heading).
    """

    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self.fail_reason, self.fail_after = '', 0.0
        self.sent, self.hits = [], []

    def send_route(self, robot_id, task_id, plan_version, mode, visit_id,
                   steps):
        """보낸 경로를 기록하고 모의 로봇에 넘긴다."""
        self.sent.append((robot_id, plan_version, [s.node for s in steps]))
        super().send_route(robot_id, task_id, plan_version, mode, visit_id,
                           steps)

    def _move(self, bot) -> None:
        """허가가 난 경로를 fail_after 지점에서 실패로 끝낸다(한 번)."""
        r = self.core.robots[bot.id]
        if self.fail_reason and bot.route and r.heading \
                and r.heading != r.node:
            nx, ny = self.core.graph.nodes[r.node]
            if math.hypot(bot.x - nx, bot.y - ny) >= self.fail_after:
                self.hits.append((bot.id, bot.pv, r.heading))
                reason, self.fail_reason = self.fail_reason, ''
                bot.route = None
                self.core.on_route_result(bot.id, bot.pv, False, reason,
                                          bot.reached)
                return
        super()._move(bot)


def _world() -> _StartFailFleet:
    """pinky1~3 을 H1~H3 에 둔 모의 관제(test_map_v07)."""
    w = _StartFailFleet(['pinky1', 'pinky2', 'pinky3'],
                        TimeModel('ideal', 0.08), dt=0.1, pv_base=0,
                        scheduler='min_cost_eta_rh', planner='sipp')
    for rid, node in HOMES.items():
        w.place(rid, node)
    for _ in range(5):
        w.step()
    return w


def _run(w: _StartFailFleet, seconds: float) -> None:
    """모의 시각을 seconds 만큼 돌린다."""
    end = w.t + seconds
    while w.t < end:
        w.step()


def _fail_at_start(reason: str) -> tuple:
    """SERVE 를 받은 로봇이 첫 허가 뒤 출발 전에 reason 으로 실패.

    Returns:
        (모의, 임무 번호, 로봇 id, 실패한 경로 번호).
    """
    w = _world()
    w.fail_reason = reason
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 5.0)
    assert len(w.hits) == 1, w.hits
    rid, pv, heading = w.hits[0]
    assert heading != HOMES[rid]
    assert w.core.tasks[tid].state == 'SUSPENDED'
    assert w.core.tasks[tid].reason == reason
    return w, tid, rid, pv


def _routes_after(w: _StartFailFleet, rid: str, pv: int) -> list:
    """rid 에 pv 뒤로 보낸 경로의 노드 목록들."""
    return [nodes for r, p, nodes in w.sent if r == rid and p > pv]


@pytest.mark.parametrize('reason', ['ARM_OFFLINE', 'ARM_TIMEOUT',
                                    'ARM_BUSY'])
def test_cancel_after_failed_start_stays_home(reason):
    """출발 전 실패 → 보류 → 취소: 홈을 나가는 경로가 없어야 한다(B-13)."""
    w, tid, rid, pv = _fail_at_start(reason)
    r = w.core.robots[rid]
    assert r.heading == '' and r.node == HOMES[rid]
    assert r.held == {HOMES[rid]}
    ok, msg = w.core.command('CANCEL_TASK', tid)
    assert ok, msg
    _run(w, 20.0)
    for nodes in _routes_after(w, rid, pv):
        assert nodes[0] == HOMES[rid], nodes
    bot = w.bots[rid]
    hx, hy = w.core.graph.nodes[HOMES[rid]]
    assert math.hypot(bot.x - hx, bot.y - hy) < 1e-6


def test_retry_after_failed_start_departs_from_home():
    """출발 전 실패 → 보류 → RETRY_TASK: 다음 경로는 홈에서 시작."""
    w, tid, rid, pv = _fail_at_start('ARM_OFFLINE')
    ok, msg = w.core.command('RETRY_TASK', tid)
    assert ok, msg
    _run(w, 5.0)
    nxt = _routes_after(w, rid, pv)
    assert nxt and nxt[0][0] == HOMES[rid], nxt
    _run(w, 250.0)
    assert w.core.tasks[tid].state == 'DONE'


def test_mid_segment_failure_keeps_heading():
    """구간 중간에서 실패한 로봇은 heading 을 그대로 쓴다(앞 노드로 복귀)."""
    w = _world()
    w.fail_reason, w.fail_after = 'ARM_OFFLINE', 0.08
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 10.0)
    assert len(w.hits) == 1, w.hits
    rid, pv, heading = w.hits[0]
    r = w.core.robots[rid]
    assert r.heading == heading and r.node == HOMES[rid]
    ok, msg = w.core.command('CANCEL_TASK', tid)
    assert ok, msg
    _run(w, 5.0)
    nxt = _routes_after(w, rid, pv)
    assert nxt and nxt[0][0] == heading, nxt
    assert w.core.tasks[tid].state == 'CANCELED'
