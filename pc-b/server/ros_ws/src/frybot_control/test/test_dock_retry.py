"""도킹 구간 실패 뒤 재시도 경로 시험(작업 지시 30, R05-01·R05-18).

[수정 2026-12-05] 작업 지시 30 신규: 도크로 들어가다 선 로봇(DOCK_BLOCKED,
REJECTED, FMS_RESTART, 해제 직후의 E_STOP)의 재시도 경로가 도크 한 노드
(['D1_STOP'])가 되어 로봇이 일반 Nav2 구간으로 도크에 들어가던 것. 재시도
경로는 도크 앞 노드(진입 노드)에서 시작해 도크로 끝나야 한다.
모의 로봇이 도크 마지막 구간에서 도크 6 cm 앞에 서서 실패를 돌려준다.
"""
import math

import pytest

from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel

V07 = 'test_map_v07'
# 후진 도크 -> 그 앞 노드(진입 노드), test_map_v07
ENTRY = {'D1_STOP': 'D1_IN', 'H1': 'B5', 'H2': 'C3', 'H3': 'A5'}


@pytest.fixture(autouse=True)
def _v07(monkeypatch: pytest.MonkeyPatch) -> None:
    """시험 동안 FRYBOT_MAP_ID 를 test_map_v07 로 둔다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', V07)


class _InjectFleet(MockFleet):
    """도크 마지막 구간에서 도크 6 cm 앞에 서서 실패를 돌려주는 모의.

    Attributes:
        inject: 도크 노드 -> 남은 주입 횟수.
        reason: 돌려줄 실패 이유.
        sent: 관제가 보낸 경로 (로봇, 경로 번호, 노드 목록).
        hits: 주입한 실패 (로봇, 도크, 경로 번호).
    """

    def __init__(self, *args, inject=None, reason='DOCK_BLOCKED', **kw):
        super().__init__(*args, **kw)
        self.inject = dict(inject or {})
        self.reason = reason
        self.sent, self.hits = [], []

    def send_route(self, robot_id, task_id, plan_version, mode, visit_id,
                   steps):
        """보낸 경로를 기록하고 모의 로봇에 넘긴다."""
        self.sent.append((robot_id, plan_version, [s.node for s in steps]))
        super().send_route(robot_id, task_id, plan_version, mode, visit_id,
                           steps)

    def _move(self, bot) -> None:
        """도킹 구간(2노드 이상 경로의 마지막 구간)이면 6 cm 앞에서 실패."""
        route, tgt = bot.route, bot.reached + 1
        if route and 0 < tgt == len(route) - 1:
            node, tx, ty = route[tgt]
            if (self.inject.get(node, 0) > 0
                    and math.hypot(tx - bot.x, ty - bot.y) <= 0.06):
                self.inject[node] -= 1
                self.hits.append((bot.id, node, bot.pv))
                bot.route = None
                self.core.on_route_result(bot.id, bot.pv, False,
                                          self.reason, bot.reached)
                return
        super()._move(bot)


def _world(**kw) -> _InjectFleet:
    """pinky1~3 을 H1~H3 에 둔 모의 관제(test_map_v07)."""
    w = _InjectFleet(['pinky1', 'pinky2', 'pinky3'],
                     TimeModel('ideal', 0.08), dt=0.1, pv_base=0,
                     scheduler='min_cost_eta_rh', planner='sipp', **kw)
    for rid, node in (('pinky1', 'H1'), ('pinky2', 'H2'), ('pinky3', 'H3')):
        w.place(rid, node)
    for _ in range(5):
        w.step()
    return w


def _run(w: _InjectFleet, seconds: float) -> None:
    """모의 시각을 seconds 만큼 돌린다."""
    end = w.t + seconds
    while w.t < end:
        w.step()


def _routes_after(w: _InjectFleet, rid: str, pv: int) -> list:
    """rid 에 pv 뒤로 보낸 경로의 노드 목록들."""
    return [nodes for r, p, nodes in w.sent if r == rid and p > pv]


def _one_node_dock_routes(w: _InjectFleet) -> list:
    """도크 한 노드짜리 경로(일반 구간으로 도크에 들어가는 경로)."""
    return [s for s in w.sent if len(s[2]) == 1 and s[2][0] in ENTRY]


def test_dock_blocked_retry_starts_from_the_entry_node():
    """D1_STOP 에서 DOCK_BLOCKED -> 재시도 경로는 D1_IN 에서 D1_STOP 까지."""
    w = _world(inject={'D1_STOP': 1})
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 60.0)
    assert len(w.hits) == 1
    rid, dock, pv = w.hits[0]
    nxt = _routes_after(w, rid, pv)
    assert nxt, 'no retry route'
    assert nxt[0][0] == 'D1_IN' and nxt[0][-1] == 'D1_STOP'
    assert len(nxt[0]) >= 2
    assert not _one_node_dock_routes(w)
    assert any(e['event'] == 'DOCK_REENTRY' for e in w.events)
    _run(w, 200.0)
    assert w.core.tasks[tid].state == 'DONE'


def test_home_dock_blocked_retry_starts_from_the_entry_node():
    """홈(H1~H3) 도킹에서 DOCK_BLOCKED -> 재시도는 그 홈의 앞 노드에서."""
    w = _world()
    tid = w.core.submit_task('SERVE', table_id=4, menu='FRIED')
    _run(w, 40.0)
    w.inject = {'H1': 1, 'H2': 1, 'H3': 1}
    _run(w, 250.0)
    assert w.core.tasks[tid].state == 'DONE'
    assert w.hits, 'no home docking was blocked'
    for rid, dock, pv in w.hits:
        nxt = _routes_after(w, rid, pv)
        assert nxt and nxt[0][0] == ENTRY[dock] and nxt[0][-1] == dock
    assert not _one_node_dock_routes(w)


def test_dock_blocked_over_retries_suspends_the_task():
    """계속 막히면 route_retries 번 재시도 뒤 보류(SUSPENDED, DOCK_BLOCKED)."""
    w = _world(inject={'D1_STOP': 99})
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 150.0)
    task = w.core.tasks[tid]
    assert task.state == 'SUSPENDED' and task.reason == 'DOCK_BLOCKED'
    assert len(w.hits) == w.core.route_retries + 1
    assert not _one_node_dock_routes(w)


@pytest.mark.parametrize('reason', ['REJECTED', 'FMS_RESTART', 'E_STOP'])
def test_other_failures_in_the_dock_segment_restart_from_entry(reason):
    """도킹 구간의 REJECTED·FMS_RESTART·해제 직후 E_STOP 도 진입 노드부터."""
    w = _world(inject={'D1_STOP': 1}, reason=reason)
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 60.0)
    assert len(w.hits) == 1
    rid, _, pv = w.hits[0]
    nxt = _routes_after(w, rid, pv)
    assert nxt and nxt[0][0] == 'D1_IN' and nxt[0][-1] == 'D1_STOP'
    assert not _one_node_dock_routes(w)
    _run(w, 200.0)
    assert w.core.tasks[tid].state == 'DONE'
