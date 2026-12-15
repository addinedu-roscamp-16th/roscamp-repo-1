"""작업 지시 53(T-121): 막힌 길 처리 — 10 초 기다림 → 우회 → 알람.

[수정 2026-12-14] 작업 지시 53 신규. 2026-12-14 실기기 M0027 은 A·B 통로가
모두 막히자 A 실패 → B 우회 → B 실패 → A 우회를 끝없이 되풀이했다(노드
도착 때 fail_count 가 0 이 됨). 모의 로봇이 막힌 구간의 장애물 10 cm 앞에서
5 cm 물러나 NAV2_FAILED 를 돌려준다(Nav2 3회 실패·T-63 물러남에 해당).
"""
import math

import pytest

from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel

V07 = 'test_map_v07'


@pytest.fixture(autouse=True)
def _v07(monkeypatch: pytest.MonkeyPatch) -> None:
    """시험 동안 FRYBOT_MAP_ID 를 test_map_v07 로 둔다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', V07)


class _BlockFleet(MockFleet):
    """막힌 구간(두 노드 사이 가운데의 장애물)에서 NAV2_FAILED 를 내는 모의.

    Attributes:
        blocks: 막힌 구간 {frozenset({a, b})}.
        sent: 관제가 보낸 경로 (로봇, 경로 번호, 노드 목록).
        hits: 주입한 실패 (로봇, 막힌 구간).
    """

    def __init__(self, *args, blocks=(), **kw):
        super().__init__(*args, **kw)
        self.blocks = {frozenset(b) for b in blocks}
        self.sent, self.hits = [], []

    def send_route(self, robot_id, task_id, plan_version, mode, visit_id,
                   steps):
        """보낸 경로를 기록하고 모의 로봇에 넘긴다."""
        self.sent.append((robot_id, plan_version, [s.node for s in steps]))
        super().send_route(robot_id, task_id, plan_version, mode, visit_id,
                           steps)

    def _obstacle_ahead(self, bot):
        """다음 목표로 가는 길 10 cm 안에 장애물이 있으면 그 점."""
        tgt = bot.reached + 1
        if not bot.route or tgt >= len(bot.route):
            return None
        _, tx, ty = bot.route[tgt]
        nodes = self.core.graph.nodes
        for b in self.blocks:
            a, c = sorted(b)
            ox = (nodes[a][0] + nodes[c][0]) / 2
            oy = (nodes[a][1] + nodes[c][1]) / 2
            dx, dy = tx - bot.x, ty - bot.y
            seg = math.hypot(dx, dy)
            if seg < 1e-6:
                continue
            u = ((ox - bot.x) * dx + (oy - bot.y) * dy) / seg
            off = abs((ox - bot.x) * dy - (oy - bot.y) * dx) / seg
            if 0.0 < u <= 0.10 and u < seg and off < 0.02:
                return b, ox, oy
        return None

    def _move(self, bot) -> None:
        """장애물 10 cm 앞이면 5 cm 물러나 NAV2_FAILED."""
        hit = self._obstacle_ahead(bot)
        if hit and (bot.reached == -1 or bot.reached + 1 <= bot.granted):
            b, ox, oy = hit
            d = math.hypot(ox - bot.x, oy - bot.y)
            bot.x -= (ox - bot.x) / d * 0.05
            bot.y -= (oy - bot.y) / d * 0.05
            self.hits.append((bot.id, tuple(sorted(b))))
            pv, bot.route = bot.pv, None
            self.core.on_route_result(bot.id, pv, False, 'NAV2_FAILED',
                                      bot.reached)
            return
        super()._move(bot)


def _world(blocks=(), robots=('pinky2',), start=None) -> _BlockFleet:
    """test_map_v07 모의(기본: pinky2 를 A1 에 둠)."""
    w = _BlockFleet(list(robots), TimeModel('ideal', 0.08), dt=0.1,
                    pv_base=0, scheduler='min_cost_eta_rh', planner='ccbs',
                    blocks=blocks)
    for rid, node in (start or {'pinky2': 'A1'}).items():
        w.place(rid, node)
    for _ in range(5):
        w.step()
    return w


def _run(w: _BlockFleet, seconds: float, until=None) -> float:
    """모의 시각을 seconds 만큼(또는 until() 이 참일 때까지) 돌린다."""
    end = w.t + seconds
    while w.t < end:
        w.step()
        if until and until():
            break
    return w.t


def _logs(w: _BlockFleet, event: str, reason: str = '') -> list:
    """event(이유에 reason 이 든) 기록."""
    return [x for x in w.events if x['event'] == event
            and reason in str(x.get('reason', ''))]


def _move(w: _BlockFleet, rid: str = 'pinky2', node: str = 'H2') -> str:
    """관리자 이동 명령을 보내고 임무 id 를 돌려준다."""
    ok, msg = w.core.command('MOVE_TO_VERTEX', rid, node)
    assert ok, msg
    return w.core.robots[rid].task.id


def _at(w: _BlockFleet, rid: str, node: str) -> bool:
    r = w.core.robots[rid]
    return r.node == node and not r.route and not r.heading


A_BLOCK = ('A2', 'A3')
B_BLOCK = ('B2', 'B3')


def test_one_block_waits_then_detours_and_arrives() -> None:
    """(a) 한 구간 막힘: 10 s 기다림 → 같은 길 실패 → 우회 → 도착."""
    w = _world([A_BLOCK])
    _move(w)
    _run(w, 300, lambda: _at(w, 'pinky2', 'H2'))
    assert _at(w, 'pinky2', 'H2')
    waits = _logs(w, 'BLOCK_WAIT')
    assert len(waits) == 1
    assert len(_logs(w, 'ROUTE_RETRY', 'detour=1/2')) == 1
    # 첫 실패와 두 번째(같은 길) 실패 사이가 10 s 이상
    assert len(w.hits) == 2
    assert not _logs(w, 'ALERT', 'PATH_BLOCKED')
    assert w.core.robots['pinky2'].blk_key is None


def test_block_cleared_within_wait_goes_same_way() -> None:
    """(b) 10 s 안에 트임 → 우회 없이 같은 길로 도착."""
    w = _world([A_BLOCK])
    _move(w)
    _run(w, 120, lambda: bool(w.hits))
    w.blocks.clear()
    _run(w, 5)
    _run(w, 300, lambda: _at(w, 'pinky2', 'H2'))
    assert _at(w, 'pinky2', 'H2')
    assert not _logs(w, 'ROUTE_RETRY', 'detour=')
    routes = [s[2] for s in w.sent if s[0] == 'pinky2']
    assert 'A3' in routes[-1]  # 마지막 경로가 A 통로


def test_two_blocks_alarm_once_no_endless_loop() -> None:
    """(c) 두 길 막힘 → 우회 2회 뒤 알람·이력 1회, 한 주기 우회 2회 이하."""
    w = _world([A_BLOCK, B_BLOCK])
    _move(w)
    t0 = w.t
    _run(w, 600, lambda: bool(_logs(w, 'ALERT', 'PATH_BLOCKED')))
    alarm_at = w.t - t0
    assert _logs(w, 'ALERT', 'PATH_BLOCKED')
    assert len(_logs(w, 'ROUTE_RETRY', 'detour=')) == 2
    r = w.core.robots['pinky2']
    assert r.blk_alarm_since is not None
    assert r.task.state == 'IN_PROGRESS'
    print(f'alarm after {alarm_at:.1f}s')
    assert alarm_at < 180
    _run(w, 120)
    assert len(_logs(w, 'ALERT', 'PATH_BLOCKED')) == 1
    assert _logs(w, 'BLOCK_RETRY', 'auto')
    snap = w.core.snapshot()
    p2 = next(x for x in snap['robots'] if x['id'] == 'pinky2')
    assert p2['path_blocked'] is not None
    assert 'PATH_BLOCKED' in r.fault_since


def test_after_alarm_retry_arrives_when_cleared() -> None:
    """(d) 알람 뒤 20 s 재시도에서 트임 → 스스로 도착·알람 해제."""
    w = _world([A_BLOCK, B_BLOCK])
    _move(w)
    _run(w, 600, lambda: bool(_logs(w, 'ALERT', 'PATH_BLOCKED')))
    w.blocks.clear()
    _run(w, 300, lambda: _at(w, 'pinky2', 'H2'))
    assert _at(w, 'pinky2', 'H2')
    r = w.core.robots['pinky2']
    assert r.blk_alarm_since is None
    assert _logs(w, 'BLOCK_CLEAR', 'arrived')
    w.step()
    assert 'PATH_BLOCKED' not in r.fault_since


def test_detour_count_survives_nodes_and_resets_on_arrival() -> None:
    """(e) 우회 중 노드를 지나가도 횟수 유지, 도착 뒤 초기화."""
    w = _world([A_BLOCK])
    _move(w)
    r = w.core.robots['pinky2']
    _run(w, 300, lambda: r.blk_detours == 1)
    passed = []
    _run(w, 300, lambda: (passed.append(r.node), _at(w, 'pinky2', 'H2'))[1]
         or False)
    assert 'B3' in passed  # 우회로의 노드를 지나감
    assert _at(w, 'pinky2', 'H2')
    assert r.blk_detours == 0 and r.blk_key is None


def test_retry_task_retries_now() -> None:
    """(f) 알람 중 RETRY_TASK → 기다리지 않고 바로 다시 시도."""
    w = _world([A_BLOCK, B_BLOCK])
    tid = _move(w)
    _run(w, 600, lambda: bool(_logs(w, 'ALERT', 'PATH_BLOCKED')))
    n = len(w.sent)
    ok, msg = w.core.command('RETRY_TASK', tid)
    assert ok, msg
    assert _logs(w, 'BLOCK_RETRY', 'admin')
    _run(w, 0.5)
    assert len(w.sent) > n


def test_cancel_clears_and_reassign_unchanged() -> None:
    """(g) 알람 중 CANCEL_TASK·REASSIGN.

    CANCEL_TASK 는 상태를 지우고 더 움직이지 않음. REASSIGN 은 예전처럼
    보류 임무만 받으므로 거절.
    """
    w = _world([A_BLOCK, B_BLOCK])
    tid = _move(w)
    _run(w, 600, lambda: bool(_logs(w, 'ALERT', 'PATH_BLOCKED')))
    ok, _ = w.core.command('REASSIGN', tid)
    assert not ok  # 보류가 아니라 IN_PROGRESS
    ok, msg = w.core.command('CANCEL_TASK', tid)
    assert ok, msg
    r = w.core.robots['pinky2']
    assert r.blk_alarm_since is None and r.blk_key is None
    assert r.pending_goal is None
    n = len(w.sent)
    _run(w, 60)
    assert len(w.sent) == n


@pytest.mark.parametrize('ttype', ['GUIDE', 'SERVE'])
def test_guide_and_serve_same_flow(ttype: str) -> None:
    """(h) GUIDE·SERVE 도 같은 흐름(10 s 기다림 → 우회, 보류 없음)."""
    w = _world(robots=('pinky1',), start={'pinky1': 'H1'})
    tid = w.core.submit_task(ttype, visit_id=1, table_id=1, menu='FRIED_RICE')
    tid = getattr(tid, 'id', tid)
    r = w.core.robots['pinky1']
    _run(w, 30, lambda: bool(r.route))
    assert r.task is not None
    # 다음 구간을 막음
    nxt = r.route[min(r.idx + 1, len(r.route) - 1)].node
    w.blocks.add(frozenset({r.node, nxt}))
    _run(w, 120, lambda: len(w.hits) >= 2)
    assert _logs(w, 'BLOCK_WAIT')
    assert len(_logs(w, 'ROUTE_RETRY', 'detour=1/2')) == 1
    assert r.task.state == 'IN_PROGRESS'


def test_other_reasons_unchanged() -> None:
    """(i) REJECTED 는 예전처럼 fail_count(try=n/2) 뒤 보류."""
    w = _world()
    _move(w)
    r = w.core.robots['pinky2']
    _run(w, 30, lambda: bool(r.route))
    for _ in range(3):
        pv = r.plan_version
        w.bots['pinky2'].route = None
        w.core.on_route_result('pinky2', pv, False, 'REJECTED', 0)
        _run(w, 3, lambda: bool(r.route))
    assert len(_logs(w, 'ROUTE_RETRY', 'REJECTED try=')) == 2
    assert r.task.state == 'SUSPENDED'
    assert not _logs(w, 'BLOCK_WAIT')
