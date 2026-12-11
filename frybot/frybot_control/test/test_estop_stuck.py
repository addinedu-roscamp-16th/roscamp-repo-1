"""작업 지시 48 A(R05-08, T-111): E_STOP 결과 재계획 상한 시험.

[수정 2026-12-11] 작업 지시 48 신규.
"""
import os

import pytest

os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'

from frybot_control.fleet_core import ESTOP_STUCK_SEC  # noqa: E402
from frybot_control.mock_fleet import MockFleet  # noqa: E402
from frybot_control.mock_fleet import TimeModel  # noqa: E402

pytestmark = pytest.mark.usefixtures('v06b_map_env')


def _world() -> MockFleet:
    """pinky1~3 을 H1~H3 에 둔 모의 관제(test_map_v06b)."""
    w = MockFleet(['pinky1', 'pinky2', 'pinky3'], TimeModel('ideal', 0.08),
                  dt=0.1, pv_base=0, scheduler='min_cost_eta_rh',
                  planner='sipp')
    for rid, node in (('pinky1', 'H1'), ('pinky2', 'H2'), ('pinky3', 'H3')):
        w.place(rid, node)
    for _ in range(5):
        w.step()
    return w


def _run(w: MockFleet, seconds: float, stale: str = '') -> None:
    """모의 시각을 돌린다. stale 로봇의 새 경로는 바로 E_STOP 으로 끝냄."""
    end = w.t + seconds
    seen = None
    while w.t < end:
        w.step()
        r = w.core.robots.get(stale)
        if r and r.route and r.plan_version != seen:
            seen = r.plan_version
            w.core.on_route_result(stale, r.plan_version, False, 'E_STOP', 0)


def _released_serve(w: MockFleet) -> str:
    """pinky1 이 SERVE 를 맡은 뒤 PAUSE → RESUME 한 상태."""
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 8.0)
    assert w.core.tasks[tid].robot_id == 'pinky1'
    assert w.core.command('PAUSE', 'pinky1', 'test')[0]
    _run(w, 1.0)
    assert w.core.command('RESUME', 'pinky1')[0]
    return tid


def _alerts(w: MockFleet) -> list:
    """ESTOP_STUCK 관리자 알람 기록."""
    return [e for e in w.events if e.get('event') == 'ALERT'
            and str(e.get('reason', '')).startswith('ESTOP_STUCK')]


def test_estop_result_keeps_coming_suspends_after_limit():
    """정지가 풀린 뒤에도 E_STOP 결과만 이어짐: 20초 뒤 보류·알람 한 번."""
    w = _world()
    tid = _released_serve(w)
    r = w.core.robots['pinky1']
    _run(w, ESTOP_STUCK_SEC - 2.0, stale='pinky1')
    assert w.core.tasks[tid].state == 'IN_PROGRESS'
    assert not _alerts(w)
    _run(w, 4.0, stale='pinky1')
    assert w.core.tasks[tid].state == 'SUSPENDED'
    assert w.core.tasks[tid].reason == 'ESTOP_STUCK'
    assert r.pending_goal is None and r.route is None
    assert len(_alerts(w)) == 1
    w.core.tick(w.t)
    assert 'ESTOP_STUCK' in r.fault_since
    # 더 이상 다시 계획하지 않음(새 경로 없음)
    pv = r.plan_version
    _run(w, 5.0, stale='pinky1')
    assert r.plan_version == pv and len(_alerts(w)) == 1
    # 재시도하면 알람이 풀리고 완주
    ok, msg = w.core.command('RETRY_TASK', tid)
    assert ok, msg
    _run(w, 150.0)
    assert w.core.tasks[tid].state == 'DONE'
    assert 'ESTOP_STUCK' not in r.fault_since


def test_one_or_two_stale_results_then_drive_no_suspend():
    """해제 직후 E_STOP 결과가 두 번 온 뒤 출발: 보류·알람 없음."""
    w = _world()
    tid = _released_serve(w)
    r = w.core.robots['pinky1']
    for _ in range(2):
        w.core.on_route_result('pinky1', r.plan_version, False, 'E_STOP', 0)
        _run(w, 1.0)
    assert r.fail_count == 0
    _run(w, 150.0)
    assert w.core.tasks[tid].state == 'DONE'
    assert not _alerts(w)
    assert r.estop_stale is None


def test_stale_clock_restarts_after_progress():
    """한 구간이라도 나아가면 정지 결과 시간을 새로 셈."""
    w = _world()
    _released_serve(w)
    r = w.core.robots['pinky1']
    w.core.on_route_result('pinky1', r.plan_version, False, 'E_STOP', 0)
    assert r.estop_stale is not None
    _run(w, 2.0)
    w.core.on_route_progress('pinky1', r.plan_version, 1)
    assert r.estop_stale is None
