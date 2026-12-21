"""작업 지시 48 B(R05-07, T-112): 서빙 팔 정지 결과 대기 시험.

[수정 2026-12-11] 작업 지시 48 신규. 전체 정지(ESTOP ALL)로 취소한 서빙 팔
작업의 결과가 오기 전에는 RESUME ALL 이 그 임무를 재개하지 않고, 결과가
오면(또는 ARM_STOP_WAIT 뒤) 재개한다. 늦게 온 옛 취소 결과가 재개한 임무를
다시 보류하지 않는다.
"""
import os

import pytest

os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'

from frybot_control.fleet_core import ARM_STOP_WAIT  # noqa: E402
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


def _run_until(w: MockFleet, cond, limit: float = 200.0) -> None:
    """cond() 가 참이 될 때까지 모의 시각을 돌린다."""
    end = w.t + limit
    while not cond():
        assert w.t < end, 'timeout'
        w.step()


def _run(w: MockFleet, seconds: float) -> None:
    """모의 시각을 seconds 만큼 돌린다."""
    end = w.t + seconds
    while w.t < end:
        w.step()


def _stop_during_arm(w: MockFleet) -> tuple[str, str]:
    """SERVE 의 팔 작업 중 ESTOP ALL, 1초 뒤 RESUME ALL. (임무, 로봇)."""
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run_until(w, lambda: w.core.tasks[tid].robot_id
               and w.core.robots[w.core.tasks[tid].robot_id].arm_busy)
    rid = w.core.tasks[tid].robot_id
    ok, msg = w.core.command('ESTOP', 'ALL', 'test')
    assert ok, msg
    # 실물처럼 취소된 작업은 끝나지 않음(모의 팔의 성공 예약을 지움)
    w.arm = [a for a in w.arm if a[1] != rid]
    _run(w, 1.0)
    ok, msg = w.core.command('RESUME', 'ALL')
    assert ok, msg
    return tid, rid


def test_resume_all_waits_for_cancel_result_then_completes():
    """늦은 CANCELED 결과는 재개 신호로만 쓰이고 임무는 끝까지 감."""
    w = _world()
    tid, rid = _stop_during_arm(w)
    t = w.core.tasks[tid]
    r = w.core.robots[rid]
    assert t.state == 'SUSPENDED' and r.arm_resume == tid
    sent = len(w.arm)
    _run(w, 2.0)
    assert len(w.arm) == sent        # 결과 전에는 팔 작업을 다시 보내지 않음
    w.core.on_arm_result(rid, tid, False, 'CANCELED')
    assert t.state == 'IN_PROGRESS'
    assert any(a[1] == rid for a in w.arm)
    _run_until(w, lambda: t.state in ('DONE', 'SUSPENDED'))
    assert t.state == 'DONE', t.reason


def test_resume_all_without_result_resumes_after_wait():
    """결과가 오지 않으면 ARM_STOP_WAIT 뒤 재개해 끝까지 감."""
    w = _world()
    tid, rid = _stop_during_arm(w)
    t = w.core.tasks[tid]
    _run(w, ARM_STOP_WAIT - 2.0)
    assert t.state == 'SUSPENDED'
    _run(w, 3.0)
    assert t.state == 'IN_PROGRESS'
    assert [e for e in w.events if e['event'] == 'ARM_STOP_RESULT'
            and e['reason'] == 'timeout']
    _run_until(w, lambda: t.state in ('DONE', 'SUSPENDED'))
    assert t.state == 'DONE', t.reason


def test_cancel_result_while_still_stopped_keeps_hold():
    """정지 중 결과가 오면 팔만 놓고 보류 유지(재개는 RESUME ALL 뒤)."""
    w = _world()
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run_until(w, lambda: w.core.tasks[tid].robot_id
               and w.core.robots[w.core.tasks[tid].robot_id].arm_busy)
    rid = w.core.tasks[tid].robot_id
    assert w.core.command('ESTOP', 'ALL', 'test')[0]
    w.arm = [a for a in w.arm if a[1] != rid]
    w.core.on_arm_result(rid, tid, False, 'E_STOP')
    r = w.core.robots[rid]
    assert r.arm_stop_at < 0 and not r.arm_busy
    assert w.core.tasks[tid].state == 'SUSPENDED'
    assert w.core.command('RESUME', 'ALL')[0]
    t = w.core.tasks[tid]
    assert t.state == 'IN_PROGRESS'
    _run_until(w, lambda: t.state in ('DONE', 'SUSPENDED'))
    assert t.state == 'DONE', t.reason
