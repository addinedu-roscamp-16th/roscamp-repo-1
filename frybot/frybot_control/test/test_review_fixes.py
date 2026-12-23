"""코드 리뷰 결함 수정(작업 지시 24): 조리 취소·시간 제한, MOVE 취소.

[수정 2026-12-01] 작업 지시 24 신규. F1(COOK 취소 때 조리 팔 작업 취소),
F7(조리 팔 작업 시간 제한), F3(실측 지도 MOVE 취소 뒤 재출발).
"""
import os

import pytest

os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'

from frybot_control.fleet_core import FleetCore  # noqa: E402
from frybot_control.mock_fleet import MockFleet  # noqa: E402
from frybot_control.mock_fleet import TimeModel  # noqa: E402

MAP = 'test_map_v06b'


class _IO:
    """팔 작업·취소·기록·임무 이벤트를 모으는 FleetIO 대역."""

    def __init__(self) -> None:
        self.jobs, self.cancels, self.logs, self.events = [], [], [], []

    def arm_job(self, arm_id, task_id, job, duration, params):
        """팔 작업 요청을 모은다."""
        self.jobs.append((arm_id, job))

    def cancel_arm(self, arm_id, task_id=""):
        """팔 작업 취소를 모은다."""
        self.cancels.append(arm_id)

    def log(self, event, **f):
        """관제 기록을 모은다."""
        self.logs.append(dict(f, event=event))

    def task_event(self, ev):
        """임무 이벤트를 모은다."""
        self.events.append(ev)

    def __getattr__(self, name):
        return lambda *a, **k: None


# [수정 2026-12-01] 작업 지시 24 control B-08: 지도 환경 fixture 는
# conftest.v06b_map_env(시험 뒤 원래 값으로 되돌림)
pytestmark = pytest.mark.usefixtures('v06b_map_env')


def _core() -> tuple[FleetCore, _IO]:
    """실측 지도, COOK·셀 공정을 켠 관제."""
    io = _IO()
    # [수정 2026-12-11] 작업 지시 47 C-10(T-109): cook_cell 인자 삭제
    core = FleetCore(io, robot_ids=['pinky1'], pv_base=0, cooking=True)
    return core, io


def test_cancel_cook_cancels_running_arm_job_and_keeps_arms():
    """F1: 조리 중 COOK 취소 → 팔 작업 취소, 결과가 올 때까지 팔을 잡고 있음."""
    core, io = _core()
    tid = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    core.tick(1.0)
    # [수정 2026-12-11] 작업 지시 48 E(T-115): 볶음밥 팔 공정은 셀 작업
    # COOK_FRIED_RICE 하나(예전 5단계의 첫 작업 웍질 STIR_FRY 삭제)
    assert io.jobs == [('cook_cell', 'COOK_FRIED_RICE')]
    ok, msg = core.command('CANCEL_TASK', tid)
    assert ok, msg
    core.tick(1.1)
    assert io.cancels == ['cook_cell']
    # 취소 결과가 오기 전에는 두 팔을 놓지 않아 다음 COOK 이 못 씀
    assert core.res_owner['ARM_A'] == core.res_owner['ARM_B'] == tid
    t2 = core.submit_task('COOK', menu='FRIED_RICE', table_id=2)
    core.tick(1.2)
    assert len(io.jobs) == 1
    core.on_arm_result('cook_cell', tid, False, 'CANCELED')
    core.tick(1.3)
    assert core.tasks[tid].state == 'CANCELED'        # SUSPENDED 로 덮지 않음
    assert io.jobs[-1] == ('cook_cell', 'COOK_FRIED_RICE')
    assert core.res_owner['ARM_B'] == t2


def test_cancel_cook_without_result_frees_arms_after_wait():
    """F1: 취소 결과가 오지 않아도 기다린 뒤 팔을 놓음(끝없이 잡지 않음)."""
    core, io = _core()
    tid = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    core.tick(1.0)
    core.command('CANCEL_TASK', tid)
    core.tick(1.1)
    core.tick(60.0)
    assert core.res_owner['ARM_B'] is None


def test_cook_arm_job_times_out_to_suspended():
    """F7: 조리 팔 작업 결과가 오지 않으면 제한 시간 뒤 보류·취소."""
    core, io = _core()
    tid = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    core.tick(1.1)
    # [수정 2026-12-11] 작업 지시 48 E(T-115): 셀 작업 COOK_FRIED_RICE(계획
    # cell_cook_sec 100 s)가 max(120, 3 × 100) = 300 s 안에 끝나지 않으면
    # 보류(예전: 웍질 1 뒤 젓기 STIR_ASSIST, 120 s)
    assert io.jobs[-1] == ('cook_cell', 'COOK_FRIED_RICE')
    core.tick(30.0)
    assert core.tasks[tid].state == 'IN_PROGRESS'
    core.tick(400.0)
    assert core.tasks[tid].state == 'SUSPENDED'
    assert core.tasks[tid].reason == 'ARM_TIMEOUT'
    assert io.cancels == ['cook_cell']
    assert [e for e in io.events if e['state'] == 'SUSPENDED']


def test_move_cancel_does_not_restart_toward_canceled_goal():
    """F3: 실측 지도 MOVE 취소 뒤 대기 목적지로 다시 출발하지 않음."""
    os.environ['FRYBOT_MAP_ID'] = MAP
    w = MockFleet(['pinky1', 'pinky2'], TimeModel('ideal', 0.08), dt=0.1,
                  pv_base=0, scheduler='min_cost_eta_rh', planner='sipp')
    w.place('pinky1', 'H1')
    w.place('pinky2', 'B5')
    for _ in range(5):
        w.step()
    ok, msg = w.core.command('ESTOP', 'pinky2', 'block the exit')
    assert ok, msg
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky1', 'B1')
    assert ok, msg
    end = w.t + 10.0
    while w.t < end:
        w.step()
    r = w.core.robots['pinky1']
    assert r.pending_goal, 'the move should be waiting for the exit'
    mid = r.task.id
    ok, msg = w.core.command('CANCEL_TASK', mid)
    assert ok, msg
    w.core.command('RESUME', 'pinky2')
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky2', 'A3')
    assert ok, msg
    end = w.t + 60.0
    while w.t < end:
        w.step()
    assert r.node == 'H1' and not r.route and not r.pending_goal
