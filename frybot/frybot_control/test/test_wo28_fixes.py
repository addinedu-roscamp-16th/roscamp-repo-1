"""작업 지시 28 10.2 관제 쪽 결함 수정 시험.

[수정 2026-12-05] 작업 지시 28 신규. 1번(취소된 COOK 의 받는 곳 칸 반환),
6번(전체 비상 정지 ESTOP ALL·RESUME ALL), 7번(RESUME 직후 E_STOP 결과가
재시도 횟수를 쓰지 않음).
"""
import os

import pytest

os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'

from frybot_control.fleet_core import COOK_ARM_BASE_DEG
from frybot_control.fleet_core import FleetCore  # noqa: E402
from frybot_control.mock_fleet import MockFleet  # noqa: E402
from frybot_control.mock_fleet import TimeModel  # noqa: E402

pytestmark = pytest.mark.usefixtures('v06b_map_env')


class _IO:
    """팔 작업·취소·기록·임무 이벤트를 모으는 FleetIO 대역."""

    def __init__(self) -> None:
        self.jobs, self.cancels, self.logs, self.events = [], [], [], []

    def arm_job(self, arm_id, task_id, job, duration, params):
        """팔 작업 요청을 모은다."""
        self.jobs.append((arm_id, task_id, job))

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


def _core(slots: int = 1) -> tuple[FleetCore, _IO]:
    """실측 지도, COOK·셀 공정, 받는 곳 칸 slots 개."""
    io = _IO()
    # [수정 2026-12-11] 작업 지시 47 C-10(T-109): cook_cell 인자 삭제
    core = FleetCore(io, robot_ids=['pinky1'], pv_base=0, cooking=True,
                     handoff_slots=slots)
    return core, io


# [수정 2026-12-11] 작업 지시 48 E(T-115): 튀김(타이머 공정 포함)으로도 쓰게
# 새 팔 작업이 나왔을 때만 결과를 주고, 끝없이 돌지 않게 상한을 둠
def _finish(core: FleetCore, io: _IO, tid: str, job: str, now: float):
    """tid 의 팔 작업을 job 까지 성공으로 돌린다(job 은 보내기만)."""
    seen = len(io.jobs)
    for _ in range(3000):
        core.tick(now)
        now += 0.1
        if len(io.jobs) == seen:
            continue
        seen = len(io.jobs)
        arm, task, sent = io.jobs[-1]
        assert task == tid, io.jobs
        if sent == job:
            return now
        core.on_arm_result(arm, tid, True)
    raise AssertionError(f'{job} not sent: {io.jobs}')


# 1번(R16-05)
def test_canceled_cook_returns_its_handoff_slot():
    """받는 곳 칸을 잡은 뒤 취소된 COOK: 칸을 돌려줘 다음 COOK 이 바로 받음."""
    core, io = _core(slots=1)
    t1 = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    core.tick(1.0)
    assert core.slots['WOK_PICKUP'] == 1
    ok, msg = core.command('CANCEL_TASK', t1)
    assert ok, msg
    core.tick(1.1)
    # [수정 2026-12-11] 작업 지시 48 E(T-115): 볶음밥은 셀 작업 하나
    core.on_arm_result('cook_cell', t1, False, 'CANCELED')
    core.tick(1.2)
    assert core.slots['WOK_PICKUP'] == 0
    t2 = core.submit_task('COOK', menu='FRIED_RICE', table_id=2)
    core.tick(1.3)
    assert io.jobs[-1] == ('cook_cell', t2, 'COOK_FRIED_RICE')
    assert core.slots['WOK_PICKUP'] == 1


# [수정 2026-12-11] 작업 지시 48 E(T-115): 볶음밥에 PLACE_HANDOFF 공정이
# 없어져 튀김(오른팔 PLACE_HANDOFF)으로 봄
def test_canceled_cook_after_place_handoff_keeps_slot():
    """내놓기를 보낸 뒤 취소: 접시가 놓였을 수 있어 칸 유지.

    [수정 2026-12-21] 튀김은 셀 작업 COOK_FRIED_CHICKEN 안에서 접시를 놓음(보낸 뒤 취소 = 칸 유지).
    """
    io = _IO()
    core = FleetCore(io, robot_ids=['pinky1'], pv_base=0, cooking=True,
                     handoff_slots=2, use_doneness=False)
    t1 = core.submit_task('COOK', menu='FRIED', table_id=1)
    now = _finish(core, io, t1, 'COOK_FRIED_CHICKEN', 1.0)
    ok, msg = core.command('CANCEL_TASK', t1)
    assert ok, msg
    core.tick(now)
    core.on_arm_result('cook_cell', t1, False, 'CANCELED')
    core.tick(now + 0.1)
    assert core.slots['FRY_PICKUP'] == 1
    assert [e for e in io.logs if e['event'] == 'COOK_SLOT_KEPT']


def _world() -> MockFleet:
    """pinky1~3 을 H1~H3 에 둔 모의 관제(test_map_v06b, 세 대 기준)."""
    w = MockFleet(['pinky1', 'pinky2', 'pinky3'], TimeModel('ideal', 0.08),
                  dt=0.1, pv_base=0, scheduler='min_cost_eta_rh',
                  planner='sipp')
    w.place('pinky1', 'H1')
    w.place('pinky2', 'H2')
    w.place('pinky3', 'H3')
    for _ in range(5):
        w.step()
    return w


def _run(w: MockFleet, seconds: float) -> None:
    """모의 시각을 seconds 만큼 돌린다."""
    end = w.t + seconds
    while w.t < end:
        w.step()


# 7번(A-12)
def test_stale_estop_result_after_resume_does_not_use_a_retry():
    """RESUME 직후 옛 정지 목록으로 끝난 E_STOP 결과: fail_count 0, 재계획."""
    w = _world()
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 8.0)
    r = w.core.robots['pinky1']
    ok, msg = w.core.command('PAUSE', 'pinky1', 'test')
    assert ok, msg
    _run(w, 1.0)
    ok, msg = w.core.command('RESUME', 'pinky1')
    assert ok, msg
    assert r.route and not r.estop
    # 로봇이 정지 목록이 갱신되기 전의 생존 신호로 새 경로를 E_STOP 으로 끝냄
    w.core.on_route_result('pinky1', r.plan_version, False, 'E_STOP', 0)
    assert r.fail_count == 0
    assert r.pending_goal is not None
    _run(w, 120.0)
    assert w.core.tasks[tid].state == 'DONE'


def test_estop_result_while_stopped_is_still_ignored():
    """정지 중인 로봇의 E_STOP 결과는 예전처럼 무시(임무는 이미 보류)."""
    w = _world()
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 8.0)
    r = w.core.robots['pinky1']
    pv = r.plan_version
    ok, msg = w.core.command('ESTOP', 'pinky1', 'test')
    assert ok, msg
    w.core.on_route_result('pinky1', pv, False, 'E_STOP', 0)
    assert r.fail_count == 0 and w.core.tasks[tid].state == 'SUSPENDED'


# 6번(A-4)
def test_estop_all_stops_robots_and_cancels_cook_arm():
    """ESTOP ALL: 모든 로봇 정지 목록, 조리 팔 작업 취소·보류, 새 공정 없음."""
    io = _IO()
    core = FleetCore(io, robot_ids=['pinky1', 'pinky2', 'pinky3'],
                     pv_base=0, cooking=True)  # 작업 지시 47 C-10
    tid = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    core.tick(1.0)
    # [수정 2026-12-11] 작업 지시 48 E(T-115): 볶음밥은 셀 작업 하나
    assert io.jobs == [('cook_cell', tid, 'COOK_FRIED_RICE')]
    ok, msg = core.command('ESTOP', 'ALL', 'test')
    assert ok, msg
    assert set(core.estopped()) == {'pinky1', 'pinky2', 'pinky3',
                                    'cook_arm_a', 'cook_arm_b', 'cook_cell'}
    assert io.cancels == ['cook_cell']
    assert core.tasks[tid].state == 'SUSPENDED'
    assert core.snapshot()['all_stopped'] is True
    core.on_arm_result('cook_cell', tid, False, 'CANCELED')
    t2 = core.submit_task('COOK', menu='FRIED', table_id=2)
    for k in range(20):
        core.tick(1.1 + k * 0.1)
    assert len(io.jobs) == 1                   # 해제 전에는 새 팔 작업 없음
    assert core.tasks[tid].reason == 'E_STOP'
    ok, msg = core.command('RESUME', 'ALL')
    assert ok, msg
    # [수정 2026-12-05] 작업 지시 32 R05-05: RESUME ALL 은 조리를 자동으로
    # 재개하지 않음(보류 유지). 사람이 확인한 뒤 RETRY_TASK
    assert not core.estopped() and core.tasks[tid].state == 'SUSPENDED'
    # [수정 2026-12-11] 작업 지시 48 E(T-115): 도구 동작 재시도는 두 팔이
    # 대기 자세일 때만(T-109). 볶음밥이 두 팔을 다 잡아 튀김은 그 뒤
    for arm, base in COOK_ARM_BASE_DEG.items():
        core.on_arm_joints(arm, list(base))
    core.tick(4.0)
    assert len(io.jobs) == 1      # 멈춘 볶음밥을 정리하기 전에는 튀김도 보내지 않음
    ok, msg = core.command('RETRY_TASK', tid)
    assert ok, msg
    core.tick(5.0)
    # [수정 2026-12-23] 볶음밥을 처음부터 다시 보내고, 튀김도 한 번 보냄(순서는 마스터 큐)
    assert io.jobs[1:] == [('cook_cell', tid, 'COOK_FRIED_RICE'),
                           ('cook_cell', t2, 'COOK_FRIED_CHICKEN')]
    core.on_arm_result('cook_cell', tid, True)
    core.tick(5.1)
    core.tick(5.2)
    assert len(io.jobs) == 3


def test_estop_all_and_resume_all_with_driving_robots():
    """주행 중 ESTOP ALL → 전원 정지·임무 보류, RESUME ALL → 임무 끝까지."""
    w = _world()
    t1 = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 6.0)
    ok, msg = w.core.command('ESTOP', 'ALL', 'test')
    assert ok, msg
    assert all(r.estop and not r.route for r in w.core.robots.values())
    assert w.core.tasks[t1].state == 'SUSPENDED'
    _run(w, 5.0)
    ok, msg = w.core.command('RESUME', 'ALL')
    assert ok, msg
    _run(w, 150.0)
    assert w.core.tasks[t1].state == 'DONE'


def test_single_robot_estop_unchanged():
    """한 대 ESTOP 은 예전처럼 그 로봇만."""
    w = _world()
    ok, msg = w.core.command('ESTOP', 'pinky1', 'x')
    assert ok, msg
    assert w.core.estopped() == ['pinky1'] or \
        set(w.core.estopped()) == {'pinky1'}
    assert w.core.all_stopped is False


# 5번(B-2): 관제 쪽 처리
def test_dock_blocked_is_retried_then_suspended():
    """DOCK_BLOCKED 는 NAV2_FAILED 처럼 재시도(횟수 사용) 뒤 보류."""
    w = _world()
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 8.0)
    r = w.core.robots['pinky1']
    w.core.on_route_result('pinky1', r.plan_version, False, 'DOCK_BLOCKED', 0)
    assert r.fail_count == 1 and r.pending_goal is not None
    assert w.core.tasks[tid].state == 'IN_PROGRESS'
    r.fail_count = w.core.route_retries
    _run(w, 3.0)
    w.core.on_route_result('pinky1', r.plan_version, False, 'DOCK_BLOCKED', 0)
    assert w.core.tasks[tid].state == 'SUSPENDED'
