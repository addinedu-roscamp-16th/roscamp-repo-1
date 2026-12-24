"""볶음밥 양팔 조리 셀 공정(cook_cell)과 조리 팔 보고(작업 지시 20).

[수정 2026-12-01] 신규. ROS 없이 FleetCore 만 쓴다. 팔 작업은 기록 IO 가
모으고, 시험이 on_arm_result 로 결과를 돌려준다.
"""
import os

import pytest

os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'

from frybot_control.fleet_core import FleetCore  # noqa: E402

MAP = 'test_map_v06b'


class _IO:
    """팔 작업·기록·임무 이벤트를 모으는 FleetIO 대역."""

    def __init__(self) -> None:
        self.jobs, self.logs, self.events = [], [], []

    def arm_job(self, arm_id, task_id, job, duration, params):
        """팔 작업 요청을 모은다."""
        self.last_params = params
        self.jobs.append((arm_id, job))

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


# [수정 2026-12-11] 작업 지시 47 C-10(T-109): cook_cell 인자 삭제(늘 셀 공정)
def _core() -> tuple[FleetCore, _IO]:
    """실측 지도, COOK 접수를 켠 관제(볶음밥은 늘 셀 공정)."""
    io = _IO()
    core = FleetCore(io, robot_ids=['pinky1'], pv_base=0, cooking=True)
    return core, io


def _step(core: FleetCore, t: float) -> None:
    """관제 한 주기."""
    core.tick(t)


def _finish_last(core: FleetCore, io: _IO, tid: str, ok=True,
                 reason='OK') -> None:
    """마지막으로 보낸 팔 작업의 결과를 돌려준다."""
    arm_id, _job = io.jobs[-1]
    core.on_arm_result(arm_id, tid, ok, reason if not ok else 'OK')


# [수정 2026-12-11] 작업 지시 47 C-10(T-109): test_default_recipe_unchanged
# 삭제(cook_cell 을 끈 경우의 예전 한 팔 공정만 보던 시험, 공정을 지움)


# [수정 2026-12-11] 작업 지시 48 E(T-115): 예전 5단계(웍질1 → 젓기 → 웍질2
# → 담기 → 내놓기) 순서 시험을 도구 동작 COOK_FRIED_RICE 하나로 바꿈
def test_cell_recipe_order_and_ready():
    """셀 공정: COOK_FRIED_RICE(셀) 하나, 두 팔을 끝까지 잡고 완료."""
    core, io = _core()
    ops = core._recipe('FRIED_RICE')
    assert [(o[1], o[2]) for o in ops if o[0] == 'arm'] == [
        ('CELL', 'COOK_FRIED_RICE')]
    tid = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    _step(core, 1.0)
    assert io.jobs == [('cook_cell', 'COOK_FRIED_RICE')]
    assert core.res_owner['ARM_A'] == core.res_owner['ARM_B'] == tid
    _finish_last(core, io, tid)
    _step(core, 1.1)
    assert core.tasks[tid].state == 'DONE'
    assert [lg for lg in io.logs if lg['event'] == 'COOK_READY']
    steps = [lg['robot_id'] for lg in io.logs if lg['event'] == 'COOK_STEP']
    assert steps == ['cook_cell']
    assert all(v is None for v in core.res_owner.values())


def test_cell_job_offline_suspends_cook():
    """셀 작업이 ARM_OFFLINE 이면 COOK 보류, 완료(READY)로 넘어가지 않음."""
    core, io = _core()
    tid = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    _step(core, 1.0)
    # [수정 2026-12-11] 작업 지시 48 E(T-115): 첫(유일한) 팔 작업이 셀 작업
    assert io.jobs[-1] == ('cook_cell', 'COOK_FRIED_RICE')
    _finish_last(core, io, tid, ok=False, reason='ARM_OFFLINE')
    for k in range(10):
        _step(core, 1.2 + k * 0.1)
    assert core.tasks[tid].state == 'SUSPENDED'
    assert core.tasks[tid].reason == 'ARM_OFFLINE'
    assert len(io.jobs) == 1
    assert not [lg for lg in io.logs if lg['event'] == 'COOK_READY']
    assert [e for e in io.events if e['state'] == 'SUSPENDED']


def test_cook_arm_error_does_not_block_amr():
    """조리 팔의 오류 보고는 AMR 배정 가능 여부·오류 판단에 들어가지 않음."""
    core, _ = _core()
    core.on_robot_status('pinky1', 1.681, -0.036, 3.14, 90.0, False, 'IDLE')
    core.on_arm_status('cook_arm_a', 'ERROR', error='ARM_OFFLINE')
    core.on_arm_status('cook_arm_b', 'ERROR', error='ARM_OFFLINE')
    _step(core, 1.0)
    r = core.robots['pinky1']
    assert core._fault(r) == ''
    assert core._available(r)


# [수정 2026-12-23] 사용자: 순서와 튀김 끼우기는 마스터의 주문 큐가 정함. 관제는 들어온 대로 한 번씩만 보냄
# (순서 자체의 시험은 test_cook_line.py)
def test_orders_are_sent_once_each():
    """볶음밥이 도는 동안 온 튀김도 바로 한 번 보내고, 결과가 올 때까지 다시 보내지 않음."""
    core, io = _core()
    core.cook_scale = 20.0
    t1 = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    _step(core, 1.0)
    assert core.cook_jobs[0].deadline == 0.0   # [수정 2026-12-24] 셀 조리는 관제 시간 제한 없음(전: 300초)
    t2 = core.submit_task('COOK', menu='FRIED', table_id=2)
    for k in range(60):
        _step(core, 1.1 + k)
    want = [('cook_cell', 'COOK_FRIED_RICE'), ('cook_cell', 'COOK_FRIED_CHICKEN')]
    assert io.jobs == want and io.last_params['fry_time'] == 30.0
    core.on_arm_result('cook_cell', t2, True, 'OK')
    core.on_arm_result('cook_cell', t1, True, 'OK')
    _step(core, 62.0)
    assert io.jobs == want
    assert {t.state for t in core.tasks.values()} == {'DONE'}


def test_not_started_order_returns_its_slot():
    """마스터 큐에서 기다리다 끝난 튀김: 취소면 받는 곳 칸을 돌려주고, 앞 조리가 멈춘 것이면 보류."""
    core, io = _core()
    core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    f1, f2 = (core.submit_task('COOK', menu='FRIED', table_id=2) for _ in range(2))
    core.slot_cap = 3
    _step(core, 1.0)
    assert core.slots['FRY_PICKUP'] == 2
    core.command('CANCEL_TASK', f1)
    core.on_arm_result('cook_cell', f1, False, 'NOT_STARTED')
    core.on_arm_result('cook_cell', f2, False, 'PREV_FAILED')
    _step(core, 1.1)
    assert core.slots['FRY_PICKUP'] == 1
    assert (core.tasks[f2].state, core.tasks[f2].reason) == ('SUSPENDED', 'PREV_FAILED')
    core.command('CANCEL_TASK', f2)
    _step(core, 1.2)
    assert core.slots['FRY_PICKUP'] == 0


@pytest.mark.parametrize('scale, wait', [(1.0, 600.0), (20.0, 30.0)])
def test_chicken_wait_without_time_limit(scale, wait):
    core, io = _core()
    core.cook_scale = scale
    core.submit_task('COOK', menu='FRIED', table_id=1)
    _step(core, 1.0)
    assert io.last_params['fry_time'] == wait
    assert core.cook_jobs[0].deadline == 0.0   # [수정 2026-12-24] 전: 420초 + 튀김 대기
