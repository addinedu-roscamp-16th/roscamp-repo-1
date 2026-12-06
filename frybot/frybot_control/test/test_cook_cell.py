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


def _core(cook_cell: bool) -> tuple[FleetCore, _IO]:
    """실측 지도, COOK 접수를 켠 관제."""
    io = _IO()
    core = FleetCore(io, robot_ids=['pinky1'], pv_base=0, cooking=True,
                     cook_cell=cook_cell)
    return core, io


def _step(core: FleetCore, t: float) -> None:
    """관제 한 주기."""
    core.tick(t)


def _finish_last(core: FleetCore, io: _IO, tid: str, ok=True,
                 reason='OK') -> None:
    """마지막으로 보낸 팔 작업의 결과를 돌려준다."""
    arm_id, _job = io.jobs[-1]
    core.on_arm_result(arm_id, tid, ok, reason if not ok else 'OK')


def test_default_recipe_unchanged():
    """cook_cell 을 켜지 않으면 볶음밥 공정은 예전 그대로."""
    core, _ = _core(False)
    ops = core._recipe('FRIED_RICE')
    assert ('arm', 'A', 'ADD_INGREDIENTS', 3.0) in ops
    assert not [o for o in ops if o[0] == 'arm' and o[1] == 'CELL']


# [수정 2026-12-04] 정정 3: 5단계, A 는 젓기·담기·내놓기 때만
def test_cell_recipe_order_and_ready():
    """셀 공정: 웍질1(B) -> 젓기(셀) -> 웍질2(B) -> 담기 -> 내놓기 -> 완료."""
    core, io = _core(True)
    ops = core._recipe('FRIED_RICE')
    assert [(o[1], o[2]) for o in ops if o[0] == 'arm'] == [
        ('B', 'STIR_FRY'), ('CELL', 'STIR_ASSIST'), ('B', 'STIR_FRY'),
        ('CELL', 'PLATE'), ('CELL', 'PLACE_HANDOFF')]
    tid = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    t = 1.0
    seen_a = []
    for _ in range(5):
        _step(core, t)
        t += 0.1
        assert io.jobs, 'no arm job sent'
        seen_a.append(core.res_owner['ARM_A'])
        _finish_last(core, io, tid)
        _step(core, t)
        t += 0.1
    assert io.jobs == [('cook_arm_b', 'STIR_FRY'), ('cook_cell', 'STIR_ASSIST'),
                       ('cook_arm_b', 'STIR_FRY'), ('cook_cell', 'PLATE'),
                       ('cook_cell', 'PLACE_HANDOFF')]
    # 오른팔 A 는 웍질 1·2 동안 비고, 젓기·담기·내놓기 때만 잡힘
    assert seen_a == [None, tid, None, tid, tid]
    assert core.tasks[tid].state == 'DONE'
    assert [lg for lg in io.logs if lg['event'] == 'COOK_READY']
    steps = [lg['robot_id'] for lg in io.logs if lg['event'] == 'COOK_STEP']
    assert steps.count('cook_cell') == 3
    assert steps.count('cook_arm_b') == 2
    assert all(v is None for v in core.res_owner.values())


def test_cell_job_offline_suspends_cook():
    """셀 작업이 ARM_OFFLINE 이면 COOK 보류, 완료(READY)로 넘어가지 않음."""
    core, io = _core(True)
    tid = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    _step(core, 1.0)
    # [수정 2026-12-04] 정정 3: 웍질 1 뒤 셀 STIR_ASSIST(젓기)
    assert io.jobs[-1] == ('cook_arm_b', 'STIR_FRY')
    _finish_last(core, io, tid)
    _step(core, 1.1)
    assert io.jobs[-1] == ('cook_cell', 'STIR_ASSIST')
    _finish_last(core, io, tid, ok=False, reason='ARM_OFFLINE')
    for k in range(10):
        _step(core, 1.2 + k * 0.1)
    assert core.tasks[tid].state == 'SUSPENDED'
    assert core.tasks[tid].reason == 'ARM_OFFLINE'
    assert len(io.jobs) == 2
    assert not [lg for lg in io.logs if lg['event'] == 'COOK_READY']
    assert [e for e in io.events if e['state'] == 'SUSPENDED']


def test_cook_arm_error_does_not_block_amr():
    """조리 팔의 오류 보고는 AMR 배정 가능 여부·오류 판단에 들어가지 않음."""
    core, _ = _core(True)
    core.on_robot_status('pinky1', 1.681, -0.036, 3.14, 90.0, False, 'IDLE')
    core.on_arm_status('cook_arm_a', 'ERROR', error='ARM_OFFLINE')
    core.on_arm_status('cook_arm_b', 'ERROR', error='ARM_OFFLINE')
    _step(core, 1.0)
    r = core.robots['pinky1']
    assert core._fault(r) == ''
    assert core._available(r)


# [수정 2026-12-04] 정정 3: 웍질 동안 오른팔 A 가 비어 튀김이 씀
def test_wok_toss_frees_arm_a_for_fried():
    """볶음밥 웍질 1 동안 튀김 COOK 이 오른팔 A 를 잡아 작업을 보냄."""
    core, io = _core(True)
    t1 = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    _step(core, 1.0)
    assert io.jobs == [('cook_arm_b', 'STIR_FRY')]
    assert core.res_owner['ARM_A'] is None
    t2 = core.submit_task('COOK', menu='FRIED', table_id=2)
    _step(core, 1.1)
    assert core.res_owner['ARM_A'] == t2
    assert ('cook_arm_a', 'LOAD_BASKET') in io.jobs
    assert core.res_owner['ARM_B'] == t1
