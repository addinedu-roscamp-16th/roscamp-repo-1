"""[수정 2026-12-10] 볶음밥 셀 공정 = 젯코봇 도구 동작 COOK_FRIED_RICE 하나.

cook_cell 을 켠 관제가 볶음밥(FRIED_RICE) 주문을 받으면 셀 작업
COOK_FRIED_RICE 하나를 Master(arm_id cook_cell)에 보내고, 두 팔·웍을
처음부터 끝까지 잡았다가 끝나면 놓고 WOK_PICKUP 에 준비됨을 남긴다.
"""
import pytest

from frybot_control import fleet_core
from frybot_control.fleet_core import FleetCore

pytestmark = pytest.mark.usefixtures('v06b_map_env')


class _IO:
    """FleetIO 대역: 팔 작업·로그만 모음."""

    def __init__(self):
        self.jobs, self.logs = [], []

    def arm_job(self, arm_id, task_id, job, duration, params):
        self.jobs.append((arm_id, task_id, job, duration))

    def log(self, event, **fields):
        self.logs.append(dict(event=event, **fields))

    def __getattr__(self, name):
        return lambda *a, **k: None


# [수정 2026-12-11] 작업 지시 48 E(T-115): 5단계 스위치를 끄던 fixture 삭제
# (스위치와 conftest 의 5단계 fixture 를 지움)


def _core():
    io = _IO()
    # [수정 2026-12-11] 작업 지시 47 C-10(T-109): cook_cell 인자 삭제
    core = FleetCore(io, robot_ids=['pinky1'], pv_base=0, cooking=True)
    return core, io


# [수정 2026-12-11] 작업 지시 48 E(T-115): 소스 문자열로 스위치 값을 보던
# 시험을 스위치가 없어졌는지로 바꿈
def test_default_is_tool_motion():
    """5단계로 되돌리는 스위치가 없음(볶음밥은 늘 도구 동작)."""
    assert not hasattr(fleet_core, 'COOK_FRIED_RICE_STEPS')


def test_recipe_is_one_cell_job():
    """볶음밥 셀 공정의 팔 작업은 COOK_FRIED_RICE 하나."""
    core, _ = _core()
    ops = core._recipe('FRIED_RICE')
    assert [(o[1], o[2]) for o in ops if o[0] == 'arm'] == [
        ('CELL', 'COOK_FRIED_RICE')]


def test_order_runs_tool_motion_and_ready():
    """주문 → COOK_FRIED_RICE(cook_cell) → 결과 성공 → 완료·자원 반납."""
    core, io = _core()
    tid = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    core.tick(1.0)
    assert [(a, j) for a, t, j, _ in io.jobs if t == tid] == [
        ('cook_cell', 'COOK_FRIED_RICE')]
    assert core.res_owner.get('ARM_A') == tid
    assert core.res_owner.get('ARM_B') == tid
    assert core.res_owner.get('WOK') == tid
    core.on_arm_result('cook_cell', tid, True, 'OK')
    core.tick(1.1)
    assert core.tasks[tid].state == 'DONE'
    assert [lg for lg in io.logs if lg['event'] == 'COOK_READY']
    for r in ('ARM_A', 'ARM_B', 'WOK'):
        assert core.res_owner.get(r) != tid


def test_fried_chicken_unchanged():
    """[수정 2026-12-21] 치킨(FRIED)은 셀 작업 하나(COOK_FRIED_CHICKEN), 볶음밥 작업은 아님."""
    core, _ = _core()
    arm_ops = [o for o in core._recipe('FRIED') if o[0] == 'arm']
    assert [(o[1], o[2]) for o in arm_ops] == [('CELL', 'COOK_FRIED_CHICKEN')]
    assert 'LOAD_BASKET' not in [o[2] for o in arm_ops]
