"""작업 지시 47 C(T-109): 조리 팔 재시도·복귀·순서.

C-1 도구 동작 셀 작업(COOK_FRIED_RICE) 재시도는 두 팔이 대기 자세(base)일
때만, C-6 다른 팔이 작업 중이면 ARM_RECOVER 거절, C-9 오른팔만 잡는
공정(튀김)을 두 팔 공정(볶음밥)보다 먼저(두 팔 공정이 120초 넘게
기다리면 두 팔 공정 먼저).
"""
import pytest

from frybot_control import fleet_core
from frybot_control.fleet_core import COOK_ARM_BASE_DEG
from frybot_control.fleet_core import FleetCore

pytestmark = pytest.mark.usefixtures('v06b_map_env')


class _IO:
    """FleetIO 대역: 팔 작업·취소·로그만 모음."""

    def __init__(self) -> None:
        self.jobs, self.logs, self.cancels = [], [], []

    def arm_job(self, arm_id, task_id, job, duration, params):
        self.jobs.append((arm_id, job))

    def cancel_arm(self, arm_id, task_id=""):
        self.cancels.append(arm_id)

    def log(self, event, **fields):
        self.logs.append(dict(event=event, **fields))

    def __getattr__(self, name):
        return lambda *a, **k: None


# [수정 2026-12-11] 작업 지시 48 E(T-115): 5단계 스위치를 끄던 fixture 삭제


def _core() -> tuple[FleetCore, _IO]:
    io = _IO()
    core = FleetCore(io, robot_ids=['pinky1'], pv_base=0, cooking=True)
    return core, io


def _joints(core: FleetCore, off: float = 0.0) -> None:
    """두 팔 관절값을 대기 자세(+off 도)로 보고."""
    for arm, base in COOK_ARM_BASE_DEG.items():
        core.on_arm_joints(arm, [v + off for v in base])


def _stopped_rice(core: FleetCore, io: _IO) -> str:
    """볶음밥 도구 동작 중 ESTOP ALL → 정지 결과 → RESUME ALL 까지."""
    tid = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    core.tick(1.0)
    assert io.jobs[-1] == ('cook_cell', 'COOK_FRIED_RICE')
    assert core.command('ESTOP', 'ALL')[0]
    core.on_arm_result('cook_cell', tid, False, 'E_STOP')
    core.tick(1.1)
    assert core.command('RESUME', 'ALL')[0]
    core.tick(1.2)
    assert core.tasks[tid].state == 'SUSPENDED'
    return tid


def test_retry_refused_until_both_arms_at_base():
    """관절값이 없거나 대기 자세에서 벗어나면 거절, 닿으면 처음부터 다시."""
    core, io = _core()
    tid = _stopped_rice(core, io)
    ok, msg = core.command('RETRY_TASK', tid)
    assert not ok and "'대기 자세로'(ARM_RECOVER)" in msg
    assert '관절값 보고 없음' in msg
    _joints(core, off=5.0)
    ok, msg = core.command('RETRY_TASK', tid)
    assert not ok and '벗어남' in msg
    assert [lg for lg in io.logs if lg['event'] == 'CMD_REJECT']
    sent = len(io.jobs)
    _joints(core, off=2.0)          # 닿음 기준 3도 미만
    ok, _ = core.command('RETRY_TASK', tid)
    assert ok
    core.tick(1.3)
    assert io.jobs[sent:] == [('cook_cell', 'COOK_FRIED_RICE')]


def test_retry_refused_when_joint_report_is_stale():
    """관절값이 3초 넘게 오래됐으면 판정하지 않고 거절."""
    core, io = _core()
    tid = _stopped_rice(core, io)
    _joints(core)
    core.now += 3.5
    ok, msg = core.command('RETRY_TASK', tid)
    assert not ok and '관절값 보고 없음' in msg


def test_chicken_cell_retry_requires_fresh_base_reports():
    core, io = _core()
    tid = core.submit_task('COOK', menu='FRIED', table_id=1)
    core.tick(1.0)
    assert io.jobs[-1] == ('cook_cell', 'COOK_FRIED_CHICKEN')   # [수정 2026-12-21] 셀 작업 하나
    core.command('ESTOP', 'ALL')
    core.on_arm_result(io.jobs[-1][0], tid, False, 'E_STOP')
    core.command('RESUME', 'ALL')
    ok, msg = core.command('RETRY_TASK', tid)
    assert not ok and 'ARM_RECOVER' in msg
    _joints(core, off=5.0)
    assert not core.command('RETRY_TASK', tid)[0]
    _joints(core)
    core.now += 3.5
    assert not core.command('RETRY_TASK', tid)[0]
    _joints(core)
    assert core.command('RETRY_TASK', tid)[0]


def test_recover_rejected_while_other_arm_works():
    """오른팔이 작업 중이라고 보고하면 웍 팔 대기 자세 복귀는 거절."""
    core, io = _core()
    core.submit_task('COOK', menu='FRIED', table_id=1)
    core.tick(1.0)
    assert io.jobs[-1] == ('cook_cell', 'COOK_FRIED_CHICKEN')   # [수정 2026-12-21] 셀 작업 하나
    # [수정 2026-12-23] 주문 큐에 보낸 조리 자체로는 막지 않음(조리 중이면 마스터가 두 팔 모두 거절).
    # 팔이 작업 중이라고 보고하면 관제도 전처럼 거절
    core.on_arm_status('cook_arm_a', 'COOKING', 'MOTION_COOK_FRIED_CHICKEN', 'X')
    ok, msg = core.command('ARM_RECOVER', 'cook_arm_b')
    assert not ok and 'cook_arm_a 작업 중' in msg
    # 웍 팔 쪽 보고가 작업 중이어도 같음
    core2, _ = _core()
    core2.on_arm_status('cook_arm_b', 'COOKING', 'STIR_FRY', 'X')
    ok, msg = core2.command('ARM_RECOVER', 'cook_arm_a')
    assert not ok and 'cook_arm_b 작업 중' in msg


# [수정 2026-12-22] 사용자: 온 순서대로(FIFO). 튀김을 볶음밥보다 먼저 보내던 규칙(C-9)은 셀 조리에 쓰지 않음.
@pytest.mark.parametrize('menus', [('FRIED_RICE', 'FRIED'), ('FRIED', 'FRIED_RICE')])
def test_cell_orders_are_sent_in_arrival_order(menus):
    """양념(셀 아님)이 오른팔을 쥔 동안은 둘 다 기다리고, 놓으면 온 순서대로 마스터에 보냄."""
    core, io = _core()
    core.submit_task('COOK', menu='SEASONED', table_id=1)
    core.tick(1.0)
    assert io.jobs == [('cook_arm_a', 'LOAD_BASKET')]
    ids = [core.submit_task('COOK', menu=m, table_id=2) for m in menus]
    core.tick(1.1)
    assert len(io.jobs) == 1
    core.cook_jobs[0].task.state = 'CANCELED'
    core.cook_jobs[0].busy = False
    core.tick(1.2)
    core.tick(1.3)
    first = {'FRIED_RICE': 'COOK_FRIED_RICE', 'FRIED': 'COOK_FRIED_CHICKEN'}
    assert io.jobs[1:] == [('cook_cell', first[m]) for m in menus]
    assert core.res_owner['ARM_A'] == ids[0]