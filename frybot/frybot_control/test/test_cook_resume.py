"""전체 정지 뒤 조리 재개 방식 시험(작업 지시 32, R05-05·R05-06·R05-07).

[수정 2026-12-05] 작업 지시 32 신규: RESUME ALL 은 조리를 자동 재개하지
않고(SUSPENDED E_STOP 유지, 자원 유지), 사람이 확인한 뒤 RETRY_TASK 또는
CANCEL_TASK 한다. 정지 중 도착한 성공 결과는 공정 번호에 반영하고, 정지
결과가 오기 전의 RETRY_TASK 는 거절한다(사용자 결정 A).
[수정 2026-12-11] 작업 지시 48 E(T-115): 예전 5단계 볶음밥(STIR_FRY →
STIR_ASSIST → …)을 지워 운영과 같은 도구 동작 COOK_FRIED_RICE 하나로 다시
씀. 재시도는 두 팔이 대기 자세일 때만 받으므로(T-109) 관절값을 보고함.
"""
import pytest

from frybot_control.fleet_core import COOK_ARM_BASE_DEG
from frybot_control.fleet_core import COOK_CANCEL_WAIT
from frybot_control.fleet_core import FleetCore

pytestmark = pytest.mark.usefixtures('v06b_map_env')
WAIT = '팔 정지 결과 대기 중'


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

    def log(self, event, **fields):
        """기록을 모은다."""
        self.logs.append(dict(fields, event=event))

    def task_event(self, ev):
        """임무 이벤트를 모은다."""
        self.events.append((ev['task_id'], ev['state'], ev['reason']))

    def __getattr__(self, name):
        """그 밖의 FleetIO 호출은 무시한다."""
        return lambda *a, **k: None


class _Cell:
    """관제 코어와 시각을 함께 들고 다니는 조리 셀 대역."""

    def __init__(self) -> None:
        self.io = _IO()
        self.core = FleetCore(self.io, robot_ids=['pinky1', 'pinky2'],
                              pv_base=0, cooking=True)  # 작업 지시 47 C-10
        self.now = 1.0

    def tick(self, n: int = 1) -> None:
        """코어를 0.1초씩 n 번 돌린다."""
        for _ in range(n):
            self.core.tick(self.now)
            self.now += 0.1

    def cmd(self, *args) -> str:
        """명령을 보내고 성공을 확인한 뒤 문구를 돌려준다."""
        ok, msg = self.core.command(*args)
        assert ok, msg
        return msg

    def run_to(self, tid: str, job: str) -> str:
        """tid 의 팔 작업을 성공시키며 job 이 보내질 때까지 돌린다.

        Returns:
            job 을 받은 팔 id.
        """
        for _ in range(50):
            self.tick()
            arm, task, sent = self.io.jobs[-1]
            assert task == tid, self.io.jobs
            if sent == job:
                return arm
            self.core.on_arm_result(arm, tid, True)
        raise AssertionError(f'{job} not sent: {self.io.jobs}')

    def sent(self, tid: str) -> list:
        """tid 로 보낸 팔 작업 이름 목록."""
        return [j for _, t, j in self.io.jobs if t == tid]

    # [수정 2026-12-11] 작업 지시 48 E(T-115): 도구 동작 재시도 조건
    def at_base(self) -> None:
        """두 조리 팔 관절값을 지금 시각의 대기 자세로 보고한다."""
        for arm, base in COOK_ARM_BASE_DEG.items():
            self.core.on_arm_joints(arm, list(base))


# [수정 2026-12-11] 작업 지시 48 E(T-115): 볶음밥 팔 공정은 셀 작업
# COOK_FRIED_RICE 하나뿐이라 job 인자 삭제
JOB = 'COOK_FRIED_RICE'


def _stopped_at():
    """볶음밥 도구 동작 중 ESTOP ALL 한 셀과 (tid, 팔 id)."""
    c = _Cell()
    tid = c.core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    arm = c.run_to(tid, JOB)
    c.cmd('ESTOP', 'ALL', 'test')
    assert c.io.cancels[-1] == arm == 'cook_cell'
    return c, tid, arm


def test_resume_all_does_not_resend_cook_and_keeps_it_held():
    """조리 중 ESTOP ALL -> RESUME ALL: 팔 작업 재전송 없음, 보류 유지."""
    c, tid, arm = _stopped_at()
    c.core.on_arm_result(arm, tid, False, 'CANCELED')
    n = len(c.io.jobs)
    msg = c.cmd('RESUME', 'ALL')
    c.tick(30)
    assert len(c.io.jobs) == n
    t = c.core.tasks[tid]
    assert t.state == 'SUSPENDED' and t.reason == 'E_STOP'
    assert not c.core.estopped()
    assert '조리 보류 유지 1건' in msg and 'RETRY_TASK' in msg
    assert JOB in msg
    assert (tid, 'RESUMED', '') not in c.io.events
    assert [x for x in c.io.logs if x['event'] == 'COOK_HOLD']
    jobs = c.core.snapshot()['cooking']['jobs']
    assert jobs[0]['hold'] == JOB


def test_retry_after_resume_all_resends_the_stopped_step():
    """RESUME ALL 뒤 대기 자세 확인·RETRY_TASK: 셀 작업을 다시, 끝까지."""
    c, tid, arm = _stopped_at()
    c.core.on_arm_result(arm, tid, False, 'CANCELED')
    c.cmd('RESUME', 'ALL')
    c.tick(5)
    c.at_base()
    c.cmd('RETRY_TASK', tid)
    c.tick(3)
    assert c.sent(tid) == [JOB, JOB]
    c.core.on_arm_result('cook_cell', tid, True)
    c.tick(5)
    assert c.core.tasks[tid].state == 'DONE'


def test_cancel_after_resume_all_frees_arms_and_slot():
    """RESUME ALL 뒤 CANCEL_TASK: 팔·웍·받는 곳 칸 반환(T-71·T-79)."""
    c, tid, arm = _stopped_at()
    c.core.on_arm_result(arm, tid, False, 'CANCELED')
    c.cmd('RESUME', 'ALL')
    c.cmd('CANCEL_TASK', tid, 'admin')
    c.tick(3)
    assert all(v is None for v in c.core.res_owner.values())
    assert c.core.slots['WOK_PICKUP'] == 0
    assert not c.core.cook_jobs


# [수정 2026-12-11] 작업 지시 48 E(T-115): 5단계의 "중간 공정 성공" 시험
# (test_success_while_stopped_advances_and_is_not_resent)은 팔 공정이 하나라
# 아래 "마지막 팔 공정 성공" 시험과 같아져 합침
def test_last_step_success_while_stopped_waits_for_retry():
    """셀 작업이 정지 중 성공: 재전송 없음, READY 는 RETRY_TASK 뒤에."""
    c, tid, arm = _stopped_at()
    c.core.on_arm_result(arm, tid, True)
    t = c.core.tasks[tid]
    assert t.state == 'SUSPENDED' and t.reason == 'E_STOP'
    msg = c.cmd('RESUME', 'ALL')
    assert f'{JOB} 끝남' in msg
    c.tick(10)
    assert t.state == 'SUSPENDED'
    assert (tid, 'READY', 'WOK_PICKUP') not in c.io.events
    n = len(c.io.jobs)
    c.cmd('RETRY_TASK', tid)        # 남은 팔 작업이 없어 대기 자세 확인 없음
    c.tick(3)
    assert t.state == 'DONE' and len(c.io.jobs) == n
    assert (tid, 'READY', 'WOK_PICKUP') in c.io.events


def test_retry_is_refused_until_the_stop_result_arrives():
    """정지 결과 전 RETRY_TASK 거절, 결과(또는 대기 시간) 뒤 받음."""
    c, tid, arm = _stopped_at()
    c.cmd('RESUME', 'ALL')
    c.at_base()
    ok, msg = c.core.command('RETRY_TASK', tid)
    assert not ok and WAIT in msg
    assert c.core.tasks[tid].state == 'SUSPENDED'
    c.core.on_arm_result(arm, tid, False, 'CANCELED')
    assert c.core.tasks[tid].reason == 'E_STOP'
    c.cmd('RETRY_TASK', tid)


def test_missing_stop_result_is_released_after_the_cancel_wait():
    """정지 결과가 끝내 없으면 COOK_CANCEL_WAIT 뒤 RETRY_TASK 를 받음."""
    c, tid, _ = _stopped_at()
    c.cmd('RESUME', 'ALL')
    c.tick(int(COOK_CANCEL_WAIT * 10) + 5)
    assert [x for x in c.io.logs if x['event'] == 'COOK_STOP_WAIT']
    assert c.core.tasks[tid].reason == 'E_STOP'
    c.at_base()
    c.cmd('RETRY_TASK', tid)
    c.tick(3)
    assert c.sent(tid) == [JOB, JOB]


def test_held_cook_keeps_its_arms_from_other_cooks():
    """보류된 COOK 이 잡은 팔·웍에 다른 COOK 이 목표를 보내지 않음."""
    c, tid, arm = _stopped_at()
    c.core.on_arm_result(arm, tid, False, 'CANCELED')
    c.cmd('RESUME', 'ALL')
    t2 = c.core.submit_task('COOK', menu='FRIED_RICE', table_id=2)
    c.tick(40)
    assert c.sent(t2) == []
    assert c.core.res_owner['ARM_A'] == tid
    assert c.core.res_owner['ARM_B'] == tid
    assert c.core.res_owner['WOK'] == tid


def test_other_cook_suspension_retry_unchanged():
    """전체 정지와 무관한 보류(ARM_OFFLINE): RETRY_TASK 로 같은 공정 다시."""
    c = _Cell()
    tid = c.core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    arm = c.run_to(tid, JOB)
    c.core.on_arm_result(arm, tid, False, 'ARM_OFFLINE')
    t = c.core.tasks[tid]
    assert t.state == 'SUSPENDED' and t.reason == 'ARM_OFFLINE'
    c.at_base()
    c.cmd('RETRY_TASK', tid)
    c.tick(3)
    assert c.sent(tid) == [JOB, JOB]


def test_chicken_retry_requires_both_arms_at_base():
    from types import SimpleNamespace
    from frybot_control.fleet_core import FleetCore, RECOVER_ORDER
    job = SimpleNamespace(pc=0, ops=[('arm', 'CELL', 'COOK_FRIED_CHICKEN', 140)])
    for blocked in RECOVER_ORDER:
        probe = SimpleNamespace(_off_base=lambda arm: 'off' if arm == blocked else '')
        assert FleetCore._tool_retry_block(probe, job) == 'off'
    assert FleetCore._tool_retry_block(SimpleNamespace(_off_base=lambda arm: ''), job) == ''
