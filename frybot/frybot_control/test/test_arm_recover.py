"""조리 팔 대기 자세 복귀(ARM_RECOVER) 시험(작업 지시 35 C).

[수정 2026-12-05] 작업 지시 35 신규: 팔이 작업 중이 아니고 그 팔을 잡은
COOK 이 진행 중이 아닐 때만 받고, 전체 정지 중에는 거절한다. ALL 이면
오른팔(cook_arm_a) 먼저, 성공한 뒤 웍 팔(cook_arm_b). 보류된 COOK 은 복귀
뒤에도 보류 그대로(자동 재개 없음).
"""
import pytest

from frybot_control.fleet_core import COOK_ARM_BASE_DEG
from frybot_control.fleet_core import RECOVER_WAIT
from frybot_control.fleet_core import FleetCore

pytestmark = pytest.mark.usefixtures('v06b_map_env')


class _IO:
    """팔 작업·취소·기록을 모으는 FleetIO 대역."""

    def __init__(self) -> None:
        self.jobs, self.cancels, self.logs = [], [], []

    def arm_job(self, arm_id, task_id, job, duration, params):
        """팔 작업 요청을 모은다."""
        self.jobs.append((arm_id, task_id, job))

    def cancel_arm(self, arm_id, task_id=""):
        """팔 작업 취소를 모은다."""
        self.cancels.append(arm_id)

    def log(self, event, **fields):
        """기록을 모은다."""
        self.logs.append(dict(fields, event=event))

    def __getattr__(self, name):
        """그 밖의 FleetIO 호출은 무시한다."""
        return lambda *a, **k: None


class _Cell:
    """관제 코어와 시각."""

    def __init__(self) -> None:
        self.io = _IO()
        self.core = FleetCore(self.io, robot_ids=['pinky1'], pv_base=0,
                              cooking=True)  # 작업 지시 47 C-10
        self.now = 1.0

    def tick(self, n: int = 1) -> None:
        """코어를 0.1초씩 n 번 돌린다."""
        for _ in range(n):
            self.core.tick(self.now)
            self.now += 0.1

    def recover(self, target: str):
        """ARM_RECOVER 를 보낸다."""
        return self.core.command('ARM_RECOVER', target)

    def recovers(self) -> list:
        """보낸 RECOVER 작업의 팔 순서."""
        return [a for a, _, j in self.io.jobs if j == 'RECOVER']

    def state(self, arm: str) -> str:
        """화면용 복귀 상태."""
        return self.core.snapshot()['cooking']['recover'][arm]['state']


def _cook_until(c: _Cell, job: str) -> tuple:
    """볶음밥을 job 이 보내질 때까지 진행하고 (임무 id, 팔 id)."""
    tid = c.core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    for _ in range(50):
        c.tick()
        arm, task, sent = c.io.jobs[-1]
        if sent == job:
            return tid, arm
        c.core.on_arm_result(arm, tid, True)
    raise AssertionError(c.io.jobs)


def test_all_recovers_right_arm_first_then_wok_arm():
    """ALL: 오른팔 먼저, 성공 결과 뒤에 웍 팔."""
    c = _Cell()
    ok, msg = c.recover('ALL')
    assert ok, msg
    assert c.recovers() == ['cook_arm_a']
    c.tick(3)
    assert c.recovers() == ['cook_arm_a']
    c.core.on_arm_result('cook_arm_a', 'RECOVER-cook_arm_a', True)
    assert c.recovers() == ['cook_arm_a', 'cook_arm_b']
    c.core.on_arm_result('cook_arm_b', 'RECOVER-cook_arm_b', True)
    assert c.state('cook_arm_a') == 'OK' and c.state('cook_arm_b') == 'OK'
    res = [(x['robot_id'], x['result']) for x in c.io.logs
           if x['event'] == 'ARM_RECOVER']
    assert res == [('cook_arm_a', 'START'), ('cook_arm_a', 'OK'),
                   ('cook_arm_b', 'START'), ('cook_arm_b', 'OK')]


def test_first_arm_failure_skips_the_rest():
    """오른팔 복귀가 실패하면 웍 팔은 보내지 않음(SKIPPED)."""
    c = _Cell()
    c.recover('ALL')
    c.core.on_arm_result('cook_arm_a', 'RECOVER-cook_arm_a', False,
                         'ARM_TIMEOUT')
    assert c.recovers() == ['cook_arm_a']
    assert c.state('cook_arm_a') == 'FAIL'
    assert c.state('cook_arm_b') == 'SKIPPED'


# [수정 2026-12-23] 주문 큐에 보낸 조리는 관제가 막지 않고 마스터가 거절함(전: 관제가 거절).
# 조리 중 두 팔 모두 거절은 frybot_arm 의 마스터 시험이 확인
@pytest.mark.parametrize('target', ['cook_arm_b', 'ALL'])
def test_master_rejects_recover_while_cooking_and_cook_is_untouched(target):
    """조리 중 복귀는 마스터로 보내고, 거절 답이 와도 조리는 그대로."""
    c = _Cell()
    # [수정 2026-12-11] 작업 지시 48 E(T-115): 볶음밥은 셀 작업 하나
    tid, arm = _cook_until(c, 'COOK_FRIED_RICE')
    ok, msg = c.recover(target)
    assert ok, msg
    first = c.recovers()[0]
    c.core.on_arm_result(first, f'RECOVER-{first}', False, 'REJECTED')
    assert c.recovers() == [first] and c.state(first) == 'FAIL'
    assert c.core.tasks[tid].state == 'IN_PROGRESS'
    assert c.core.res_owner['ARM_B'] == tid
    c.core.on_arm_result(arm, tid, True)
    c.tick(2)
    assert c.core.tasks[tid].state == 'DONE'


def test_suspended_cook_stays_held_after_recover():
    """보류된 COOK: 복귀는 받고, 복귀 뒤에도 보류 그대로."""
    c = _Cell()
    tid, arm = _cook_until(c, 'COOK_FRIED_RICE')   # 작업 지시 48 E
    c.core.on_arm_result(arm, tid, False, 'FMS_LOST')
    t = c.core.tasks[tid]
    assert t.state == 'SUSPENDED'
    ok, msg = c.recover('ALL')
    assert ok, msg
    # 복귀 중 재시도는 거절
    ok, msg = c.core.command('RETRY_TASK', tid)
    assert not ok and '복귀 중' in msg
    c.core.on_arm_result('cook_arm_a', 'RECOVER-cook_arm_a', True)
    c.core.on_arm_result('cook_arm_b', 'RECOVER-cook_arm_b', True)
    n = len(c.io.jobs)
    c.tick(20)
    assert t.state == 'SUSPENDED' and t.reason == 'FMS_LOST'
    assert len(c.io.jobs) == n
    # [수정 2026-12-11] 작업 지시 48 E(T-115): 도구 동작 재시도는 두 팔
    # 관절값이 대기 자세일 때만(T-109)
    for a, base in COOK_ARM_BASE_DEG.items():
        c.core.on_arm_joints(a, list(base))
    ok, msg = c.core.command('RETRY_TASK', tid)
    assert ok, msg


def test_rejected_while_all_stopped_and_unknown_arm():
    """전체 정지 중·모르는 팔은 거절."""
    c = _Cell()
    c.core.command('ESTOP', 'ALL', 'test')
    ok, msg = c.recover('cook_arm_a')
    assert not ok and '전체 정지' in msg
    c.core.command('RESUME', 'ALL')
    ok, msg = c.recover('cook_arm_c')
    assert not ok


def test_rejected_while_already_recovering():
    """복귀 중인 팔에 또 보내면 거절."""
    c = _Cell()
    assert c.recover('cook_arm_b')[0]
    ok, msg = c.recover('cook_arm_b')
    assert not ok and '복귀 중' in msg


def test_estop_all_cancels_recovery_and_queue():
    """복귀 중 ESTOP ALL: 그 팔 취소, 남은 순서는 SKIPPED."""
    c = _Cell()
    c.recover('ALL')
    c.core.command('ESTOP', 'ALL', 'test')
    assert 'cook_arm_a' in c.io.cancels
    assert c.state('cook_arm_b') == 'SKIPPED'


def test_no_result_times_out():
    """결과가 RECOVER_WAIT 넘게 없으면 취소하고 FAIL(NO_RESULT)."""
    c = _Cell()
    c.recover('cook_arm_a')
    c.tick(int(RECOVER_WAIT * 10) + 5)
    assert c.io.cancels == ['cook_arm_a']
    rec = c.core.snapshot()['cooking']['recover']['cook_arm_a']
    assert rec['state'] == 'FAIL' and rec['reason'] == 'NO_RESULT'


def test_cook_waits_while_arm_recovers():
    """복귀 중인 팔은 새 COOK 이 잡지 않음(끝난 뒤 시작)."""
    c = _Cell()
    c.recover('cook_arm_b')
    tid = c.core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    c.tick(5)
    assert [j for _, t, j in c.io.jobs if t == tid] == []
    c.core.on_arm_result('cook_arm_b', 'RECOVER-cook_arm_b', True)
    c.tick(3)
    # [수정 2026-12-11] 작업 지시 48 E(T-115): 볶음밥은 셀 작업 하나
    assert [j for _, t, j in c.io.jobs if t == tid] == ['COOK_FRIED_RICE']


def test_proto_store_accepts_without_cooking_flag(monkeypatch):
    """가상 매장(proto)은 cooking 값 없이도 받음(COOK 접수와 같은 기준)."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'proto')
    core = FleetCore(_IO(), robot_ids=['pinky1'], pv_base=0)
    ok, msg = core.command('ARM_RECOVER', 'cook_arm_a')
    assert ok, msg
