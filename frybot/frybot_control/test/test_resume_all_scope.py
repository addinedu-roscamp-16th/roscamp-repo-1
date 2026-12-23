"""전체 비상 정지 해제 범위 시험(작업 지시 31, R05-03·R05-04).

[수정 2026-12-05] 작업 지시 31 신규: RESUME ALL 은 이번 ESTOP ALL 이 세운
로봇과 그때 E_STOP 으로 보류한 임무만 되돌린다. 개별 정지·일시 중단·다른
사유 보류는 남기고 응답에 보여 준다. 전체 정지 중 개별 RESUME·RETRY_TASK
는 거절한다(사용자 결정 A).
"""
import pytest

from frybot_control.fleet_core import FleetCore
from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel

pytestmark = pytest.mark.usefixtures('v06b_map_env')
FIRST = '전체 재개(RESUME ALL)를 먼저'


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


def _run(w: MockFleet, seconds: float) -> None:
    """모의 시각을 seconds 만큼 돌린다."""
    end = w.t + seconds
    while w.t < end:
        w.step()


def _driving(w: MockFleet):
    """SERVE 하나를 넣고 맡은 로봇이 움직이기 시작할 때까지 돌린다."""
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 6.0)
    t = w.core.tasks[tid]
    r = w.core.robots[t.robot_id]
    assert t.state == 'IN_PROGRESS' and r.route
    return tid, r


def _cmd(w: MockFleet, *args) -> str:
    """명령을 보내고 성공을 확인한 뒤 문구를 돌려준다."""
    ok, msg = w.core.command(*args)
    assert ok, msg
    return msg


def test_individual_estop_before_estop_all_stays_stopped():
    """개별 ESTOP -> ESTOP ALL -> RESUME ALL: 그 로봇은 정지 유지."""
    w = _world()
    _cmd(w, 'ESTOP', 'pinky2', 'x')
    _cmd(w, 'ESTOP', 'ALL', 'test')
    msg = _cmd(w, 'RESUME', 'ALL')
    rs = w.core.robots
    assert rs['pinky2'].estop
    assert not rs['pinky1'].estop and not rs['pinky3'].estop
    assert 'pinky2' in msg and '개별 정지' in msg
    assert w.core.all_stopped is False


def test_paused_robot_stays_stopped_after_resume_all():
    """PAUSE -> ESTOP ALL(정지로 올림) -> RESUME ALL: 정지 유지, 임무 보류."""
    w = _world()
    tid, r = _driving(w)
    _cmd(w, 'PAUSE', r.id, 'x')
    _cmd(w, 'ESTOP', 'ALL', 'test')
    assert r.estop and not r.paused
    msg = _cmd(w, 'RESUME', 'ALL')
    assert r.estop and not r.route
    t = w.core.tasks[tid]
    assert t.state == 'SUSPENDED' and t.reason == 'PAUSED'
    assert r.id in msg


def test_other_suspension_is_kept_by_resume_all():
    """NO_PROGRESS 보류 + ESTOP ALL -> RESUME ALL: 로봇은 풀고 임무는 보류."""
    w = _world()
    tid, r = _driving(w)
    w.core.on_route_result(r.id, r.plan_version, False, 'NO_PROGRESS', 0)
    t = w.core.tasks[tid]
    assert t.state == 'SUSPENDED' and t.reason == 'NO_PROGRESS'
    _cmd(w, 'ESTOP', 'ALL', 'test')
    msg = _cmd(w, 'RESUME', 'ALL')
    _run(w, 3.0)
    assert not r.estop
    assert t.state == 'SUSPENDED' and t.reason == 'NO_PROGRESS'
    assert not r.route
    assert tid in msg and 'NO_PROGRESS' in msg


def test_estop_during_all_stop_is_kept_individually():
    """전체 정지 중 개별 ESTOP -> RESUME ALL: 그 로봇·임무만 남음."""
    w = _world()
    tid, r = _driving(w)
    _cmd(w, 'ESTOP', 'ALL', 'test')
    _cmd(w, 'ESTOP', r.id, 'again')
    msg = _cmd(w, 'RESUME', 'ALL')
    assert r.estop
    assert w.core.tasks[tid].state == 'SUSPENDED'
    others = [o for o in w.core.robots.values() if o.id != r.id]
    assert all(not o.estop for o in others)
    assert r.id in msg and '개별 정지' in msg


def test_resume_and_retry_are_refused_during_all_stop():
    """전체 정지 중 개별 RESUME·RETRY_TASK 거절, 정지 유지, 기록 남김."""
    w = _world()
    tid, r = _driving(w)
    _cmd(w, 'ESTOP', 'ALL', 'test')
    ok, msg = w.core.command('RESUME', r.id)
    assert not ok and FIRST in msg
    assert r.estop and w.core.tasks[tid].state == 'SUSPENDED'
    ok, msg = w.core.command('RETRY_TASK', tid)
    assert not ok and FIRST in msg
    assert w.core.tasks[tid].state == 'SUSPENDED'
    assert [e for e in w.events if e['event'] == 'CMD_REJECT']
    _cmd(w, 'RESUME', 'ALL')
    _run(w, 150.0)
    assert w.core.tasks[tid].state == 'DONE'


def test_cook_retry_is_refused_during_all_stop():
    """전체 정지 중 COOK RETRY_TASK 도 거절(RESUMED 이벤트 없음)."""
    io = _IO()
    # [수정 2026-12-11] 작업 지시 47 C-10(T-109): cook_cell 인자 삭제
    core = FleetCore(io, robot_ids=['pinky1'], pv_base=0, cooking=True)
    tid = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)
    core.tick(1.0)
    ok, msg = core.command('ESTOP', 'ALL', 'test')
    assert ok, msg
    ok, msg = core.command('RETRY_TASK', tid)
    assert not ok and FIRST in msg
    assert core.tasks[tid].state == 'SUSPENDED'
    assert 'RESUMED' not in [e[1] for e in io.events]


def test_cancel_during_all_stop_then_resume_all():
    """전체 정지 중 CANCEL_TASK -> RESUME ALL: 취소 유지, 로봇은 풀림."""
    w = _world()
    tid, r = _driving(w)
    _cmd(w, 'ESTOP', 'ALL', 'test')
    _cmd(w, 'CANCEL_TASK', tid, 'x')
    _cmd(w, 'RESUME', 'ALL')
    _run(w, 3.0)
    assert w.core.tasks[tid].state == 'CANCELED'
    assert not r.estop and r.task is None


def test_reassign_during_all_stop_is_not_retried_on_the_old_robot():
    """전체 정지 중 REASSIGN -> RESUME ALL: 옛 로봇에서 다시 시작하지 않음."""
    w = _world()
    tid, r = _driving(w)
    _cmd(w, 'ESTOP', 'ALL', 'test')
    _cmd(w, 'REASSIGN', tid)
    _cmd(w, 'RESUME', 'ALL')
    t = w.core.tasks[tid]
    assert t.state in ('PENDING', 'IN_PROGRESS')
    assert r.task is None or r.task.id != tid or t.robot_id == r.id
    _run(w, 150.0)
    assert t.state == 'DONE'


def test_estop_all_twice_then_resume_all():
    """ESTOP ALL 두 번 -> RESUME ALL 한 번: 모두 풀리고 임무 완료."""
    w = _world()
    tid, _ = _driving(w)
    _cmd(w, 'ESTOP', 'ALL', 'a')
    _run(w, 1.0)
    _cmd(w, 'ESTOP', 'ALL', 'b')
    _cmd(w, 'RESUME', 'ALL')
    assert all(not r.estop for r in w.core.robots.values())
    _run(w, 150.0)
    assert w.core.tasks[tid].state == 'DONE'


def test_driving_robots_stop_and_resume_as_before():
    """정상 주행 로봇: ESTOP ALL -> RESUME ALL 로 임무를 끝까지(기존 동작)."""
    w = _world()
    tid, r = _driving(w)
    _cmd(w, 'ESTOP', 'ALL', 'test')
    assert r.estop and not r.route
    assert w.core.tasks[tid].state == 'SUSPENDED'
    msg = _cmd(w, 'RESUME', 'ALL')
    assert '유지' not in msg
    _run(w, 150.0)
    assert w.core.tasks[tid].state == 'DONE'


def test_resume_after_resume_all_frees_the_kept_robot():
    """RESUME ALL 뒤 남은 개별 정지 로봇은 개별 RESUME 으로 풂."""
    w = _world()
    _cmd(w, 'ESTOP', 'pinky2', 'x')
    _cmd(w, 'ESTOP', 'ALL', 'test')
    _cmd(w, 'RESUME', 'ALL')
    _cmd(w, 'RESUME', 'pinky2')
    assert not w.core.robots['pinky2'].estop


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
        self.logs.append(dict(event=event, **fields))

    def task_event(self, ev):
        """임무 이벤트를 모은다."""
        self.events.append((ev['task_id'], ev['state']))

    def __getattr__(self, name):
        """그 밖의 FleetIO 호출은 무시한다."""
        return lambda *a, **k: None
