"""작업 지시 47 D(T-110): 서빙 팔 OFFLINE 인 로봇에는 SERVE·COLLECT 를 안 줌.

로봇(mobile_controller)이 /fleet/arm_status 에 OFFLINE 을 실으면(팔 구동부
보고를 받은 적 없음 = 연결 안 됨, 3초 넘게 끊김 = 연결 두절) 관제는 그
로봇을 오류로 치지 않고(안내·이동은 됨) 서빙·회수만 다른 로봇에 준다.
[수정 2026-12-21] 작업 지시 95(T-154): 기본은 늘 온라인이라, 이 시험은
serving_arm_always_online=False 로 예전 동작을 봄.
모의 함대(MockFleet, test_map_v06b) pinky1 홈 H1, pinky2 홈 H2.
"""
import os

os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'

from frybot_control.mock_fleet import MockFleet  # noqa: E402
from frybot_control.mock_fleet import TimeModel  # noqa: E402


def _world() -> MockFleet:
    os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'
    w = MockFleet(['pinky1', 'pinky2'], TimeModel('ideal', 0.08), dt=0.1,
                  pv_base=0, scheduler='min_cost_eta_rh', planner='ccbs',
                  serving_arm_always_online=False)
    w.place('pinky1', 'H1')
    w.place('pinky2', 'H2')
    return w


def _run(w: MockFleet, seconds: float, arm1=('OFFLINE', '')) -> None:
    """모의 시각을 돌리며 pinky1 서빙 팔 상태를 1초마다 보고.

    arm1 이 None 이면 팔 상태를 보고하지 않음(재배포 전 로봇).
    """
    end, last = w.t + seconds, -1.0
    while w.t < end:
        if arm1 is not None and w.t - last >= 1.0:
            w.core.on_arm_status('pinky1', arm1[0], error=arm1[1])
            w.core.on_arm_status('pinky2', 'IDLE')
            last = w.t
        w.step()


def test_offline_arm_robot_does_not_get_serve():
    """가까운 pinky1 의 팔이 OFFLINE 이면 SERVE 는 pinky2 가 받음."""
    w = _world()
    _run(w, 2.0)
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 5.0)
    assert w.core.tasks[tid].robot_id == 'pinky2'
    r1 = w.core.robots['pinky1']
    assert w.core._fault(r1) == ''          # 로봇 오류는 아님
    arm = w.core._serving_arm(r1)
    assert arm['offline'] and arm['ko'] == '연결 안 됨'
    snap = w.core.snapshot()
    rs = {r['id']: r for r in snap['robots']}
    assert rs['pinky1']['arm']['offline']
    assert 'ARM_OFFLINE' in rs['pinky1']['fault_since']


def test_lost_arm_shows_lost_and_move_is_still_accepted():
    """연결 두절(COMMUNICATION_ERROR)은 '연결 두절', 이동 명령은 받음."""
    w = _world()
    _run(w, 2.0, arm1=('OFFLINE', 'COMMUNICATION_ERROR'))
    r1 = w.core.robots['pinky1']
    assert w.core._serving_arm(r1)['ko'] == '연결 두절'
    assert w.core._unmovable_reason(r1, 'B3') == ''
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky1', 'B3')
    assert ok, msg


def test_both_offline_keeps_serve_pending_then_assigns_when_back():
    """두 로봇 다 OFFLINE 이면 대기, 한쪽이 돌아오면 그 로봇이 받음."""
    w = _world()
    end = w.t + 2.0
    while w.t < end:
        for rid in ('pinky1', 'pinky2'):
            w.core.on_arm_status(rid, 'OFFLINE')
        w.step()
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    end = w.t + 5.0
    while w.t < end:
        for rid in ('pinky1', 'pinky2'):
            w.core.on_arm_status(rid, 'OFFLINE')
        w.step()
    assert w.core.tasks[tid].state == 'PENDING'
    end = w.t + 5.0
    while w.t < end:
        w.core.on_arm_status('pinky1', 'IDLE')
        w.core.on_arm_status('pinky2', 'OFFLINE')
        w.step()
    assert w.core.tasks[tid].robot_id == 'pinky1'


def test_old_robot_without_report_is_unchanged():
    """팔 보고가 없는 로봇(재배포 전)은 예전처럼 추정값·배정 그대로."""
    w = _world()
    _run(w, 2.0, arm1=None)
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 5.0, arm1=None)
    # 같은 자리에서 팔 OFFLINE 이 아니면 가까운 pinky1 이 받음
    assert w.core.tasks[tid].robot_id == 'pinky1'
    r1 = w.core.robots['pinky1']
    assert not w.core._serving_arm(r1).get('offline')
