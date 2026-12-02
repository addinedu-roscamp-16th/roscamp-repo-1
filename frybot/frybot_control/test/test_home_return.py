"""실측 지도에서 임무를 놓았거나 길을 비켜 준 로봇의 홈 복귀(T-69).

[수정 2026-12-01] T-69: 신규. 모의 함대(MockFleet, ROS 없음)로
test_map_v06b(노드·통로는 v06 과 같음)에서 본다. pinky1 홈 H1, pinky2 홈 H2.
"""
import os

os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'

from frybot_control.mock_fleet import MockFleet  # noqa: E402
from frybot_control.mock_fleet import TimeModel  # noqa: E402


def _world(p1: str = 'H1', p2: str = 'H2') -> MockFleet:
    """pinky1 을 p1, pinky2 를 p2 에 세운 모의 관제."""
    os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'
    w = MockFleet(['pinky1', 'pinky2'], TimeModel('ideal', 0.08), dt=0.1,
                  pv_base=0, scheduler='min_cost_eta_rh', planner='sipp')
    w.place('pinky1', p1)
    w.place('pinky2', p2)
    for _ in range(5):
        w.step()
    return w


def _run(w: MockFleet, seconds: float) -> None:
    """모의 시각을 seconds 만큼 돌린다."""
    end = w.t + seconds
    while w.t < end:
        w.step()


def _settled_at(w: MockFleet, rid: str, node: str) -> bool:
    """관제가 보는 로봇이 node 위에 경로·heading 없이 서 있는지."""
    r = w.core.robots[rid]
    return (r.node == node and not r.heading and not r.route
            and not r.pending_goal)


def _logs(w: MockFleet, event: str, rid: str) -> list:
    """모의 관제 기록 중 rid 로봇의 event."""
    return [e for e in w.events
            if e.get('event') == event and e.get('robot_id') == rid]


def test_cancel_task_mid_segment_goes_home():
    """주행 중 CANCEL_TASK: 구간 중간에 선 로봇이 홈으로(A-1·A-2)."""
    w = _world()
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 8.0)
    r = w.core.robots['pinky1']
    assert r.task is not None and r.task.id == tid and r.heading
    ok, msg = w.core.command('CANCEL_TASK', tid)
    assert ok, msg
    _run(w, 60.0)
    assert _settled_at(w, 'pinky1', 'H1'), (r.node, r.heading)
    assert _logs(w, 'RETURN_HOME', 'pinky1')


def test_rebalance_released_robot_goes_home():
    """재배정(TASK_REBALANCE)으로 임무를 놓은 로봇이 홈으로."""
    w = _world('H1', 'B1')
    ok, msg = w.core.command('PAUSE', 'pinky2', 'test')
    assert ok, msg
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 2.0)
    assert w.core.tasks[tid].robot_id == 'pinky1'
    ok, msg = w.core.command('RESUME', 'pinky2')
    assert ok, msg
    _run(w, 15.0)
    assert [e for e in w.events if e.get('event') == 'TASK_REBALANCE']
    assert w.core.tasks[tid].robot_id == 'pinky2'
    _run(w, 90.0)
    assert _settled_at(w, 'pinky1', 'H1'), w.core.robots['pinky1'].node


def test_reassign_released_robot_goes_home():
    """보류 임무의 REASSIGN 으로 임무를 놓은 로봇이 홈으로."""
    w = _world()
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 8.0)
    r = w.core.robots['pinky1']
    # 로봇이 경로를 포기한 것처럼(NO_PROGRESS): 임무 보류
    w.core.io.cancel_route('pinky1')
    w.core.on_route_result('pinky1', r.plan_version, False, 'NO_PROGRESS', 0)
    assert w.core.tasks[tid].state == 'SUSPENDED'
    # 다시 대기열에 든 임무를 pinky1 이 도로 받지 않게, 서빙 로봇을
    # 일시 중단한 pinky2 로만 둠
    w.core.serving_robots = {'pinky2'}
    ok, msg = w.core.command('PAUSE', 'pinky2', 'keep pinky2 out')
    assert ok, msg
    ok, msg = w.core.command('REASSIGN', tid)
    assert ok, msg
    _run(w, 60.0)
    assert w.core.tasks[tid].state == 'PENDING'
    assert _settled_at(w, 'pinky1', 'H1'), (r.node, r.heading, r.task)


def test_idle_robot_makes_way_then_goes_home():
    """임무 없이 길을 비켜 준 로봇(홈이 쉬는 자리)이 상대가 지나간 뒤 홈으로."""
    w = _world('D1_IN', 'H2')
    # 임무를 놓고 홈으로 가다 길이 막혀 선 로봇과 같은 상태
    w.core.robots['pinky1'].rest_home = True
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky2', 'D1_STOP')
    assert ok, msg
    _run(w, 150.0)
    assert [e for e in _logs(w, 'RETREAT', 'pinky1')
            if 'idle_makes_way' in e.get('reason', '')]
    assert _settled_at(w, 'pinky2', 'D1_STOP')
    assert _settled_at(w, 'pinky1', 'H1'), w.core.robots['pinky1'].node


def test_admin_placed_robot_stays_after_making_way():
    """관리자 이동 명령으로 세운 로봇은 비켜 준 뒤 홈으로 가지 않음(T-26)."""
    w = _world('H1', 'H2')
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky1', 'D1_IN')
    assert ok, msg
    _run(w, 60.0)
    assert _settled_at(w, 'pinky1', 'D1_IN')
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky2', 'D1_STOP')
    assert ok, msg
    _run(w, 150.0)
    assert [e for e in _logs(w, 'RETREAT', 'pinky1')
            if 'idle_makes_way' in e.get('reason', '')]
    assert _settled_at(w, 'pinky2', 'D1_STOP')
    assert w.core.robots['pinky1'].node != 'H1'
    assert not _logs(w, 'RETURN_HOME', 'pinky1')


def test_resume_leaves_idle_robot_in_place():
    """RESUME 뒤 임무 없는 로봇은 그 자리에 남음."""
    w = _world()
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 8.0)
    ok, msg = w.core.command('PAUSE', 'pinky1', 'test')
    assert ok, msg
    ok, msg = w.core.command('CANCEL_TASK', tid)
    assert ok, msg
    _run(w, 5.0)
    r = w.core.robots['pinky1']
    where = (r.node, r.heading)
    ok, msg = w.core.command('RESUME', 'pinky1')
    assert ok, msg
    _run(w, 30.0)
    assert (r.node, r.heading) == where and not r.route
    assert not _logs(w, 'RETURN_HOME', 'pinky1')


def _drop_reports(w: MockFleet) -> set:
    """끊긴 것처럼 보고를 버릴 로봇 집합(넣으면 그 로봇 보고를 버림)."""
    dropped = set()
    orig = w.core.on_robot_status

    def status(rid, *args, **kwargs):
        if rid in dropped:
            return
        orig(rid, *args, **kwargs)
    w.core.on_robot_status = status
    return dropped


def test_offline_robot_waits_then_goes_home_after_reassign():
    """끊긴 로봇의 보류 임무 REASSIGN: 끊긴 동안 경로 없음, 다시 연결되면 홈."""
    w = _world()
    dropped = _drop_reports(w)
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 8.0)
    dropped.add('pinky1')
    _run(w, w.core.offline_hold + 5.0)
    r = w.core.robots['pinky1']
    assert not r.online
    assert w.core.tasks[tid].state == 'SUSPENDED'
    w.core.serving_robots = {'pinky2'}
    ok, msg = w.core.command('PAUSE', 'pinky2', 'keep pinky2 out')
    assert ok, msg
    ok, msg = w.core.command('REASSIGN', tid)
    assert ok, msg
    _run(w, 10.0)
    assert not r.route and not r.pending_goal
    dropped.clear()
    _run(w, 60.0)
    assert r.online
    assert _settled_at(w, 'pinky1', 'H1'), (r.node, r.heading)


def test_cancel_during_arm_job_waits_for_arm():
    """팔 작업(LOAD) 중 CANCEL_TASK: 팔 작업이 끝난 뒤에 홈으로 출발."""
    w = _world()
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    r = w.core.robots['pinky1']
    end = w.t + 120.0
    while w.t < end and not r.arm_busy:
        w.step()
    assert r.arm_busy, 'arm job did not start'
    ok, msg = w.core.command('CANCEL_TASK', tid)
    assert ok, msg
    while r.arm_busy and w.t < end + 60.0:
        assert not r.route, 'route sent while the arm is moving'
        w.step()
    assert not r.arm_busy
    _run(w, 60.0)
    assert _settled_at(w, 'pinky1', 'H1'), (r.node, r.heading)


def _alerts(w: MockFleet, rid: str) -> list:
    """rid 로봇의 홈 복귀 실패 알람 이력(ALERT ... ADMIN_NOTIFIED)."""
    return [e for e in _logs(w, 'ALERT', rid)
            if 'HOME_RETURN_FAIL' in e.get('reason', '')]


def test_mid_segment_reconnect_blocked_then_goes_home():
    """구간 중간에서 끊겼다 다시 연결된 로봇의 홈 계획이 막혔다가 열리면 홈."""
    w = _world()
    dropped = _drop_reports(w)
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 8.0)
    r = w.core.robots['pinky1']
    assert r.heading
    dropped.add('pinky1')
    _run(w, 2.0)
    ok, msg = w.core.command('CANCEL_TASK', tid)
    assert ok, msg
    assert r.heading and r.return_wait == 'offline'
    # 홈 가는 길(B5)을 관리자 이동 명령으로 세운 pinky2 가 막음
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky2', 'B5')
    assert ok, msg
    _run(w, 30.0)
    assert _settled_at(w, 'pinky2', 'B5')
    dropped.clear()
    _run(w, 10.0)
    assert r.node != 'H1'
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky2', 'H2')
    assert ok, msg
    _run(w, 90.0)
    assert _settled_at(w, 'pinky1', 'H1'), (r.node, r.heading, r.returning)
    assert not _alerts(w, 'pinky1')


def test_home_route_fail_releases_returning_and_alerts_once():
    """복귀 경로가 ROUTE_FAIL 로 끝나면 복귀 중을 풀고 알람 한 번."""
    w = _world('B3', 'H2')
    r = w.core.robots['pinky1']
    w.core._return_home(r, reason='test')
    assert r.route and r.returning
    w.core.io.cancel_route('pinky1')
    w.core.on_route_result('pinky1', r.plan_version, False, 'NO_PROGRESS', 0)
    plans = len(_logs(w, 'PLAN', 'pinky1'))
    _run(w, 30.0)
    assert not r.returning and not r.route
    assert w.core.robot_state(r) != 'RETURNING'
    assert len(_alerts(w, 'pinky1')) == 1
    assert len(_logs(w, 'PLAN', 'pinky1')) == plans      # 다시 보내지 않음
    # 관리자 화면 알람 목록용(fault_since)
    assert 'HOME_RETURN_FAIL' in r.fault_since
    ok, msg = w.core.command('GO_HOME', 'pinky1')
    assert ok, msg
    w.step()
    assert 'HOME_RETURN_FAIL' not in r.fault_since
    _run(w, 60.0)
    assert _settled_at(w, 'pinky1', 'H1')


def test_home_return_blocked_for_good_gives_up_once():
    """홈 가는 길이 계속 막히면 재시도 상한 뒤 복귀 중을 풀고 알람 한 번."""
    w = _world('B3', 'H2')
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky2', 'B5')
    assert ok, msg
    _run(w, 30.0)
    r = w.core.robots['pinky1']
    w.core._return_home(r, reason='test')
    _run(w, 200.0)
    assert not r.returning and r.node == 'B3'
    assert len(_alerts(w, 'pinky1')) == 1
    assert 'HOME_RETURN_FAIL' in r.fault_since
    n = len(_logs(w, 'YIELD_STAY', 'pinky1'))
    _run(w, 30.0)
    assert len(_logs(w, 'YIELD_STAY', 'pinky1')) == n   # 더 시도하지 않음
