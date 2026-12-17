"""실측 지도에서 임무를 놓았거나 길을 비켜 준 로봇의 홈 복귀(T-69).

[수정 2026-12-01] T-69: 신규. 모의 함대(MockFleet, ROS 없음)로
test_map_v06b(노드·통로는 v06 과 같음)에서 본다. pinky1 홈 H1, pinky2 홈 H2.
"""
import os

os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'

import pytest  # noqa: E402

from frybot_control.mock_fleet import MockFleet  # noqa: E402
from frybot_control.mock_fleet import TimeModel  # noqa: E402


# [수정 2026-12-05] 작업 지시 28(사용자 지시: 확인은 세 대): pinky3 을 H3
# 에 함께 세움(p3 를 빈 문자열로 주면 예전 두 대)
def _world(p1: str = 'H1', p2: str = 'H2', p3: str = 'H3') -> MockFleet:
    """pinky1 을 p1, pinky2 를 p2, pinky3 을 p3 에 세운 모의 관제."""
    os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'
    ids = ['pinky1', 'pinky2'] + (['pinky3'] if p3 else [])
    w = MockFleet(ids, TimeModel('ideal', 0.08), dt=0.1,
                  pv_base=0, scheduler='min_cost_eta_rh', planner='sipp')
    w.place('pinky1', p1)
    w.place('pinky2', p2)
    if p3:
        w.place('pinky3', p3)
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
    # [수정 2026-12-05] 작업 지시 28: 세 대. H3 의 pinky3 도 처음에는 세워
    # pinky1 이 받게 하고, 둘을 함께 풀어 B1 의 pinky2 로 재배정되는지 봄
    for rid in ('pinky2', 'pinky3'):
        ok, msg = w.core.command('PAUSE', rid, 'test')
        assert ok, msg
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 2.0)
    assert w.core.tasks[tid].robot_id == 'pinky1'
    for rid in ('pinky2', 'pinky3'):
        ok, msg = w.core.command('RESUME', rid)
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


# [수정 2026-12-17] T-133: 마커 도킹 실패는 다시 시도하지 않고 이유를 알림
@pytest.mark.parametrize(('reason', 'kind'), [
    ('MARKER_DOCK_OFF', 'MARKER_DOCK_OFF'),
    ('MARKER_DOCK_FAILED', 'MARKER_DOCK_FAILED'),
    ('MARKER_DOCK_TIMEOUT', 'MARKER_DOCK_FAILED')])
def test_marker_dock_failure_alerts_and_waits(reason, kind):
    """홈 앞에서 도킹하지 못하면 알람을 내고 관리자를 기다린다."""
    w = _world('B3', 'H2')
    r = w.core.robots['pinky1']
    w.core._return_home(r, reason='test')
    w.core.io.cancel_route('pinky1')
    w.core.on_route_result('pinky1', r.plan_version, False, reason, 0)
    plans = len(_logs(w, 'PLAN', 'pinky1'))
    _run(w, 30.0)
    assert not r.route and len(_logs(w, 'PLAN', 'pinky1')) == plans
    assert {kind, 'HOME_RETURN_FAIL'} <= set(r.fault_since)
    assert len([e for e in _logs(w, 'ALERT', 'pinky1')
                if e['reason'].startswith(reason)]) == 1
    ok, msg = w.core.command('GO_HOME', 'pinky1')
    assert ok, msg
    _run(w, 60.0)
    assert _settled_at(w, 'pinky1', 'H1') and kind not in r.fault_since


def test_marker_dock_failure_suspends_the_task():
    """임무 중이면 재시도 없이 보류한다."""
    w = _world('B3', 'H2')
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky1', 'H1')
    assert ok, msg
    r = w.core.robots['pinky1']
    task = r.task
    w.core.on_route_result('pinky1', r.plan_version, False,
                           'MARKER_DOCK_OFF', 0)
    assert (task.state, task.reason) == ('SUSPENDED', 'MARKER_DOCK_OFF')
    assert r.fail_count == 0 and r.pending_goal is None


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


# [수정 2026-12-05] 작업 지시 28 10.1 A-2: 구간 중간에서 취소했는데 홈 가는
# 길이 계속 막히면 복귀를 풀고 알람 한 번
def test_cancel_mid_segment_blocked_for_good_alerts_once():
    """구간 중간(heading 남음) 취소 뒤 홈 길이 계속 막힘: HOME_RETURN_FAIL.

    구간 중간에 세우려고 보고를 잠시 끊고(위 재연결 시험과 같은 방법), 그
    사이 홈 가는 길(B5)을 관리자 이동 명령으로 세운 pinky2 가 막는다.
    """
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
    ok, msg = w.core.command('MOVE_TO_VERTEX', 'pinky2', 'B5')
    assert ok, msg
    _run(w, 30.0)
    assert _settled_at(w, 'pinky2', 'B5')
    dropped.clear()
    _run(w, 200.0)
    assert not r.returning and r.node != 'H1'
    assert len(_alerts(w, 'pinky1')) == 1
    assert 'HOME_RETURN_FAIL' in r.fault_since


def _yielding_with_task() -> tuple:
    """SERVE 중인 pinky1 이 pinky2 에게 비켜 서는 중인 상태를 만든다.

    2대 모의에서는 임무 중 양보가 저절로 잘 생기지 않아 관제의 양보
    처리(_retreat)를 직접 부른다(12-04 경량 시뮬 demo 에서 실제로 일어난
    RETREAT yield_to=... 과 같은 상태: 경로는 비켜 설 자리, pending_goal 은
    임무 목적지, yield_to 는 상대).
    """
    w = _world()
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 8.0)
    r, o = w.core.robots['pinky1'], w.core.robots['pinky2']
    goal = w.core.graph.resolve(r.goal)
    assert w.core._retreat(r, o)
    assert r.yield_to == 'pinky2' and r.pending_goal[0] == goal
    _run(w, 1.0)
    return w, tid, r, goal


def _plans_to(w: MockFleet, rid: str, node: str, since: int) -> list:
    """since 번째 기록 뒤로 rid 로봇이 node 로 낸 계획."""
    return [e for e in w.events[since:]
            if e.get('robot_id') == rid and e.get('zone_id') == node
            and e.get('event') in ('PLAN', 'REPLAN')]


# [수정 2026-12-05] 작업 지시 28 10.1 A-3: 비켜 서는 중(yield_to 있음) 취소
def test_cancel_while_yielding_goes_home_not_to_old_goal():
    """비켜 서는 중 CANCEL_TASK: 취소된 목적지로 다시 가지 않고 홈으로."""
    w, tid, r, goal = _yielding_with_task()
    n0 = len(w.events)
    ok, msg = w.core.command('CANCEL_TASK', tid)
    assert ok, msg
    assert r.pending_goal is None or r.pending_goal[0] == 'H1'
    _run(w, 90.0)
    assert not _plans_to(w, 'pinky1', goal, n0)
    assert _settled_at(w, 'pinky1', 'H1'), (r.node, r.heading)


# [수정 2026-12-05] 작업 지시 28 10.1 A-3: 비켜 서는 중 보류 임무 REASSIGN
def test_reassign_while_yielding_goes_home_not_to_old_goal():
    """비켜 서는 중 보류된 임무의 REASSIGN: 옛 목적지로 가지 않고 홈으로."""
    w, tid, r, goal = _yielding_with_task()
    w.core._suspend(r.task, 'NO_PROGRESS')
    w.core.serving_robots = {'pinky2'}
    ok, msg = w.core.command('PAUSE', 'pinky2', 'keep pinky2 out')
    assert ok, msg
    n0 = len(w.events)
    ok, msg = w.core.command('REASSIGN', tid)
    assert ok, msg
    assert r.pending_goal is None or r.pending_goal[0] == 'H1'
    _run(w, 90.0)
    assert not _plans_to(w, 'pinky1', goal, n0)
    assert _settled_at(w, 'pinky1', 'H1'), (r.node, r.heading)


# [수정 2026-12-05] 작업 지시 28(사용자 지시: 세 대, A-3 은 실제 양보로):
# 세 대 주행에서 임무를 든 로봇이 실제로 양보(RETREAT)하는 순간에 명령을
# 넣음(_retreat 직접 호출 아님). 씨앗별 임무는 아래 _natural_plan 으로 만들고,
# 탐색 기록은 archive/sim_runs_2026-12-05/wo28_checks/a3_search3_out.txt
def _natural_plan(seed: int) -> list:
    """씨앗으로 정한 (시각, 종류, 테이블) 임무 목록(3~6건, 0~25 s)."""
    import random
    rnd = random.Random(seed)
    n = rnd.randint(3, 6)
    return sorted((rnd.uniform(0, 25), rnd.choice(['SERVE', 'COLLECT']),
                   rnd.randint(1, 6)) for _ in range(n))


def _until_yield_with_task(seed: int, unloaded: bool = False) -> tuple:
    """세 대를 돌려 임무를 든 로봇이 처음 RETREAT 한 순간에 멈춘다."""
    w = _world()
    plan, i, seen = _natural_plan(seed), 0, 0
    while w.t < 260.0:
        while i < len(plan) and plan[i][0] <= w.t:
            _, kind, tab = plan[i]
            if kind == 'SERVE':
                w.core.submit_task('SERVE', table_id=tab, menu='FRIED')
            else:
                w.core.submit_task('COLLECT', table_id=tab)
            i += 1
        w.step()
        new = [e for e in w.events[seen:] if e.get('event') == 'RETREAT']
        seen = len(w.events)
        for rid in sorted({e.get('robot_id') for e in new} - {None, ''}):
            r = w.core.robots[rid]
            if (r.yield_to and r.task is not None
                    and r.task.state == 'IN_PROGRESS'
                    and not (unloaded and r.task.carrying)):
                goal = r.pending_goal[0] if r.pending_goal else r.goal
                return w, r, r.task.id, goal, len(w.events)
    raise AssertionError(f'seed {seed}: no yield with a task')


def _stale_plans(w: MockFleet, rid: str, tid: str, goal: str,
                 since: int) -> list:
    """명령 뒤 다시 배정되기 전, 같은 임무로 옛 목적지를 계획한 기록."""
    out = []
    for e in w.events[since:]:
        if e.get('robot_id') != rid:
            continue
        if e.get('event') == 'TASK_ASSIGN':
            break
        if (e.get('event') in ('PLAN', 'REPLAN') and e.get('zone_id') == goal
                and e.get('task_id') in (tid, '', None)):
            out.append(e)
    return out


def test_cancel_during_natural_yield_three_robots():
    """세 대 실제 양보 중 CANCEL_TASK: 홈 복귀 먼저, 옛 목적지 재계획 없음."""
    # [수정 2026-12-05] 작업 지시 28 10.5 A-11: seed 2 는 낡은 yield_to 를
    # 지운 뒤 임무를 든 로봇의 RETREAT 가 260 s 안에 나지 않아(양보 장면이
    # 없음) 양보가 나는 seed 3 으로 바꿈. 시험 내용은 그대로
    for seed in (0, 1, 3):
        w, r, tid, goal, since = _until_yield_with_task(seed)
        ok, msg = w.core.command('CANCEL_TASK', tid)
        assert ok, msg
        _run(w, 120.0)
        assert not _stale_plans(w, r.id, tid, goal, since), seed
        assert [e for e in w.events[since:]
                if e.get('event') == 'RETURN_HOME'
                and e.get('robot_id') == r.id], seed


def test_reassign_during_natural_yield_three_robots():
    """세 대 실제 양보 중(음식 싣기 전) 보류 → REASSIGN: 같은 결과."""
    for seed in (0, 3, 11):
        w, r, tid, goal, since = _until_yield_with_task(seed, unloaded=True)
        w.core._suspend(r.task, 'TEST')     # REASSIGN 은 보류 임무에만
        ok, msg = w.core.command('REASSIGN', tid)
        assert ok, msg
        _run(w, 120.0)
        assert not _stale_plans(w, r.id, tid, goal, since), seed
        assert [e for e in w.events[since:]
                if e.get('event') == 'RETURN_HOME'
                and e.get('robot_id') == r.id], seed
