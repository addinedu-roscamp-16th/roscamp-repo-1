"""작업 지시 95(T-154): 서빙 팔을 늘 온라인으로 봄(기본 켬).

로봇이 서빙 팔 OFFLINE 을 보고해도 관제는 대기로 보고 SERVE·COLLECT 를 준다.
실제로 끊긴 사실은 이력에 바뀔 때 한 번만 남는다. 스위치를 끄면 예전 동작
(test_serving_arm_offline.py). 모의 함대, test_map_v06b.
"""
import os

os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'

import pytest  # noqa: E402

from frybot_control.mock_fleet import MockFleet  # noqa: E402
from frybot_control.mock_fleet import TimeModel  # noqa: E402

ROBOTS = ('pinky1', 'pinky2', 'pinky3')
NEVER = ('OFFLINE', '')                       # 구동부 보고를 받은 적 없음
LOST = ('OFFLINE', 'COMMUNICATION_ERROR')     # 두절, 구동부의 OFFLINE


def _world(**kw) -> MockFleet:
    os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'
    w = MockFleet(list(ROBOTS), TimeModel('ideal', 0.08), dt=0.1, pv_base=0,
                  scheduler='min_cost_eta_rh', planner='ccbs', **kw)
    for rid, home in zip(ROBOTS, ('H1', 'H2', 'H3'), strict=True):
        w.place(rid, home)
    return w


def _run(w: MockFleet, seconds: float, arm) -> None:
    """세 대가 같은 팔 상태를 1초마다 보고(None 이면 보고 없음)."""
    end, last = w.t + seconds, -1.0
    while w.t < end:
        if arm is not None and w.t - last >= 1.0:
            for rid in ROBOTS:
                w.core.on_arm_status(rid, arm[0], error=arm[1])
            last = w.t
        w.step()


def _links(w: MockFleet) -> list:
    return [(e['robot_id'], e['result']) for e in w.events
            if e['event'] == 'SERVING_ARM_LINK']


@pytest.mark.parametrize('arm', [NEVER, LOST, None])
def test_all_three_are_online_and_take_serve(arm):
    """연결 안 됨·두절·보고 없음 모두 온라인, 알람 없음, 배정됨."""
    w = _world()
    _run(w, 2.0, arm)
    for r in w.core.snapshot()['robots']:
        assert r['arm']['state'] == 'IDLE'
        assert not r['arm'].get('offline')
        assert r['arm']['error'] == ''
        assert 'ARM_OFFLINE' not in r['fault_since']
        assert 'ARM_ERROR' not in r['fault_since']
        assert r['available']
    tids = [w.core.submit_task('SERVE', table_id=1, menu='FRIED')
            for _ in ROBOTS]
    _run(w, 5.0, arm)
    got = {w.core.tasks[t].robot_id for t in tids}
    assert got == set(ROBOTS)


@pytest.mark.parametrize('arm', [NEVER, LOST])
def test_switch_off_keeps_old_behaviour(arm):
    """끄면 같은 보고에서 연결 안 됨·알람·배정 제외."""
    w = _world(serving_arm_always_online=False)
    _run(w, 2.0, arm)
    for r in w.core.snapshot()['robots']:
        assert r['arm']['offline']
        assert 'ARM_OFFLINE' in r['fault_since']
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    _run(w, 5.0, arm)
    assert w.core.tasks[tid].state == 'PENDING'
    assert _links(w) == []


def test_real_link_state_is_logged_once_per_change():
    """실제 끊김·복귀는 바뀔 때만 이력에 남음."""
    w = _world()
    _run(w, 5.0, ('IDLE', ''))
    assert _links(w) == []
    _run(w, 5.0, LOST)
    assert sorted(_links(w)) == [(r, 'OFFLINE') for r in ROBOTS]
    _run(w, 5.0, ('IDLE', ''))
    assert sorted(_links(w)[3:]) == [(r, 'ONLINE') for r in ROBOTS]


def test_arm_error_is_still_shown():
    """팔이 보고한 오류는 그대로 보이고 임무를 받지 않음."""
    w = _world()
    _run(w, 2.0, ('FAULT_HANDLING', 'ARM_ERROR'))
    for r in w.core.snapshot()['robots']:
        assert r['arm']['error'] == 'ARM_ERROR'
        assert 'ARM_ERROR' in r['fault_since']
        assert not r['available']


def test_cook_arm_offline_is_unchanged():
    """조리 팔의 OFFLINE 은 바꾸지 않음."""
    w = _world(cooking=True)
    w.core.on_arm_status('cook_arm_a', 'OFFLINE',
                         error='COMMUNICATION_ERROR')
    assert w.core.arm_reports['cook_arm_a']['state'] == 'OFFLINE'
    assert w.core._cook_arm_device('cook_arm_a', 'A')['error']


def test_serve_with_offline_arm_job_is_not_faked():
    """온라인으로 보여도 팔 작업 실패(ARM_OFFLINE)는 임무 보류."""
    w = _world()
    _run(w, 2.0, LOST)
    tid = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    t = w.core.tasks[tid]
    for _ in range(3000):
        w.step()
        r = w.core.robots.get(t.robot_id)
        if r is not None and r.arm_busy:
            break
    assert r.arm_busy
    w.arm.clear()
    w.core.on_arm_result(t.robot_id, tid, False, 'ARM_OFFLINE')
    assert (t.state, t.reason) == ('SUSPENDED', 'ARM_OFFLINE')
