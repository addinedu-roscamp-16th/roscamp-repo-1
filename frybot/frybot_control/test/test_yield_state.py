"""양보 상태·예약표 어긋남(A-11 (가)(나)(다)) 재현 시험.

[수정 2026-12-05] 작업 지시 28 10.5 신규. (가) R5-12: 양보로 물러나는 중
새 경로를 받은 로봇이 yield_to 를 그대로 들고 있어, 상대가 T-24 규칙으로
그 로봇을 기다림. (다) D3: 끊긴 로봇·보류 임무 로봇을 4초 뒤 비킨다고
계산. (나) R5-13 수정은 벤치가 나빠져 되돌려, 낙관 예약표가 움직이는
로봇을 5초로 보는 것만 확인한다. ROS 없이 실행된다.
"""
import pytest

from frybot_control.fleet_core import INF
from frybot_control.fleet_core import Task
from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel

V07 = 'test_map_v07'


# [수정 2026-12-05] 작업 지시 28 10.7: 지도 설정을 수집 때 전역(os.environ)
# 에서 시험별 fixture 로 옮김. 전에는 같은 실행의 다른 시험 파일
# (test_task_reject 의 OfflineWorld, 가상 매장 기준)까지 v07 로 돌아 실패
@pytest.fixture(autouse=True)
def _v07_map_env(monkeypatch: pytest.MonkeyPatch) -> str:
    """시험 동안만 FRYBOT_MAP_ID 를 test_map_v07 로 둔다.

    Args:
        monkeypatch: pytest 내장 fixture(끝나면 원래 값으로 되돌림).

    Returns:
        지도 이름.
    """
    monkeypatch.setenv('FRYBOT_MAP_ID', V07)
    return V07


def _world():
    """v07 에 세 대: pinky1 A2, pinky2 A4, pinky3 B3."""
    w = MockFleet(['pinky1', 'pinky2', 'pinky3'], TimeModel('ideal', 0.08),
                  dt=0.1, pv_base=0, scheduler='min_cost_eta_rh',
                  planner='sipp')
    w.place('pinky1', 'A2')
    w.place('pinky2', 'A4')
    w.place('pinky3', 'B3')
    for _ in range(5):
        w.step()
    return w


def _held_until(tb_its, node):
    """예약표 궤적 중 node 에 머무는 마지막 시각(없으면 None)."""
    ends = [pts[-1][1] for pts in tb_its if pts and pts[-1][0] == node]
    return max(ends) if ends else None


def test_adopt_clears_stale_yield():
    """(가) 양보 중 새 경로를 채택하면 양보 상태를 지움."""
    w = _world()
    c = w.core
    r = c.robots['pinky1']
    r.yield_to, r.yield_from = 'pinky2', 'A2'
    r.yield_until = c.now + 30.0
    assert c._start_move(r, 'B1', 'NORMAL')
    assert r.route and r.mode == 'NORMAL'
    assert r.yield_to == '' and r.yield_from == ''


def test_t24_wait_needs_real_yield():
    """(가) 다시 시작할 목적지(pending_goal) 없이 남은 yield_to 로는
    T-24 대기(정체 처리 건너뜀)를 하지 않음."""
    w = _world()
    c = w.core
    o, r = c.robots['pinky1'], c.robots['pinky2']
    assert c._start_move(o, 'B1', 'NORMAL')
    assert c._start_move(r, 'A1', 'NORMAL')
    o.yield_to, o.pending_goal = 'pinky2', None      # 남은(낡은) 양보 상태
    r.wait_since = c.now - 10.0
    before = c.m['replans']
    c._resolve_stall(r, 'pinky1')
    assert c.m['replans'] == before + 1              # 기다리지 않고 처리


# [수정 2026-12-05] (나) 되돌림으로 test_optimistic_table_holds_robot_
# waiting_to_restart 삭제(pending_goal 로봇은 다시 5초 점유, T-87)


def test_optimistic_table_moving_robot_still_five_seconds():
    """낙관 예약표에서 움직이는 로봇은 지금 잡은 노드만 5초."""
    w = _world()
    c = w.core
    o = c.robots['pinky1']
    assert c._start_move(o, 'B1', 'NORMAL')
    tb = c._table(c.robots['pinky2'], optimistic=True)
    assert _held_until(tb.itineraries, o.node) == c.now + 5.0


def test_hold_estimate_offline_and_suspended():
    """(다) 끊긴 로봇, 경로 없는 보류 임무 로봇은 비킬 때까지(INF)."""
    w = _world()
    c = w.core
    o = c.robots['pinky1']
    t = Task('S9001', 'SERVE', table_id=1, menu='FRIED')
    t.state = 'IN_PROGRESS'
    o.task = t
    assert c._hold_estimate(o) == 4.0
    o.online = False
    assert c._hold_estimate(o) == INF
    o.online = True
    t.state = 'SUSPENDED'
    assert c._hold_estimate(o) == INF
