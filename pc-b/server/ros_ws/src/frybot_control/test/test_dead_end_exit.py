"""막다른 곳 진입 구역 맞물림(작업 지시 28 10.7, 실행 13) 재현 시험.

[수정 2026-12-05] 작업 지시 28 10.7 신규. 퇴식구 D1_STOP 에서 나온 로봇이
D1_IN 에 서고, D1_IN 의 두 출구 A1·B1 에 D1_STOP 을 기다리는 임무 로봇이
한 대씩 서 있으면 셋 다 움직이지 못했다(수정 전 300 초 동안 도착 0).
수정 뒤에는 기다리던 임무 로봇이 구역 밖으로 물러났다가 임무를 그대로
들고 다시 들어간다. ROS 없이 실행된다.
"""
import pytest

from frybot_control.fleet_core import Task
from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel

V07 = 'test_map_v07'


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


def _jam(carrying: bool = False):
    """실행 13 의 맞물림 직전 상태를 만들고 300 초 돌린다.

    Args:
        carrying: 기다리는 임무 로봇이 음식을 실었다고 볼지.

    Returns:
        (모의, 임무 dict, D1_STOP 에 처음 닿은 시각 dict).
    """
    w = MockFleet(['pinky1', 'pinky2', 'pinky3'], TimeModel('ideal', 0.08),
                  dt=0.1, pv_base=0, scheduler='min_cost_eta_rh',
                  planner='sipp')
    w.place('pinky1', 'B1')
    w.place('pinky2', 'D1_STOP')
    w.place('pinky3', 'A1')
    for _ in range(5):
        w.step()
    c = w.core
    tasks = {}
    for rid, tid in (('pinky1', 'C9001'), ('pinky3', 'C9002')):
        t = Task(tid, 'COLLECT', table_id=1, state='IN_PROGRESS',
                 robot_id=rid, start_node='D1_STOP', carrying=carrying,
                 phases=[('move', 'D1_STOP', 'NORMAL'),
                         ('arm', 'RETURN_DISHES', 3.0)])
        tasks[rid] = t
        c.robots[rid].task = t
        c._start_move(c.robots[rid], 'D1_STOP', 'NORMAL')
    c._return_home(c.robots['pinky2'], 'C9000')
    t0, seen = c.now, {}
    while c.now - t0 < 300 and len(seen) < 3:
        w.step()
        for rid in ('pinky1', 'pinky3'):
            if rid not in seen and c.robots[rid].node == 'D1_STOP':
                seen[rid] = c.now - t0
                assert c.robots[rid].task is tasks[rid]   # 임무를 그대로 듦
        if 'pinky2' not in seen and c.robots['pinky2'].node == 'H2':
            seen['pinky2'] = c.now - t0
    return w, tasks, seen


def test_dead_end_exit_unblocks_all_three():
    """나갈 길 없는 로봇을 위해 임무 로봇이 물러났다가 다시 들어감."""
    w, tasks, seen = _jam()
    assert set(seen) == {'pinky1', 'pinky2', 'pinky3'}
    assert any(e['event'] == 'YIELD_DEAD_END' for e in w.events)
    for t in tasks.values():
        assert t.state in ('IN_PROGRESS', 'DONE')    # 보류·취소 없음


def test_dead_end_backoff_clears_exit_path():
    """물러난 임무 로봇이 나가는 로봇의 홈 길에 서지 않음(실행 25).

    한 칸(B2)만 물러나면 나가는 로봇이 그 앞에서 다시 비켜 들어가 둘이
    50초마다 번갈아 비켰다.
    """
    w = MockFleet(['pinky1', 'pinky2', 'pinky3'], TimeModel('ideal', 0.08),
                  dt=0.1, pv_base=0, scheduler='min_cost_eta_rh',
                  planner='sipp')
    w.place('pinky1', 'D1_STOP')
    w.place('pinky2', 'B1')
    w.place('pinky3', 'H3')
    for _ in range(5):
        w.step()
    c = w.core
    t = Task('C9001', 'COLLECT', table_id=1, state='IN_PROGRESS',
             robot_id='pinky2', start_node='D1_STOP',
             phases=[('move', 'D1_STOP', 'NORMAL'),
                     ('arm', 'RETURN_DISHES', 3.0)])
    c.robots['pinky2'].task = t
    c._start_move(c.robots['pinky2'], 'D1_STOP', 'NORMAL')
    c._return_home(c.robots['pinky1'], 'C9000')
    t0, seen = c.now, set()
    while c.now - t0 < 200 and len(seen) < 2:
        w.step()
        if c.robots['pinky2'].node == 'D1_STOP':
            seen.add('pinky2')
        if c.robots['pinky1'].node == 'H1':
            seen.add('pinky1')
    assert seen == {'pinky1', 'pinky2'}
    assert sum(e['event'] == 'YIELD_DEAD_END' for e in w.events) <= 2


def test_dead_end_exit_carrying_robot_also_steps_back():
    """음식을 실은 임무 로봇도 이 경우에는 물러남(YIELD_SKIP 과 다름)."""
    w, tasks, seen = _jam(carrying=True)
    assert set(seen) == {'pinky1', 'pinky2', 'pinky3'}
    backed = {e['robot_id'] for e in w.events
              if e['event'] == 'YIELD_DEAD_END'}
    assert backed & {'pinky1', 'pinky3'}
