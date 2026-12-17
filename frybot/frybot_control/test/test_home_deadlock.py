"""막다른 홈 앞 맞물림과 잘못된 실패 시계(T-135).

[수정 2026-12-17] 작업 지시 72: 신규. 고치기 전에 보류되거나 1500초까지
끝나지 않던 이동 대본의 씨앗을 그대로 다시 돌린다.
"""
import pytest

from frybot_control import offline_bench
from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel


@pytest.mark.parametrize(('name', 'seed'), [
    ('test_map_v07', 55), ('test_map_v07', 279), ('test_map_v08', 21),
    ('test_map_v08', 55), ('test_map_v08', 113), ('test_map_v08', 190),
    ('test_map_v08', 201), ('test_map_v08', 273), ('test_map_v08', 79)])
def test_moves_that_used_to_jam_now_finish(name, seed, monkeypatch):
    """보류도 끝없는 기다림도 없이 끝난다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', name)
    row, _ = offline_bench.run_moves('min_cost_eta_rh', 'ccbs', seed=seed,
                                     robots=3)
    assert row['finished'] and not row['suspended']


@pytest.mark.parametrize('name', ['test_map_v07', 'test_map_v08'])
@pytest.mark.parametrize('home', ['H1', 'H2', 'H3'])
def test_robot_in_another_home_is_let_out(name, home, monkeypatch):
    """다른 로봇이 선 홈 앞까지 온 로봇이 물러나 길을 내준다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', name)
    w = MockFleet(['pinky1', 'pinky2'], TimeModel('ideal', 0.08), dt=0.1,
                  pv_base=0, scheduler='min_cost_eta_rh', planner='ccbs')
    front = w.core.graph.adj[home][0][0]
    w.place('pinky1', home)
    w.place('pinky2', front)
    w.core.auto_home = False
    w.step()
    ok, why = w.core.command('MOVE_TO_VERTEX', 'pinky2', home)
    assert ok, why
    task = w.core.robots['pinky2'].task
    while w.t < 200.0 and (task is None or task.state != 'DONE'):
        w.step()
        task = task or w.core.robots['pinky2'].task
    assert task is not None and task.state == 'DONE', task
    assert not w.suspended


def test_plan_from_another_robot_restarts_the_failure_clock(monkeypatch):
    """함께 계획으로 경로를 받아도 실패 시계를 지운다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v08')
    w = MockFleet(['pinky1'], TimeModel('ideal', 0.08), dt=0.1, pv_base=0,
                  scheduler='min_cost_eta_rh', planner='ccbs')
    r = w.core.robots['pinky1']
    r.plan_fail = ['A5', -100.0, False]
    steps = w.core.planner.plan(
        w.core.graph, w.core._request(r, 'A5', 'NORMAL'), w.core._table(r))
    w.core._adopt(r, steps, 'A5', 'NORMAL')
    assert r.plan_fail is None
