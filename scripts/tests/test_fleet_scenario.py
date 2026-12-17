"""세 대 시나리오의 순서와 자동 정지 판단(가짜 값).

[수정 2026-12-16] 작업 지시 67: 신규.
  python3 -m pytest scripts/tests
"""
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import fleet_scenario as fs  # noqa: E402

ROBOTS = ['pinky1', 'pinky2', 'pinky3']


def _safety(probes=True):
    """모두 정상인 세 대."""
    m = fs.SafetyMonitor(ROBOTS, fs.SafetyLimits(), probes)
    for i, r in enumerate(ROBOTS):
        m.status(100.0, r, 1.681, 0.2375 * i, 0.0, 'IDLE')
        m.probe(100.0, r, dict(temp=60.0, throttled=0xE0000, hub_age=0.1))
    return m


def test_normal_values_do_nothing():
    """정상 값과, 켜기 전에 있었던 속도 제한 기록으로는 서지 않는다."""
    assert _safety().check(100.5) == ([], [], [])


@pytest.mark.parametrize(('temp', 'bits', 'stops'), [
    (84.9, 0xE0000, False), (85.0, 0xE0000, True), (60.0, 0xE0004, True),
    (60.0, 0xE0008, True), (60.0, 0xE0002, True), (60.0, 0xF0001, False)])
def test_heat_and_throttling(temp, bits, stops):
    """85 ℃ 이상이거나 지금 속도 제한이면 정지, 전압 낮음은 알림만."""
    m = _safety()
    m.probe(100.1, 'pinky2', dict(temp=temp, throttled=bits, hub_age=0.1))
    stop, hold, warn = m.check(100.5)
    assert bool(stop) == stops and not hold
    assert bool(warn) == bool(bits & 1)


def test_throttling_between_two_readings():
    """두 번 읽는 사이에 있었던 속도 제한도 정지한다."""
    m = _safety()
    m.probe(100.0, 'pinky2', dict(temp=60.0, throttled=0xE0000))
    m.base['pinky2'] = 0
    assert m.check(100.5)[0]


def test_lost_status_and_distance():
    """상태 보고가 5초 넘게 끊기거나 14 cm 보다 가까우면 정지."""
    # [수정 2026-12-16] 작업 지시 67: 2초는 알림만, 5초에 정지(사용자 결정)
    m = _safety()
    assert m.check(101.9) == ([], [], [])
    stop, _, warn = m.check(102.1)
    assert not stop and len(warn) == 3
    assert not m.check(104.9)[0]
    assert len(m.check(105.1)[0]) == 3
    m.status(100.4, 'pinky2', 1.681, 0.141, 0.0, 'MOVING')
    assert not m.check(100.5)[0]
    m.status(100.4, 'pinky2', 1.681, 0.139, 0.0, 'MOVING')
    assert '13.9 cm' in m.check(100.5)[0][0]


def test_unknown_heat_or_place_only_holds():
    """온도나 위치를 모르면 새 임무만 멈춘다. 시뮬은 온도를 보지 않는다."""
    m = _safety()
    m.probe(100.0, 'pinky1', dict(temp=None, throttled=0))
    m.status(100.0, 'pinky3', 0.0, 0.0, 0.0, 'NOT_LOCALIZED')
    stop, hold, _ = m.check(100.5)
    assert not stop and len(hold) == 2
    quiet = fs.SafetyMonitor(ROBOTS, fs.SafetyLimits(), False)
    for i, r in enumerate(ROBOTS):
        quiet.status(100.0, r, i, 0.0, 0.0, 'IDLE')
    assert quiet.check(100.5) == ([], [], [])


def _snap(tasks):
    return dict(tasks=tasks, robots=[
        dict(id=r, at_home=True, task='') for r in ROBOTS])


def test_each_table_is_guided_then_served_then_collected():
    """같은 테이블은 안내 → 서빙 → 회수 순서이고 시간이 되면 홈으로 간다."""
    config = fs.ScenarioConfig(duration=60.0, submit_gap=0.0, meal_sec=1.0)
    plan, rows, order, t = fs.Scenario(config), [], {}, 0.0
    home = 0
    while plan.phase != 'DONE':
        assert t < 100.0
        # 낸 지 3초 된 임무는 끝남
        for row in rows:
            if t - row['t'] >= 3.0:
                row['state'] = 'DONE'
        todo = plan.step(t, _snap(rows))
        assert len(plan.open) <= config.max_tasks
        if todo and todo[0] == 'submit':
            rows.append(dict(id=f'X{len(rows)}', type=todo[1], robot='pinky1',
                             state='IN_PROGRESS', reason='', t=t))
            plan.submitted(t, todo[1], todo[2], rows[-1]['id'])
            order.setdefault(todo[2], []).append(todo[1])
        home += bool(todo and todo[0] == 'home')
        t += 0.5
    assert home == 1 and len(order) >= 4
    for kinds in order.values():
        assert kinds == [fs.TYPES[i % 3] for i in range(len(kinds))]


def test_suspended_task_stops_new_tasks():
    """임무가 보류되면 새 임무를 내지 않고 이유를 남긴다."""
    plan = fs.Scenario(fs.ScenarioConfig(submit_gap=0.0))
    kind, table = plan.step(0.0, _snap([]))[1:]
    plan.submitted(0.0, kind, table, 'G1')
    row = dict(id='G1', type='GUIDE', robot='pinky1', state='SUSPENDED',
               reason='MARKER_DOCK_FAILED')
    assert plan.step(1.0, _snap([row])) is None
    assert 'MARKER_DOCK_FAILED' in plan.hold_why
    row['state'] = 'DONE'  # 사람이 다시 시작시켜 끝남
    assert plan.step(2.0, _snap([row])) == ('home',)
    assert plan.suspended == {'G1'}


def test_dock_check_stops_when_a_dock_fails():
    """한 대씩 점검은 도킹이 실패하면 다음 로봇으로 가지 않는다."""
    plan = fs.DockCheck(fs.ScenarioConfig(), ['pinky1', 'pinky2'])
    robot = dict(id='pinky1', node='H1', at_home=True, task='', route=[])
    snap = dict(tasks=[], robots=[robot])
    assert plan.step(0.0, snap) == ('move', 'pinky1', 'D1_STOP')
    robot.update(node='D1_STOP', at_home=False)
    plan.docked['pinky1'] = 'DONE gap 13.6'
    assert plan.step(10.0, snap) == ('home_one', 'pinky1')
    robot.update(node='H1', at_home=True)
    plan.docked['pinky1'] = 'FAIL 마커를 찾지 못함'
    assert plan.step(20.0, snap) is None
    assert '마커를 찾지 못함' in plan.hold_why and plan.phase == 'RUN'


def test_fast_mock_finishes_without_suspension(monkeypatch):
    """짧은 빠른 모의: 도킹이 실패해도 멈추거나 보류되지 않는다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v07')
    config = fs.load_config()
    config['scenario'].duration = 240.0
    result = fs.run_mock(config, 1, dock=60.0, dock_fail=0.3)
    assert result['result'] == 'DONE' and not result['suspended']
    assert result['min_distance'] >= fs.SafetyLimits.min_distance
