"""세 대 시나리오의 순서와 자동 정지 판단(가짜 값).

[수정 2026-12-16] 작업 지시 67: 신규.
  python3 -m pytest scripts/tests
"""
import math
import pathlib
import sys
import types

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import body_gap  # noqa: E402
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
    # [수정 2026-12-17] 작업 지시 74: 온도 상한 표시(0x8)는 알림만
    (84.9, 0xE0000, False), (85.0, 0xE0000, True), (60.0, 0xE0004, True),
    (60.0, 0xE0008, False), (60.0, 0xE0002, True), (60.0, 0xF0001, False),
    (60.0, 0xE000A, True), (60.0, 0xE000C, True), (60.0, 0xE0009, False),
    (85.0, 0xE0008, True), (84.9, 0xE0008, False)])
def test_heat_and_throttling(temp, bits, stops):
    """85 ℃ 이상, 주파수 제한, 스로틀만 정지. 나머지는 알림만."""
    m = _safety()
    m.probe(100.1, 'pinky2', dict(temp=temp, throttled=bits, hub_age=0.1))
    stop, hold, warn = m.check(100.5)
    assert bool(stop) == stops and not hold
    assert len(warn) == bool(bits & 1) + bool(bits & 8)


# [수정 2026-12-17] 작업 지시 74: 신규
@pytest.mark.parametrize(('bits', 'stops', 'warns'), [
    (0x20000, True, False), (0x40000, True, False), (0x80000, False, True),
    (0xA0000, True, True), (0xC0000, True, True), (0xE0000, True, True)])
def test_history_that_appears_while_running(bits, stops, warns):
    """시작 뒤 새로 생긴 이력: 온도 상한만이면 알림, 나머지는 정지."""
    m = fs.SafetyMonitor(ROBOTS[:1], fs.SafetyLimits(), True)
    m.status(100.0, 'pinky1', 1.7, 0.0, 0.0, 'IDLE')
    m.probe(100.0, 'pinky1', dict(temp=60.0, throttled=0))
    m.probe(100.1, 'pinky1', dict(temp=60.0, throttled=bits))
    stop, hold, warn = m.check(100.2)
    assert (bool(stop), bool(hold), bool(warn)) == (stops, False, warns)


def test_run_06_of_1216_goes_on_with_one_notice():
    """12-16 06번(0x80000, 81.8 ℃)은 멈추지 않고 로봇마다 한 번만 알린다."""
    m, texts = _safety(), set()
    m.base.clear()  # 그날은 이력 없이 시작함
    for r in ROBOTS:
        m.probe(100.0, r, dict(temp=78.0, throttled=0))
    # (시각, 로봇, 온도): runs/20261216_06_resume_pinky123/probe.jsonl
    for t, r, temp in ((179.5, 'pinky2', 81.802), (189.6, 'pinky2', 80.341),
                       (199.7, 'pinky3', 81.315)):
        for k in ROBOTS:
            m.status(t, k, 1.7, 0.24 * ROBOTS.index(k), 0.0, 'IDLE')
            m.probe(t, k, dict(temp=78.0, throttled=0))
        m.probe(t, r, dict(temp=temp, throttled=0x80000))
        stop, hold, warn = m.check(t)
        assert not stop and not hold
        texts |= {w.rsplit(' ', 1)[0] for w in warn}  # fleet_run 과 같게
    assert len(texts) == 2
    assert {r: (h['t'], h['temp']) for r, h in m.heat_first.items()} == {
        'pinky2': (179.5, 81.802), 'pinky3': (199.7, 81.315)}


def test_throttling_between_two_readings():
    """두 번 읽는 사이에 있었던 속도 제한도 정지한다."""
    m = _safety()
    m.probe(100.0, 'pinky2', dict(temp=60.0, throttled=0xE0000))
    m.base['pinky2'] = 0
    assert m.check(100.5)[0]


def test_lost_status():
    """상태 보고가 5초 넘게 끊기면 정지, 2초면 알림."""
    # [수정 2026-12-16] 작업 지시 67: 2초는 알림만, 5초에 정지(사용자 결정)
    m = _safety()
    assert m.check(101.9) == ([], [], [])
    stop, _, warn = m.check(102.1)
    assert not stop and len(warn) == 3
    assert not m.check(104.9)[0]
    assert len(m.check(105.1)[0]) == 3


# [수정 2026-12-17] 작업 지시 70: 중심 거리 14 cm 시험을 몸체 간격 시험으로
BACK = math.pi


# [수정 2026-12-22] 작업 지시 96: 뒤끝 0.113 -> 0.108(앞뒤 17.0, 뒤끼리 21.6)
@pytest.mark.parametrize(('touch', 'a', 'b', 'along'), [
    (0.114, 0.0, 0.0, 'y'),      # 나란히
    (0.170, 0.0, 0.0, 'x'),      # 앞뒤로
    (0.216, BACK, 0.0, 'x'),     # 뒤끼리(왼쪽은 -x, 오른쪽은 +x 를 봄)
    (0.124, 0.0, BACK, 'x')])    # 앞끼리
def test_touching_distance_depends_on_heading(touch, a, b, along):
    """닿는 중심 거리는 방향에 따라 다르고, 그보다 가까우면 음수이다."""
    for extra in (0.0, 0.02, -0.02):
        d = touch + extra
        other = (d, 0.0, b) if along == 'x' else (0.0, d, b)
        assert body_gap.gap((0.0, 0.0, a), other) == pytest.approx(
            extra, abs=1e-9)
        assert body_gap.gap(other, (0.0, 0.0, a)) == pytest.approx(
            extra, abs=1e-9)


def test_gap_of_a_slanted_robot():
    """비스듬히 선 로봇은 뒤쪽 모서리가 가장 가깝다."""
    # [수정 2026-12-22] 작업 지시 96: 뒤끝 0.113 -> 0.108(몸체 17 cm)
    corner = (0.108 + 0.057) * math.cos(math.pi / 4)
    got = body_gap.gap((0.0, 0.0, 0.0), (0.25, 0.0, math.pi / 4))
    assert got == pytest.approx(0.25 - 0.062 - corner, abs=1e-9)


@pytest.mark.parametrize('yaw', [None, math.nan])
def test_unknown_heading_counts_as_the_nearest_one(yaw):
    """방향을 모르면 어느 방향일 때보다도 가깝게 본다."""
    known = [body_gap.gap((0.0, 0.0, 0.0), (0.0, 0.24, math.radians(k)))
             for k in range(0, 360, 5)]
    a, b = (0.0, 0.0, 0.0), (0.0, 0.24, yaw)
    assert body_gap.gap(a, b) == body_gap.gap(b, a)
    assert min(known) - 0.005 < body_gap.gap(a, b) <= min(known)
    assert body_gap.gap((0.0, 0.0, yaw), b) < body_gap.gap(a, b)
    assert body_gap.gap(a, (0.0, 0.0, yaw)) < 0


def test_body_is_the_nav2_footprint(tmp_path):
    """몸체는 Nav2 설정에서 읽고, 지역·전역이 다르면 오류를 낸다."""
    xs, ys = zip(*body_gap.body(), strict=True)
    # [수정 2026-12-22] 작업 지시 96: 뒤끝 0.113 -> 0.108(몸체 17 cm)
    assert (min(xs), max(xs)) == (-0.108, 0.062)
    assert (min(ys), max(ys)) == (-0.057, 0.057)
    other = tmp_path / 'nav2.yaml'
    other.write_text(body_gap.NAV2.read_text().replace('-0.108', '-0.1', 2))
    with pytest.raises(ValueError, match='footprint'):
        body_gap.body(other)


def _near(m, gap):
    """H1 의 pinky1 옆에 pinky2 를 나란히, 몸체 간격 gap 으로 세운다."""
    m.status(100.4, 'pinky2', 1.681, 0.114 + gap, 0.0, 'MOVING')
    return m.check(100.5)


@pytest.mark.parametrize(('gap', 'stops', 'warns'), [
    (0.031, 0, 0), (0.03, 0, 0), (0.029, 0, 1), (0.01, 0, 1),
    (0.009, 1, 1), (-0.02, 1, 1)])
def test_gap_limits(gap, stops, warns):
    """몸체 간격 3 cm 미만은 경고, 1 cm 미만은 정지."""
    stop, hold, warn = _near(_safety(), gap)
    assert (len(stop), len(warn)) == (stops, warns) and not hold


def test_gap_warning_does_not_repeat():
    """붙어 있는 동안은 한 번만 경고하고, 벌어졌다 다시 붙으면 또 낸다."""
    m = _safety()
    assert len(_near(m, 0.02)[2]) == 1
    for gap in (0.02, 0.028, 0.032, 0.025):  # 3 cm 근처에서 흔들림
        assert not _near(m, gap)[2]
    assert not _near(m, 0.05)[2]
    assert '2번째' in _near(m, 0.02)[2][0]


def test_heading_decides_at_the_same_distance():
    """중심 20 cm 는 나란히면 괜찮고 뒤끼리면 정지한다."""
    m = _safety()
    m.status(100.4, 'pinky2', 1.681, 0.2, 0.0, 'MOVING')
    assert m.check(100.5) == ([], [], [])
    m.status(100.4, 'pinky1', 1.681, 0.0, -math.pi / 2, 'MOVING')
    m.status(100.4, 'pinky2', 1.681, 0.2, math.pi / 2, 'MOVING')
    # [수정 2026-12-22] 작업 지시 96: 뒤끼리 21.6 cm 에 닿으므로 -2.6 -> -1.6
    assert '-1.6 cm' in m.check(100.5)[0][0]


def test_result_keeps_the_smallest_gap():
    """결과에 최소 간격의 로봇·노드·방향이 남고 통과 기준이 된다."""
    use = fs.Usage()
    for t, y in ((1.0, 0.3), (2.0, 0.2), (3.0, 0.4)):
        use.distance(t, dict(a=(0.0, 0.0, -math.pi / 2), b=(0.0, y, 0.0)),
                     dict(a='A5', b='C3'))
    r = fs.report(fs.Scenario(fs.ScenarioConfig()), fs.OverlapCounter(), use)
    assert r['min_gap'] == pytest.approx(0.2 - 0.108 - 0.057)
    pair = r['min_gap_pair']
    assert (pair['t'], pair['nodes'], pair['yaw_deg']) == (
        2.0, ['A5', 'C3'], [-90, 0])
    assert r['min_distance'] == 0.2
    assert not any('몸체 간격' in b for b in fs.passed(r))
    assert any('몸체 간격' in b for b in fs.passed(dict(r, min_gap=0.009)))
    assert any('몸체 간격' in b for b in fs.passed(dict(r, min_gap=None)))
    assert "['A5', 'C3']" in fs.markdown(r)
    del r['min_gap'], r['min_gap_pair']  # 12-16 기록도 다시 만들 수 있음
    assert '몸체 사이 최소 간격: None' in fs.markdown(r)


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


# [수정 2026-12-17] 작업 지시 73: v08 추가
@pytest.mark.parametrize('name', ['v07', 'v08'])
def test_fast_mock_finishes_without_suspension(monkeypatch, name):
    """짧은 빠른 모의: 도킹이 실패해도 멈추거나 보류되지 않는다."""
    config = fs.load_config(fs.CONFIG.with_name(f'fleet_scenario_{name}.yaml'))
    monkeypatch.setenv('FRYBOT_MAP_ID', config['map_id'])
    config['scenario'].duration = 240.0
    result = fs.run_mock(config, 1, dock=60.0, dock_fail=0.3)
    assert result['result'] == 'DONE' and not result['suspended']
    assert result['map_id'] == f'test_map_{name}'
    assert result['dock']['dock'] >= 3
    # [수정 2026-12-17] 작업 지시 70: 중심 거리 -> 몸체 간격
    assert result['min_gap'] >= fs.SafetyLimits.gap_stop


# [수정 2026-12-17] 작업 지시 73 후속: 신규
@pytest.mark.parametrize(('spot', 'counts'), [
    ('N1', 1), ('N2', 1), ('D1_IN', 1), ('A1', 0)])
def test_waiting_for_the_counter_is_a_counter_overlap(spot, counts):
    """한 대가 조리대에 있고 다른 대가 N1·N2 에서 기다리면 겹침이다."""
    robot = dict(task_type='SERVE', blocked_by='', route=[])
    overlap = fs.OverlapCounter()
    for t in (0.0, 1.0, 2.0):
        overlap.update(t, [dict(robot, id='pinky1', node='D1_STOP'),
                           dict(robot, id='pinky2', node=spot)])
    assert overlap.count['counter'] == counts
    assert overlap.seconds['counter'] == 2.0 * counts


# [수정 2026-12-17] 작업 지시 73: 신규
def test_v08_config_differs_from_v07_only_in_the_map():
    """기본 설정은 v08 이고, 지도 말고는 v07 설정과 같다."""
    new = fs.load_config()
    old = fs.load_config(fs.CONFIG.with_name('fleet_scenario_v07.yaml'))
    assert (new.pop('map_id'), old.pop('map_id')) == (
        'test_map_v08', 'test_map_v07')
    assert new == old


def test_robots_waiting_at_home_pass_the_pose_check_on_v08():
    """시작 자세 확인: 홈에서 벽을 보면 통과, 돌아 서거나 벗어나면 걸림."""
    run = pytest.importorskip('fleet_run')
    graph = run.Graph('test_map_v08')
    home = {r: (*graph.pos(graph.home_of(r)), graph.home_yaw(r), 0.0)
            for r in ROBOTS}
    watch = types.SimpleNamespace(
        robots=ROBOTS, safety=types.SimpleNamespace(pos=dict(home)))
    assert run.check_poses(watch, graph, False) == []
    x, y, yaw, t = home['pinky2']
    watch.safety.pos['pinky2'] = (x, y, yaw + math.pi, t)
    assert len(run.check_poses(watch, graph, False)) == 1
    watch.safety.pos['pinky2'] = (x - 0.20, y, yaw, t)
    assert len(run.check_poses(watch, graph, False)) == 1


# [수정 2026-12-17] IMU 는 늘 켬(사용자 결정)
def test_real_launch_keeps_the_imu_on():
    """실기기 런치 인자에 imu:=true 만 있다."""
    run = pytest.importorskip('fleet_run')
    words = run.real_launch(dict(map_id='test_map_v07'), ['pinky1'],
                            'robots.yaml', 'x')
    assert [w for w in words if w.startswith('imu:=')] == ['imu:=true']
