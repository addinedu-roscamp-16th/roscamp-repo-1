"""경로 실행(_navigate)의 도킹 구간 처리 시험(작업 지시 30, R05-01·R05-18).

[수정 2026-12-05] 작업 지시 30 신규: 도크로 끝나는 한 노드 경로(['D1_STOP'])
는 도킹 분기(tgt > 0)를 타지 못하고 일반 Nav2 구간으로 도크에 들어갔다.
로봇은 그런 경로를 서서 돌려주어야(DOCK_NO_ENTRY) 하고, 이미 도크에 선
경우(같은 노드 재정렬)는 예전처럼 둔다. 도킹 실패(dock_fail) 처리도 본다.
ROS 실행기·Nav2·도킹 서버 없이 MobileController 를 __new__ 로 만든다.
"""
import types

import pytest

from frybot_control.layout import Graph
from frybot_mobile import mobile_controller as mcm

# test_map_v07: D1_IN(0.124, 0.2015) -> D1_STOP(0.014, 0.2015), 후진 도크
D1_IN = types.SimpleNamespace(node_id='D1_IN', x=0.124, y=0.2015)
D1_STOP = types.SimpleNamespace(node_id='D1_STOP', x=0.014, y=0.2015)


class _Log:
    """get_logger() 대역."""

    def __init__(self) -> None:
        self.lines = []

    def warn(self, msg):
        self.lines.append(msg)

    info = error = warn


class _GH:
    """NavigateRoute 목표 핸들 대역."""

    def __init__(self, route, mode='NORMAL', pv=5) -> None:
        self.request = types.SimpleNamespace(
            route=route, plan_version=pv, mode=mode, task_id='S0001',
            visit_id=0)
        self.is_cancel_requested = False
        self.end = None

    def abort(self):
        self.end = 'abort'

    def succeed(self):
        self.end = 'succeed'

    def canceled(self):
        self.end = 'canceled'


@pytest.fixture(autouse=True)
def _no_ros(monkeypatch: pytest.MonkeyPatch) -> None:
    """rclpy.ok() 는 참, 주기 대기는 건너뜀."""
    monkeypatch.setattr(mcm.rclpy, 'ok', lambda *a, **k: True)
    monkeypatch.setattr(mcm.time, 'sleep', lambda s: None)


def _ctrl(x: float, dock_fail: str = ''):
    """_navigate 에 필요한 것만 채운 제어기(로봇은 +x 를 봄, y = 0.2015).

    Args:
        x: 로봇 x(m).
        dock_fail: 도킹 구간 대역이 남길 실패 사유(비우면 도착).

    Returns:
        (제어기, 로그 대역).
    """
    c = mcm.MobileController.__new__(mcm.MobileController)
    log = _Log()
    c.get_logger = lambda: log
    c.rid, c.drive, c.measured_map = 'pinky1', 'nav2', True
    c.x, c.y, c.yaw = x, 0.2015, 0.0
    c.grants, c.dead_ends, c.dead_end_settle = {5: 99}, {'D1_STOP'}, 0.05
    c.docks = {(0.014, round(0.2015, 3)): dict(
        name='D1_STOP', kind='pose', x=0.014, y=0.2015, yaw=0.0)}
    c.dock_backwards, c.dock_arrive_tol, c.dock_fail = True, 0.04, ''
    c.arm_link, c.arm_state, c.arm_posture = False, 'IDLE', 'REST'
    c.estop, c.void, c.nav_state, c.drive_error = False, None, '', False
    c.n2, c.locz, c.home_node, c.yield_reverse = {'state': ''}, None, 'H1', True
    c.speed, c.guide_speed, c.guide_reverse = 0.08, 0.05, True
    # [수정 2026-12-10] 팀 1210 마커 도킹(_navigate 가 md_on 을 읽음): 기본 꺼짐
    c.md_on = False
    # [수정 2026-12-17] 작업 지시 72: 조리대 대기 줄이 없는 지도
    c.md_in, c.queue_spots, c.faced_gh = '', {}, None
    c.chargers = set()  # [수정 2026-12-17] T-133
    # [수정 2026-12-21] 작업 지시 93: 입구에서 돌지 않는 지도
    c.greet_yaw, c.greet_node = None, 'B5'
    # [수정 2026-12-21] 작업 지시 94: 옆 홈 판단용 로드맵
    c.road = Graph('test_map_v07')
    c.calls = []
    c._rear_blocked = lambda: False
    c.pub_cmd = types.SimpleNamespace(publish=lambda m: None)

    def step(x, y, rev, dt, speed):
        c.calls.append(('step', round(x, 3), rev))
        c.x, c.y = x, y
        return True
    c._step_toward = step
    c._stop = lambda: c.calls.append(('stop',))
    c._fb = lambda gh, pv, reached, state: None
    c._loc_lost = lambda: False
    c._fms_alive = lambda: True
    c._progress_watch = lambda watch, tgt: (watch, False)
    c._set_speed_limit = lambda v: None

    def nav2(key, x, y, rev):
        c.calls.append(('nav2', key[1], round(x, 3)))
        c.x, c.y = x, y
        return True

    def dock(key, d, reverse, dt, prev):
        c.calls.append(('dock', key[1], d['name'], round(prev.x, 3), reverse))
        if dock_fail:
            c.dock_fail = dock_fail
            return False
        c.x, c.y = d['x'], d['y']
        return True
    c._nav2_segment, c._dock_segment = nav2, dock
    return c, log


def _run(c, route, mode='NORMAL'):
    """경로 하나를 실행하고 (결과, 핸들)을 돌려준다."""
    gh = _GH(route, mode)
    c.cur = gh
    return c._navigate(gh), gh


def test_one_node_dock_route_short_of_the_dock_is_refused():
    """도크 6 cm 앞에서 ['D1_STOP'] -> 움직이지 않고 DOCK_NO_ENTRY."""
    c, log = _ctrl(0.074)
    res, gh = _run(c, [D1_STOP])
    assert gh.end == 'abort' and not res.success
    assert res.reason == 'DOCK_NO_ENTRY' and res.reached_index == -1
    assert not [k for k in c.calls if k[0] in ('nav2', 'dock')]
    assert ('stop',) in c.calls
    assert any('DOCK_NO_ENTRY' in s for s in log.lines)


@pytest.mark.parametrize('mode', ['NORMAL', 'YIELD', 'GUIDE'])
def test_one_node_dock_route_is_refused_in_every_mode(mode):
    """비켜 서기·안내 경로여도 도크 한 노드 경로로는 들어가지 않음."""
    c, _ = _ctrl(0.234)
    res, gh = _run(c, [D1_STOP], mode)
    assert gh.end == 'abort' and res.reason == 'DOCK_NO_ENTRY'
    assert not [k for k in c.calls if k[0] in ('nav2', 'dock')]


def test_one_node_dock_route_on_the_dock_succeeds_at_once():
    """이미 도크(1.2 cm 안)에 서 있으면 예전처럼 바로 성공."""
    c, _ = _ctrl(0.020)
    res, gh = _run(c, [D1_STOP])
    assert gh.end == 'succeed' and res.success and res.reason == 'OK'
    assert not [k for k in c.calls if k[0] in ('nav2', 'dock')]


def test_one_node_dock_route_within_tol_keeps_the_old_settle():
    """도크 3 cm 앞(허용 거리 안)은 예전처럼 같은 노드로 다시 맞춤."""
    c, _ = _ctrl(0.044)
    res, gh = _run(c, [D1_STOP])
    assert gh.end == 'succeed' and res.success
    assert ('nav2', 0, 0.014) in c.calls


def test_entry_then_dock_route_uses_the_docking_branch():
    """['D1_IN', 'D1_STOP']: 진입 노드로 간 뒤 마지막 구간은 _dock_segment."""
    c, _ = _ctrl(0.074)
    res, gh = _run(c, [D1_IN, D1_STOP])
    assert gh.end == 'succeed' and res.success
    assert c.calls[0] == ('nav2', 0, 0.124)
    assert ('dock', 1, 'D1_STOP', 0.124, True) in c.calls
    assert not [k for k in c.calls if k[0] == 'nav2' and k[1] == 1]


def test_dock_fail_stops_and_gives_the_route_back():
    """도킹 구간이 dock_fail 을 남기면 정지·abort·그 사유, 표시는 비움."""
    c, _ = _ctrl(0.124, dock_fail='DOCK_BLOCKED')
    res, gh = _run(c, [D1_IN, D1_STOP])
    assert gh.end == 'abort' and not res.success
    assert res.reason == 'DOCK_BLOCKED' and res.reached_index == 0
    assert c.calls[-1] == ('stop',) and c.dock_fail == ''
    assert c.nav_state == 'IDLE'


def test_one_node_route_to_a_plain_node_is_unchanged():
    """도크가 아닌 한 노드 경로(['D1_IN'])는 예전처럼 일반 구간."""
    c, _ = _ctrl(0.234)
    res, gh = _run(c, [D1_IN])
    assert gh.end == 'succeed' and ('nav2', 0, 0.124) in c.calls
