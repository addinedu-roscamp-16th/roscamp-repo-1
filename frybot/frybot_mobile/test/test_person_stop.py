"""안내가 아닌 임무의 사람 감속·정지(작업 지시 76, T-137).

[수정 2026-12-17] 신규. 실제 _navigate 를 가짜 시계로 돌린다. 로봇은 +x 로
가고, 추적 값은 5 Hz, 앞 거리는 10 Hz 로 들어온다. Nav2 는 속도 제한대로
움직이는 대역이다.
"""
import math
import types

import pytest

from frybot_interfaces.msg import GuestTrack
from frybot_mobile import mobile_controller as mcm

NOSE = 0.062          # 몸 중심에서 앞끝
OVERHANG = 0.079      # 라이다에서 앞끝


def _node(name: str, x: float) -> types.SimpleNamespace:
    return types.SimpleNamespace(node_id=name, x=x, y=0.0)


class _GH:
    """NavigateRoute 목표 핸들 대역."""

    def __init__(self, route, mode='NORMAL', pv=1) -> None:
        self.request = types.SimpleNamespace(
            route=route, plan_version=pv, mode=mode, task_id='S0001',
            visit_id=7 if mode == 'GUIDE' else 0)
        self.is_cancel_requested = False

    def abort(self) -> None:
        pass

    succeed = canceled = abort


class _World:
    """가짜 시계, 사람, 장애물, 로봇.

    Attributes:
        see: 시각(초) -> 카메라에 보이면 True, 안 보이면 False, None 은 값이
            오지 않음.
        wall: 시각(초) -> 장애물의 x(m), None 은 스캔이 끊김.
        rows: (시각, x, 상태, 속도 제한) 기록.
    """

    def __init__(self, monkeypatch, see, wall, drive='nav2', **kw) -> None:
        self.t, self.see, self.wall = 0.0, see, wall
        self.rows, self.limits, self.events = [], [], []
        clock = types.SimpleNamespace(
            time=lambda: 1000.0 + self.t, monotonic=lambda: 50.0 + self.t,
            sleep=self.sleep)
        monkeypatch.setattr(mcm, 'time', clock)
        monkeypatch.setattr(mcm.rclpy, 'ok', lambda *a, **k: True)
        c = self.c = mcm.MobileController.__new__(mcm.MobileController)
        self.log = []
        say = self.log.append
        logger = types.SimpleNamespace(info=say, warn=say, error=say)
        c.get_logger = lambda: logger
        c.rid, c.drive, c.measured_map = 'pinky1', drive, True
        c.x, c.y, c.yaw, c.odom = 0.0, 0.0, 0.0, (0.0, 0.0, 0.0)
        c.grants, c.dead_ends, c.dead_end_settle = {1: 99}, set(), 0.05
        c.docks, c.dock_backwards, c.dock_fail = {}, True, ''
        c.arm_link, c.arm_state, c.arm_posture = False, 'IDLE', 'REST'
        c.estop, c.void, c.nav_state, c.drive_error = False, None, '', False
        c.n2, c.locz, c.home_node = {'state': ''}, None, 'H1'
        c.yield_reverse, c.speed, c.guide_speed = True, 0.08, 0.05
        c.guide_reverse, c.md_on, c.md_in = True, False, ''
        c.queue_spots, c.faced_gh, c.chargers = {}, None, set()
        # [수정 2026-12-21] 작업 지시 94: 옆 홈 판단용(홈 없는 지도)
        c.road = types.SimpleNamespace(home_behind=lambda *a: '',
                                       turn_via=lambda *a: None)
        c.no_progress_sec, c.no_progress_dist = 20.0, 0.03
        c.no_progress_yaw, c.nav2_retries, c.guest_timeout = 0.2, 2, 20.0
        c.follow_check, c.follow_dist, c.resume_dist = True, 0.3, 0.22
        # [수정 2026-12-23] 작업 지시 97: guest_track_stale 기본값 1.5 -> 3.0
        c.track, c.track_stale, c.track_required = None, 3.0, False
        c.track_warned = False
        c.front = None
        c.front_t = c.front_wanted = c.front_since = 0.0
        c.front_overhang, c.person_stop = OVERHANG, True
        c.person_slow_d, c.person_stop_d = 0.30, 0.10
        c.person_go_d, c.person_clear_d = 0.13, 0.35
        c.person_speed, c.person_lost, c.person_limit = 0.04, 1.0, 30.0
        c.person_t = c.person_seen = None
        c.person_mode, c.person_warned = '', False
        c.person_at = c.person_since = 0.0
        # [수정 2026-12-17] 작업 지시 81: 로봇·벽을 모르는 상태(모두 사람)
        c.known = c.known_since = None
        for k, v in kw.items():
            setattr(c, k, v)
        c._limit = None
        c._fms_alive, c._loc_lost = (lambda: True), (lambda: False)
        c._rear_blocked = lambda: False
        c._fb = lambda *a: None
        c.pub_cmd = types.SimpleNamespace(publish=lambda m: None)
        c._stop = lambda: self.events.append('stop')
        c._blocked_backoff = lambda rev, gh: self.events.append('backoff')
        c._set_speed_limit = self.limit
        c._nav2_segment = self.nav2
        self.last_msg = self.last_scan = -1.0

    def limit(self, v) -> None:
        """속도 제한을 기억한다."""
        if v != self.c._limit:
            self.c._limit = v
            self.limits.append(v)

    def nav2(self, key, tx, ty, reverse=False) -> bool:
        """속도 제한대로 목표까지 똑바로 가는 Nav2 대역."""
        self.c.n2['try_fk'] = key
        c = self.c
        step = (c._limit or c.speed) * 0.05
        d = math.hypot(tx - c.x, ty - c.y)
        if d <= step:
            c.x, c.y = tx, ty
            return True
        c.x += (tx - c.x) / d * step
        c.y += (ty - c.y) / d * step
        c.odom = (c.x, c.y, c.yaw)
        return False

    def feed(self) -> None:
        """지금 시각의 추적 값과 스캔을 넣는다."""
        c = self.c
        if self.t - self.last_msg >= 0.2 - 1e-9:
            self.last_msg, seen = self.t, self.see(self.t)
            if seen is not None:
                c._guest_track(GuestTrack(robot_id='pinky1', visit_id=0,
                                          visible=seen, distance=0.5))
        if self.t - self.last_scan >= 0.1 - 1e-9:
            self.last_scan, x = self.t, self.wall(self.t)
            if x is not None and mcm.time.monotonic() <= c.front_wanted:
                c.front = x - c.x - NOSE + OVERHANG
                c.front_t = mcm.time.monotonic()

    def sleep(self, s: float) -> None:
        """시계를 넘기고 기록한다."""
        self.rows.append((self.t, self.c.x, self.c.nav_state, self.c._limit))
        self.t += s
        assert self.t < 200.0, '경로가 끝나지 않음'
        self.feed()

    def run(self, route=None, mode='NORMAL') -> str:
        """경로를 돌려 결과 사유를 준다."""
        gh = _GH(route or [_node('A1', 0.0), _node('A2', 1.0)], mode)
        self.c.cur = gh
        self.feed()
        return self.c._run_route(gh).reason

    def stopped(self) -> list:
        """사람 때문에 서 있던 기록."""
        return [r for r in self.rows if r[2] == 'FRONT_BLOCKED']


def _gap(row, wall: float) -> float:
    """기록 한 줄에서 앞끝부터 장애물까지."""
    return wall - row[1] - NOSE


def yes(t: float) -> bool:
    """늘 보임."""
    return True


def no(t: float) -> bool:
    """늘 안 보임."""
    return False


def none(t: float) -> None:
    """값이 오지 않음."""


def far(t: float) -> float:
    """늘 트임."""
    return 9.0


def at(x: float, until: float = math.inf):
    """시각 until 까지 x 에 있는 장애물."""
    return lambda t: x if t < until else 9.0


def test_slows_then_stops_and_goes_again(monkeypatch):
    """30 cm 에서 감속, 10 cm 에서 정지, 비키면 감속으로 출발해 끝까지 감."""
    w = _World(monkeypatch, yes, at(0.6, until=20.0))
    assert w.run() == 'OK'
    slow = next(r for r in w.rows if r[3] == 0.04)
    assert 0.28 <= _gap(slow, 0.6) <= 0.30
    stop = w.stopped()
    assert 0.09 <= _gap(stop[0], 0.6) <= 0.10
    assert stop[-1][1] == stop[0][1]                   # 서 있는 동안 안 움직임
    assert 19.9 <= stop[-1][0] <= 20.3
    assert w.limits == [0.04, None]                    # 35 cm 넘게 트여 풀림
    assert [m.split('사람 정지 ')[1][:2] for m in w.log] == ['시작', '풀림']


@pytest.mark.parametrize(('see', 'wall'), [
    (yes, far), (no, at(0.6, until=20.0)), (none, at(0.6, until=20.0))])
def test_needs_both_person_and_distance(monkeypatch, see, wall):
    """사람만, 라이다만, 추적 끊김이면 감속도 정지도 없다."""
    w = _World(monkeypatch, see, wall)
    assert w.run() == 'OK'
    assert w.limits == [] and w.stopped() == []


def test_switched_off_ignores_everything(monkeypatch):
    """기본(꺼짐)이면 사람이 앞에 있어도 예전과 같고 라이다도 켜지 않는다."""
    w = _World(monkeypatch, yes, at(0.6), person_stop=False)
    assert w.run() == 'OK'
    assert w.limits == [] and w.stopped() == []
    assert w.c.front_wanted == 0.0 and w.c.person_t is None


@pytest.mark.parametrize(('mode', 'kw'), [
    ('GUIDE', {'follow_check': False}),
    ('YIELD', {}),
    ('NORMAL', {'dead_ends': {'A1'}, '_front_clear': lambda: True}),
    ('NORMAL', {'docks': {(1.0, 0.0): {}}})])
def test_other_driving_is_left_alone(monkeypatch, mode, kw):
    """안내, 비켜 서기, 막다른 곳 출구, 도킹 구간에서는 판정하지 않는다."""
    w = _World(monkeypatch, yes, at(0.2), **kw)
    w.c._step_toward = lambda x, y, rev, dt, v=None: w.nav2(0, x, y)
    w.c._dock_segment = lambda key, *a: w.nav2(key, 1.0, 0.0)
    assert w.run(mode=mode) == 'OK'
    assert w.stopped() == [] and 0.04 not in w.limits


def test_reverse_segment_is_left_alone(monkeypatch):
    """대피 자리로 후진하는 구간은 빼고, 다시 나오는 전진은 본다."""
    w = _World(monkeypatch, yes, at(0.2))
    w.c.yaw = math.pi                   # 뒤가 +x
    w.c._step_toward = lambda x, y, rev, dt, v=None: w.nav2(0, x, y)
    seen = []
    w.c._person_step = lambda aligned: seen.append(w.c.reached) or ''
    route = [_node('A1', 0.0), _node('C2', 0.3), _node('A1', 0.0)]
    assert w.run(route) == 'OK'
    assert set(seen) == {1}


@pytest.mark.parametrize(('gap', 'mode'), [
    (0.301, ''), (0.299, 'SLOW'), (0.101, 'SLOW'), (0.099, 'STOP')])
def test_enter_limits(monkeypatch, gap, mode):
    """감속 30 cm, 정지 10 cm 경계."""
    w = _World(monkeypatch, yes, far)
    w.c._front_dist = lambda: gap + OVERHANG
    w.feed()
    w.c._person_step(True)
    assert w.c._person_step(True) == mode


@pytest.mark.parametrize(('start', 'gap', 'mode'), [
    ('STOP', 0.129, 'STOP'), ('STOP', 0.131, 'SLOW'),
    ('SLOW', 0.349, 'SLOW'), ('SLOW', 0.351, '')])
def test_leave_limits(monkeypatch, start, gap, mode):
    """정지는 13 cm, 감속은 35 cm 를 넘어야 풀린다."""
    w = _World(monkeypatch, yes, far)
    w.c._front_dist = lambda: gap + OVERHANG
    w.feed()
    w.c.person_mode, w.c.person_at = start, mcm.time.monotonic()
    assert w.c._person_step(True) == mode


def test_missed_frames_do_not_release(monkeypatch):
    """1초 안의 깜빡임으로는 다시 출발하지 않는다."""
    w = _World(monkeypatch, lambda t: t % 1.0 < 0.2, at(0.6, until=20.0))
    assert w.run() == 'OK'
    assert len({r[1] for r in w.stopped()}) == 1
    assert w.stopped()[-1][0] >= 19.9


def test_person_gone_resumes_slowly_then_normal(monkeypatch):
    """1초 넘게 안 보이면 감속으로 1초 가고 원래 속도로 돌아간다."""
    w = _World(monkeypatch, lambda t: t < 20.0, at(0.6))
    assert w.run() == 'OK'                # 라이다 정지는 Nav2 몫이라 지나감
    go = w.stopped()[-1][0]
    assert 20.7 <= go <= 21.1
    slow = [r[0] for r in w.rows if r[0] > go and r[3] == 0.04]
    assert 0.9 <= slow[-1] - go <= 1.2
    assert w.limits[-1] is None


def test_tracking_lost_while_stopped(monkeypatch):
    """서 있는 동안 추적이 끊기면 다시 가고 로그를 한 번 남긴다."""
    w = _World(monkeypatch, lambda t: True if t < 20.0 else None, at(0.6))
    assert w.run() == 'OK'
    assert 20.7 <= w.stopped()[-1][0] <= 21.1
    assert sum('추적 값' in m for m in w.log) == 1


def test_scan_lost_keeps_the_stop(monkeypatch):
    """서 있는 동안 스캔이 끊기면 그대로 서 있는다."""
    w = _World(monkeypatch, yes,
               lambda t: 0.6 if t < 12.0 else None if t < 18.0 else 9.0)
    assert w.run() == 'OK'
    assert w.stopped()[-1][0] >= 17.9


def test_turning_does_not_start_a_stop(monkeypatch):
    """구간 방향을 보지 않을 때(제자리 회전)는 새로 서지 않는다."""
    w = _World(monkeypatch, yes, far)
    w.c._front_dist = lambda: 0.05 + OVERHANG
    w.feed()
    assert w.c._person_step(False) == 'SLOW'
    assert w.c._person_step(True) == 'STOP'
    assert w.c._person_step(False) == 'STOP'


def test_thirty_seconds_gives_the_route_back(monkeypatch):
    """30초 서면 무진행(20초)보다 먼저 걸리지 않고 NAV2_FAILED 로 끝난다."""
    w = _World(monkeypatch, yes, at(0.6))
    assert w.run() == 'NAV2_FAILED'
    stop = w.stopped()
    assert 30.0 <= w.t - stop[0][0] <= 30.2
    assert w.events[-1] == 'backoff' and w.c.drive_error
    assert w.limits[-1] is None                       # 감속이 풀림
    assert w.c.n2['try_fk'] is None


def test_new_route_keeps_the_stop_time(monkeypatch):
    """서 있는 동안 경로가 바뀌어도 30초를 처음부터 세지 않는다."""
    w = _World(monkeypatch, yes, at(0.6))
    old = _GH([_node('A1', 0.0), _node('A2', 1.0)])
    new = _GH([_node('A1', 0.0), _node('A2', 1.0)], pv=2)
    w.c.cur, w.c.grants = old, {1: 99, 2: 99}
    inner = w.sleep

    def sleep(s):
        inner(s)
        if w.t > 25.0:
            w.c.cur = new

    mcm.time.sleep = sleep
    w.feed()
    assert w.c._run_route(old).reason == 'PREEMPTED'
    assert w.c._limit is None
    t0 = w.stopped()[0][0]
    assert w.c._run_route(new).reason == 'NAV2_FAILED'
    assert 30.0 <= w.t - t0 <= 30.3


def test_cancel_releases_the_limit(monkeypatch):
    """감속 중 취소되면 속도 제한이 풀린다."""
    w = _World(monkeypatch, yes, at(0.6))
    gh = _GH([_node('A1', 0.0), _node('A2', 1.0)])
    w.c.cur, inner = gh, w.sleep

    def sleep(s):
        inner(s)
        gh.is_cancel_requested = w.c._limit == 0.04

    mcm.time.sleep = sleep
    w.feed()
    assert w.c._run_route(gh).reason == 'CANCELED'
    assert w.limits == [0.04, None]


def test_guest_tracking_is_not_mixed(monkeypatch):
    """visit_id 0 은 동행 확인 값을 덮지 않고, 안내 값은 이 기능을 쉬게 함."""
    w = _World(monkeypatch, none, far)
    c = w.c
    c._guest_track(GuestTrack(robot_id='pinky1', visit_id=7, visible=True,
                              distance=0.1))
    c._guest_track(GuestTrack(robot_id='pinky1', visit_id=0, visible=False,
                              distance=9.0))
    assert c.track[0] == 7 and not c._guest_away(7, 0.3)
    c._guest_track(GuestTrack(robot_id='pinky2', visit_id=0, visible=True))
    assert c.person_seen is None
    c._guest_track(GuestTrack(robot_id='pinky1', visit_id=7, visible=True))
    assert not c._person_seen_now(mcm.time.monotonic())
    assert not any('추적 값' in m for m in w.log)      # 안내 중은 끊김이 아님
