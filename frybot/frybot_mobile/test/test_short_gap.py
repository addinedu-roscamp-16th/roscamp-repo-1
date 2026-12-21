"""짧은 끊김에 후진·도킹을 포기하지 않는지(작업 지시 84, T-143~T-146).

[수정 2026-12-17] 신규. 실제 _md_back_out·_navigate·_marker_dock·_tf_pose 를
돌리고 바퀴, 라이다, 도킹 프로그램, TF 만 대역이다.
"""
import math
import threading
import time
import types

import pytest
from frybot_mobile import mobile_controller as mcm
from rclpy.clock import ClockType
from rclpy.time import Time
from test_charger_dock import B4, B5, H1, _robot, _wp
from test_dock_fms_loss import _Rig, until
from test_dock_route_guard import _run
from test_rear_stop import _Back
from tf2_ros import LookupException


# ---------------------------------------------------------------- T-143 후진
class _Gap(_Back):
    """gaps 의 (시작, 끝) 동안 관제 또는 위치가 끊기는 후진."""

    def __init__(self, monkeypatch, gaps, loc=False, **kw) -> None:
        self.gaps, self.trace = gaps, []
        super().__init__(monkeypatch, kw.pop('rear', lambda t, x: 0.5), **kw)
        c = self.c
        c._stop = lambda: self.sent.append(0.0)
        c.get_logger = lambda: types.SimpleNamespace(
            info=print, warn=print, error=print)
        if loc:
            c._loc_lost = self.lost
        else:
            c._fms_alive = lambda: not self.lost()

    def lost(self) -> bool:
        """지금 끊겨 있는지."""
        return any(a <= self.t < b for a, b in self.gaps)

    def sleep(self, s: float) -> None:
        """명령과 상태를 남기고 시계를 넘긴다."""
        self.trace.append((self.t, self.sent[-1], self.c.nav_state))
        super().sleep(s)


@pytest.mark.parametrize('loc', [False, True])
def test_short_gap_waits_and_goes_on(monkeypatch, loc):
    """1.8초 끊기면 서서 기다렸다 앞 노드까지 마저 나온다."""
    w = _Gap(monkeypatch, [(1.0, 2.8)], loc=loc)
    assert w.run() == '' and w.c.x <= 0.01
    during = [v for t, v, _ in w.trace if 1.06 <= t < 2.8]
    assert during and set(during) == {0.0}
    state = 'WAIT_LOC' if loc else 'WAIT_FMS'
    assert {s for t, _, s in w.trace if 1.06 <= t < 2.75} == {state}
    assert w.trace[-2][2] == 'MOVING'


def test_waiting_has_a_limit(monkeypatch):
    """돌아오지 않으면 30초 뒤 지금처럼 BACK_OUT_FAILED."""
    w = _Gap(monkeypatch, [(1.0, 1e9)])
    assert w.run() == 'BACK_OUT_FAILED'
    assert 30.9 < w.t < 31.3 and w.sent[-1] == 0.0


def test_limit_is_the_sum_of_the_gaps(monkeypatch):
    """나눠서 끊겨도 기다린 시간을 더해 30초까지만 기다린다."""
    w = _Gap(monkeypatch, [(0.5, 16.5), (17.0, 1e9)])
    assert w.run() == 'BACK_OUT_FAILED' and 30.9 < w.t < 31.5


def test_waiting_is_not_counted_as_driving(monkeypatch):
    """28초 기다리고 5초 움직여도 30초 제한에 걸리지 않는다."""
    w = _Gap(monkeypatch, [(1.0, 29.0)], rear=lambda t, x: 0.15)
    assert w.run() == '' and w.t > 33.0


@pytest.mark.parametrize('end', ['estop', 'cancel', 'preempt', 'restart'])
def test_stop_reasons_end_the_wait_at_once(monkeypatch, end):
    """기다리는 중 비상 정지·취소·선점·관제 재시작이면 바로 STOPPED."""
    w = _Gap(monkeypatch, [(1.0, 1e9)])
    old = w.sleep

    def sleep(s):
        old(s)
        if w.t >= 2.0:
            w.c.estop = end == 'estop'
            w.gh.is_cancel_requested = end == 'cancel'
            w.c.cur = object() if end == 'preempt' else w.gh
            w.c.void = w.gh if end == 'restart' else None

    mcm.time.sleep = sleep
    assert w.run() == 'STOPPED' and w.t < 2.2


def test_old_scan_is_not_used_after_the_wait(monkeypatch):
    """돌아온 뒤 새 스캔이 오기 전에는 움직이지 않는다."""
    w = _Gap(monkeypatch, [(1.0, 1.5)],
             rear=lambda t, x: None if 1.2 < t < 3.0 else 0.5)
    assert w.run() == ''
    assert {v for t, v, _ in w.trace if 1.06 <= t < 2.95} == {0.0}


def test_something_came_behind_during_the_wait(monkeypatch):
    """기다리는 사이 뒤에 무엇이 오면 움직이지 않고 REAR_BLOCKED."""
    w = _Gap(monkeypatch, [(1.0, 3.0)],
             rear=lambda t, x: 0.11 if t > 2.0 else 0.5)
    assert w.run() == 'REAR_BLOCKED'
    assert {v for t, v, _ in w.trace if t >= 1.06} == {0.0}


def test_frozen_position_is_not_an_arrival(monkeypatch):
    """위치가 굳은 채 노드 위로 보여도 돌아온 뒤에 도착으로 본다."""
    w = _Gap(monkeypatch, [(0.0, 2.0)], loc=True, x=0.005)
    assert w.run() == '' and w.t >= 2.0


# [수정 2026-12-17] T-143 후속: 도착 판정보다 자리를 먼저 봄
@pytest.mark.parametrize(('x', 'y', 'why'), [
    (0.0, 0.40, 'BACK_OUT_FAILED'), (0.0, -0.40, 'BACK_OUT_FAILED'),
    (-0.60, 0.0, 'BACK_OUT_FAILED'), (0.0, 0.09, 'BACK_OUT_FAILED'),
    (-0.06, 0.0, 'BACK_OUT_FAILED'), (-0.04, 0.0, ''), (0.0, 0.07, '')])
def test_moved_by_hand_during_the_wait(monkeypatch, x, y, why):
    """끊긴 동안 옆이나 노드 너머로 옮겨진 로봇은 도착이 아니다."""
    w = _Gap(monkeypatch, [(1.0, 5.0)], loc=True)
    tick = mcm.time.sleep

    def sleep(sec):
        tick(sec)
        if 2.0 < w.t < 2.1:
            w.c.x, w.c.y = x, y

    mcm.time.sleep = sleep
    assert w.run() == why
    assert w.sent[-1] == 0.0


def test_turned_by_hand_during_the_wait(monkeypatch):
    """기다리는 동안 크게 돌려졌으면 이어 가지 않는다."""
    w = _Gap(monkeypatch, [(1.0, 2.0)])
    old = w.sleep

    def sleep(s):
        old(s)
        w.c.yaw = 0.5 if w.t > 1.5 else 0.0

    mcm.time.sleep = sleep
    assert w.run() == 'BACK_OUT_FAILED'


# ---------------------------------------------------------- T-144 이어서 후진
@pytest.fixture
def v07(monkeypatch):
    """지도 v07, 기다림 없음."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v07')
    monkeypatch.setattr(mcm.rclpy, 'ok', lambda *a, **k: True)
    monkeypatch.setattr(mcm.time, 'sleep', lambda s: None)


@pytest.mark.parametrize('mode', ['NORMAL', 'YIELD', 'GUIDE'])
@pytest.mark.parametrize('deg', [0, 14, -14])
def test_retry_backs_out_the_rest(v07, mode, deg):
    """B5 까지 7 cm 남기고 벽을 보고 있으면 돌지 않고 후진한다."""
    c, _ = _robot(at=_wp('', B5.x + 0.07, B5.y), yaw=math.radians(deg))
    res, gh = _run(c, [B5], mode)
    assert gh.end == 'succeed' and res.reached_index == 0
    assert [k for k in c.calls if k[0] != 'stop'] == [('back_out', 'B5')]
    assert c.yaw == math.radians(deg) and c.node_id == 'B5'


def test_route_goes_on_from_the_front_node(v07):
    """앞 노드 다음 구간은 전처럼 간다."""
    c, _ = _robot(at=_wp('', B5.x + 0.07, B5.y), yaw=0.0)
    res, _ = _run(c, [B5, B4])
    assert res.reached_index == 1
    assert [k[0] for k in c.calls if k[0] != 'stop'] == ['back_out', 'nav2']


@pytest.mark.parametrize(('dx', 'dy', 'deg'), [
    (0.07, 0.0, 16), (0.07, 0.0, 180),  # 벽을 보지 않음
    (0.07, 0.06, 0),                    # 선에서 6 cm 옆
    (-0.07, 0.0, 0),                    # 앞 노드를 지나 매장 쪽
    (0.40, 0.0, 0)])                    # 충전소보다 먼 곳
def test_elsewhere_still_uses_nav2(v07, dx, dy, deg):
    """조건에 맞지 않으면 전처럼 Nav2 로 간다."""
    c, _ = _robot(at=_wp('', B5.x + dx, B5.y + dy), yaw=math.radians(deg))
    _run(c, [B5])
    assert [k[0] for k in c.calls if k[0] != 'stop'] == ['nav2']


def test_front_node_of_no_charger_uses_nav2(v07):
    """충전소 앞 노드가 아니거나 마커 도킹을 껐으면 그대로다."""
    c, _ = _robot(at=_wp('', B4.x + 0.07, B4.y), yaw=0.0)
    _run(c, [B4])
    assert not [k for k in c.calls if k[0] == 'back_out']
    c, _ = _robot(at=_wp('', B5.x + 0.07, B5.y), yaw=0.0)
    c.md_on = False
    _run(c, [B5])
    assert not [k for k in c.calls if k[0] == 'back_out']


def test_failed_back_out_gives_the_route_back(v07):
    """마저 나오다 실패하면 Nav2 로 돌지 않고 사유를 돌려준다."""
    c, _ = _robot(at=_wp('', H1.x, H1.y), yaw=0.0)
    c._md_back_out = lambda gh, node, dt: 'REAR_BLOCKED'
    res, gh = _run(c, [B5])
    assert (gh.end, res.reason, res.reached_index) == (
        'abort', 'REAR_BLOCKED', -1)
    assert not [k for k in c.calls if k[0] == 'nav2']


# --------------------------------------------------------- T-145 SETTLE 지켜봄
@pytest.fixture
def rig(monkeypatch):
    """관제 신호가 살아 있고 odom 이 계속 오는 도킹."""
    monkeypatch.setattr(mcm.rclpy, 'ok', lambda: True)
    r = _Rig()
    r.odom = True
    real = r.prog.repeat

    def repeat():
        if r.odom:
            r.ctl.odom_t = time.monotonic()
        real()

    r.prog.repeat = repeat
    yield r
    r.close()


def _lose_loc(r, lost=True):
    r.ctl._loc_lost = lambda: lost


def _stops(r):
    return [w for _, w in r.prog.got].count('stop')


def test_settle_survives_a_short_location_gap(rig):
    """충전소 SETTLE 중 0.5초 끊김에는 stop 없이 끝까지 간다."""
    rig.dock(5, phase='SETTLE')
    _lose_loc(rig)
    time.sleep(0.5)
    assert _stops(rig) == 0
    _lose_loc(rig, lost=False)
    time.sleep(0.1)
    rig.prog.say('DONE gap=3.0')
    assert rig.result() == 'OK' and rig.prog.words() == ['dock 5']


def test_settle_can_finish_during_the_gap(rig):
    """끊긴 동안 끝난 도킹도 성공이다."""
    rig.dock(5, phase='SETTLE')
    _lose_loc(rig)
    time.sleep(0.2)
    rig.prog.say('DONE gap=3.0')
    assert rig.result() == 'OK' and _stops(rig) == 0


def test_settle_watch_ends_after_two_seconds(rig):
    """2초가 넘으면 지금처럼 stop 을 보내고 실패로 끝난다."""
    rig.dock(5, phase='SETTLE')
    _lose_loc(rig)
    at = time.monotonic()
    until(lambda: _stops(rig))
    assert 1.9 < time.monotonic() - at < 2.3
    _lose_loc(rig, lost=False)
    assert rig.result() == 'MARKER_DOCK_FAILED' and rig.ctl.md_cut


def test_settle_stops_at_once_without_odom(rig):
    """odom 도 끊기면 지켜보지 않고 바로 세운다."""
    rig.dock(5, phase='SETTLE')
    rig.odom = False
    time.sleep(mcm.MD_SETTLE_ODOM + 0.05)
    _lose_loc(rig)
    until(lambda: _stops(rig), 0.3)


def test_odom_dying_during_the_watch_stops(rig):
    """지켜보는 중 odom 이 끊기면 0.3초 뒤 세운다."""
    rig.dock(5, phase='SETTLE')
    _lose_loc(rig)
    time.sleep(0.2)
    assert _stops(rig) == 0
    rig.odom = False
    until(lambda: _stops(rig), 0.6)


def test_fms_loss_during_the_watch_stops(rig):
    """지켜보는 중 관제까지 끊기면 바로 세운다."""
    rig.dock(5, phase='SETTLE')
    _lose_loc(rig)
    time.sleep(0.1)
    rig.beating = False
    until(lambda: _stops(rig), 0.6)


def test_cancel_during_the_watch_stops(rig):
    """지켜보는 중 취소(비상 정지와 같은 확인)면 바로 세운다."""
    rig.dock(5, phase='SETTLE')
    _lose_loc(rig)
    time.sleep(0.1)
    rig.gh.is_cancel_requested = True
    assert rig.result() == 'STOPPED' and _stops(rig) == 1


@pytest.mark.parametrize(('mid', 'phase'), [
    (29, 'SETTLE'), (29, 'FLIP 180도'), (5, 'FINAL'),
    (5, 'APPROACH marker=5')])
def test_other_phases_stop_at_once(rig, mid, phase):
    """조리대와 충전소의 다른 단계는 전처럼 바로 세운다(T-131)."""
    rig.dock(mid, phase=phase)
    _lose_loc(rig)
    until(lambda: _stops(rig), 0.3)


# ---------------------------------------------------------- T-146 위치 오류 로그
class _Tf:
    """TF 버퍼 대역. ages 는 (기준, 대상) -> 나이(초), 없으면 예외."""

    def __init__(self, ages) -> None:
        self.ages = ages

    def lookup_transform(self, parent, child, _when):
        """나이에 맞는 시각의 변환."""
        if (parent, child) not in self.ages:
            raise LookupException(child)
        stamp = Time(nanoseconds=int(
            (100.0 - self.ages[parent, child]) * 1e9)).to_msg()
        zero = types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
        return types.SimpleNamespace(
            header=types.SimpleNamespace(stamp=stamp),
            transform=types.SimpleNamespace(translation=zero, rotation=zero))


def test_location_error_is_logged_only_on_change():
    """켜질 때와 꺼질 때 한 줄씩, 어느 변환이 늦은지도 남긴다."""
    c = mcm.MobileController.__new__(mcm.MobileController)
    lines = []
    log = types.SimpleNamespace(warn=lines.append, info=lines.append)
    c.get_logger = lambda: log
    now = Time(nanoseconds=int(100e9), clock_type=ClockType.ROS_TIME)
    c.get_clock = lambda: types.SimpleNamespace(now=lambda: now)
    c.rid, c.base_frame, c.tf_stale = 'pinky1', 'base_footprint', 1.0
    c.pose_source, c.have_truth, c.tf_ok = 'tf', False, False
    good = {('map', 'base_footprint'): 0.05, ('map', 'odom'): -0.5,
            ('odom', 'base_footprint'): 0.05}
    c.tf_buf = _Tf(good)
    for _ in range(3):
        c._tf_pose()
    assert lines == [] and not c._loc_lost()
    c.odom_t = time.monotonic() - 1.2
    c.tf_buf = _Tf({**good, ('map', 'base_footprint'): 1.3,
                    ('odom', 'base_footprint'): 1.3})
    for _ in range(3):
        c._tf_pose()
    assert len(lines) == 1 and c._loc_lost()
    for part in ('켜짐(오래된 변환)', 'map->odom -0.50초', 'odom->base 1.30초',
                 '수신 1.2'):
        assert part in lines[0]
    c.tf_buf = _Tf(good)
    for _ in range(3):
        c._tf_pose()
    assert len(lines) == 2 and '꺼짐' in lines[1]
    c.tf_buf = _Tf({('odom', 'base_footprint'): 0.05})
    for _ in range(3):
        c._tf_pose()
    assert len(lines) == 3 and '켜짐(LookupException)' in lines[2]
    assert 'map->odom LookupException' in lines[2]


# [수정 2026-12-17] T-146 후속: 겹쳐 도는 20 Hz 타이머
@pytest.mark.parametrize('why', ['', 'LookupException'])
def test_location_note_from_two_timers_at_once(why):
    """동시에 불러도 예외가 없고 한 줄만 남는다."""
    c = mcm.MobileController.__new__(mcm.MobileController)
    lines, errors, gate = [], [], threading.Barrier(6)
    c.get_logger = lambda: types.SimpleNamespace(
        warn=lines.append, info=lines.append)
    c.rid, c.tf_stale, c.base_frame = 'pinky1', 1.0, 'base_footprint'
    c.loc_bad_t = None if why else time.monotonic()
    c.odom_t = time.monotonic()

    def age(_parent, _child):
        time.sleep(0.03)        # 로그를 만드는 동안 다른 타이머가 들어옴
        return '0'

    c._tf_age = age

    def call():
        gate.wait()
        try:
            c._note_loc(why)
        except TypeError as error:
            errors.append(error)

    threads = [threading.Thread(target=call) for _ in range(6)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert errors == [] and len(lines) == 1
    assert (c.loc_bad_t is not None) == bool(why)
