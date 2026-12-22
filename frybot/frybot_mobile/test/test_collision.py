"""외부 충돌 판정과 로봇 안의 잠금(작업 지시 82, T-140).

[수정 2026-12-17] 신규. 판정 표, 짧은 충격, 관제 끊김, 잠금이 풀리는 조건.
[수정 2026-12-17] 작업 지시 85(T-149): 세기 구분에 맞춰 시험 충격을 8 에서
12 m/s^2(강함, 회전 1 rad/s)로 올리고, 판정이 창 끝(0.5초)에 남는 것으로 고침.
"""
import math
import pathlib
import threading
import types

import pytest

from frybot_interfaces.msg import FleetHeartbeat
from frybot_mobile import collision as co
from frybot_mobile import known_front as kf
from frybot_mobile import mobile_controller as mcm

SHAPE = kf.footprint(str(
    pathlib.Path(__file__).parents[1] / 'config/nav2_store.yaml'))
G = (0.0, 0.0, 9.8)


def _scan(x: float | None = None, y: float = 0.0) -> types.SimpleNamespace:
    """몸 중심 기준 (x, y)에 점 하나가 있는 스캔(없으면 빈 스캔)."""
    r = [math.inf] * 360
    if x is not None:
        dx = x - kf.LIDAR_X
        a = math.degrees(math.atan2(y, dx) - math.pi) % 360
        r[round(a) % 360] = math.hypot(dx, y)
    return types.SimpleNamespace(ranges=r, angle_min=0.0,
                                 angle_increment=math.radians(1))


class _Run:
    """30 Hz 가속도와 10 Hz 스캔을 넣는 시계."""

    def __init__(self, mode: str = 'stop', **kw) -> None:
        self.g = co.CollisionGuard(mode, SHAPE, **kw)
        self.t, self.n, self.scan, self.out = 0.0, 0, _scan(), []

    def go(self, sec: float, acc=G, held: bool = False,
           spin: float = 0.0) -> None:
        """SEC 초 동안 같은 가속도를 넣는다."""
        for _ in range(round(sec * 30)):
            self.t += 1 / 30
            self.n += 1
            if self.n % 3 == 0:
                self.g.on_scan(self.scan, self.t)
            self.g.on_imu(acc, self.t, 1000.0 + self.t, held, spin)
            hit = self.g.step(self.t)
            if hit:
                self.out.append((round(self.t, 2), hit.text()))

    def hit(self, off=(-12.0, 0.0, 0.0), held: bool = False,
            spin: float = 1.0) -> None:
        """한 표본짜리 충격(33 ms)."""
        self.go(1 / 30, tuple(a + b for a, b in zip(G, off, strict=True)),
                held, spin)


# [수정 2026-12-22] 작업 지시 96: 뒤끝 0.113 -> 0.108(몸체 17 cm)
@pytest.mark.parametrize('where', [
    (0.062 + 0.04, 0.0), (-0.108 - 0.04, 0.0), (0.0, 0.057 + 0.04),
    (0.0, -0.057 - 0.04)])
def test_impact_with_something_near_is_a_collision(where):
    """충격 + 사방 어디든 5 cm 안의 물체: 바로 잠그고 충돌."""
    r = _Run()
    r.scan = _scan(*where)
    r.go(1.0)
    r.hit()
    assert r.g.locked and r.out == []            # 기다리지 않고 섬
    r.go(0.6)
    assert r.out[0][1].split(':')[0] == 'COLLISION'
    assert r.out[0][1].split(':')[4] == '4.0'
    assert 0.49 <= r.out[0][0] - r.g.hit.at <= 0.57


@pytest.mark.parametrize('scan', [_scan(), _scan(0.062 + 0.06)])
def test_impact_alone_needs_a_check(scan):
    """충격만: 바로 잠그고, 0.5초 본 뒤 확인 필요."""
    r = _Run()
    r.scan = scan
    r.go(1.0)
    r.hit()
    assert r.g.locked and r.out == []
    r.go(0.6)
    assert r.out[0][1].startswith('COLLISION_CHECK:')
    assert r.out[0][1].endswith(':-:none')
    assert 0.49 <= r.out[0][0] - r.g.hit.at <= 0.57


def test_object_seen_just_after_counts():
    """충격 0.3초 뒤 스캔에 나타난 물체도 부딪힌 것으로 본다."""
    r = _Run()
    r.go(1.0)
    r.hit()
    r.go(0.2)
    r.scan = _scan(0.08, 0.0)
    r.go(0.4)
    assert r.out[0][1].startswith('COLLISION:')


def test_something_near_without_impact_is_nothing():
    """가까운 물체만 있거나 평소 주행의 흔들림이면 아무 일도 없다."""
    r = _Run()
    r.scan = _scan(0.07, 0.0)
    for k in range(60):
        r.go(1 / 30, (1.6 * (-1) ** k, 0.5, 9.8))
    assert r.out == [] and not r.g.locked


@pytest.mark.parametrize(('size', 'seen', 'locked'), [
    (4.9, 0, False), (5.1, 1, False), (10.9, 1, False), (11.1, 1, True)])
def test_threshold(size, seen, locked):
    """5 부터 기록, 11 m/s^2 부터 세움."""
    r = _Run()
    r.go(1.0)
    r.hit((0.0, size, 0.0))
    assert r.g.locked is locked
    r.go(0.6)
    assert len(r.out) == seen


@pytest.mark.parametrize(('off', 'side'), [
    ((-8, 0, 0), '0'), ((8, 0, 0), '180'), ((0, -8, 0), '90'),
    ((0, 8, 0), '-90'), ((1, 1, 8), 'v')])
def test_side(off, side):
    """밀린 방향의 반대쪽이 부딪힌 쪽."""
    hit = co.Hit('1', 0.0, 8.0, off, True)
    assert hit.side().replace('-180', '180') == side


def test_one_impact_is_one_hit_with_its_peak():
    """흔들림이 이어져도 하나로 세고 가장 큰 값을 남긴다."""
    r = _Run('log')
    r.go(1.0)
    r.hit((-6.0, 0, 0))
    r.hit((11.0, 0, 0))
    r.hit((-7.0, 0, 0))
    r.go(0.9)
    r.hit((-6.0, 0, 0))
    r.go(0.7)
    assert [o[1].split(':')[2] for o in r.out] == ['11.0']
    r.go(1.0)
    r.hit((-6.0, 0, 0))
    r.go(1.0)
    assert len(r.out) == 2


def test_log_mode_and_held_robot_never_lock():
    """log 는 기록만, 관제가 세워 둔 로봇은 stop 이어도 기록만."""
    r = _Run('log')
    r.go(1.0)
    r.hit()
    r.go(1.0)
    assert len(r.out) == 1 and not r.g.locked
    r = _Run('stop')
    r.go(1.0)
    r.hit(held=True)
    r.go(1.0)
    assert len(r.out) == 1 and not r.g.locked


def test_own_body_is_not_an_object():
    """외곽 안쪽의 점은 자기 몸. 외곽에 붙은 물체는 0 cm."""
    assert co.nearest(_scan(-0.08, 0.03), math.pi, SHAPE) == math.inf
    assert co.nearest(_scan(0.058, 0.0), math.pi, SHAPE) == 0.0
    with pytest.raises(ValueError, match='collision_mode'):
        co.CollisionGuard('on', SHAPE)


# ------------------------------------------------------------ 잠금
def _locked() -> tuple:
    r = _Run()
    r.go(1.0)
    r.hit()
    r.go(0.6)
    return r.g, r.g.hit.at


def _beats(g, t0: float, sec: float, listed: bool, ses: str = 'A') -> float:
    """0.2초마다 관제 신호를 넣고 끝난 시각을 준다."""
    for _ in range(round(sec / 0.2)):
        t0 += 0.2
        g.on_beat(ses, listed, t0)
    return t0


def test_lock_opens_only_after_the_fleet_took_it():
    """정지 목록에 든 것을 본 뒤 빠져야 풀린다."""
    g, t = _locked()
    t = _beats(g, t, 5.0, False)      # 관제가 아직 모름
    assert g.locked
    t = _beats(g, t, 1.0, True)
    assert g.locked
    _beats(g, t, 0.2, False)
    assert not g.locked


def test_resume_at_the_moment_of_impact_does_not_open():
    """이미 정지 목록에 있었고 충돌 직후 풀린 것은 확인이 아니다."""
    g, t = _locked()
    t = _beats(g, t, 0.6, True)
    _beats(g, t, 3.0, False)
    assert g.locked


def test_lost_fleet_keeps_the_lock():
    """끊긴 동안 풀린 정지, 관제 재시작으로는 풀리지 않는다."""
    g, t = _locked()
    t = _beats(g, t, 2.0, True)
    g.on_beat('A', False, t + 5.0)               # 5초 끊겼다 이어짐
    assert g.locked
    t = _beats(g, t + 5.0, 2.0, True)
    g.on_beat('B', False, t + 0.2)               # 관제가 새로 켜짐
    assert g.locked
    t = _beats(g, t + 0.2, 1.0, True, 'B')
    g.on_beat('B', False, t + 0.2)
    assert not g.locked


# ------------------------------------------------------------ 제어기
class _Robot:
    """충돌 관련 메서드만 쓰는 제어기."""

    def __init__(self, monkeypatch, mode: str = 'stop') -> None:
        self.t = 100.0
        monkeypatch.setattr(mcm, 'time', types.SimpleNamespace(
            time=lambda: 1000.0 + self.t, monotonic=lambda: self.t))
        c = self.c = mcm.MobileController.__new__(mcm.MobileController)
        self.log, self.cmd, self.ok, self.sent = [], [], [], []
        say = self.log.append
        c.get_logger = lambda: types.SimpleNamespace(
            info=say, warn=say, error=say)
        c.rid, c.drive, c.lidar_yaw = 'pinky1', 'nav2', math.pi
        c.measured_map, c.have_truth = True, True
        c.hit_lock, c.listed = threading.Lock(), False
        c.guard = co.CollisionGuard(mode, SHAPE)
        c.hb_t, c.hb_session, c.hb_lost = self.t, 'A', False
        c.estop = False
        c.grants, c.cur, c.void = {}, None, None
        c.pub_cmd = types.SimpleNamespace(publish=self.cmd.append)
        c._drive_ok = lambda: self.ok.append(not c.estop)
        c._fms_log_lost = lambda: None
        c.nav_state, c.node_id = 'MOVING', 'A2'
        c.battery_from_topic, c.sim, c.charging = False, None, False
        c.arm_state, c.drive_error, c.task_id = 'IDLE', False, 'S1'
        c.x = c.y = c.yaw = c.battery = 0.0
        c.pv = c.reached = 0
        c.arm_q = [0.0] * 6
        c._loc_lost = c._arm_offline = lambda: False
        clock = types.SimpleNamespace(now=lambda: types.SimpleNamespace(
            to_msg=lambda: mcm.RobotStatus().stamp))
        c.get_clock = lambda: clock
        c.pub_status = types.SimpleNamespace(publish=self.sent.append)
        # [수정 2026-12-18] 작업 지시 87: _publish 가 구독자 수를 봄
        c.pub_arm_js = types.SimpleNamespace(
            publish=lambda m: None, get_subscription_count=lambda: 0)

    def imu(self, *off) -> None:
        """가속도 하나를 넣는다."""
        m = mcm.Imu()
        m.linear_acceleration.x = float(off[0]) if off else 0.0
        m.linear_acceleration.z = 9.8
        m.angular_velocity.z = 1.0 if off else 0.0
        self.c._imu(m)

    def calm(self) -> None:
        """1초 동안 평소 값."""
        for _ in range(30):
            self.t += 1 / 30
            self.imu()

    def state(self) -> tuple:
        """상태 보고 하나."""
        self.c._publish()
        return self.sent[-1].state, self.sent[-1].error

    def beat(self, *estop, ses: str = 'A', sec: float = 0.2) -> None:
        """관제 신호를 이어서 넣는다."""
        for _ in range(round(sec / 0.2)):
            self.t += 0.2
            self.c._heartbeat(FleetHeartbeat(session=ses, estop=list(estop)))


def test_robot_stops_itself_and_keeps_reporting(monkeypatch):
    """관제가 없어도 바로 서고, 관제가 풀 때까지 같은 값을 보낸다."""
    r = _Robot(monkeypatch)
    r.calm()
    assert r.state() == ('MOVING', '')
    r.imu(-12)
    assert r.c.estop and r.ok == [False]
    assert r.cmd[-1] == mcm.Twist()
    assert r.state() == ('E_STOP', 'EMERGENCY_STOP')      # 라이다 확인 전
    r.t += 0.6
    first = r.state()
    assert first[0].startswith('COLLISION_CHECK:')
    assert first[1] == 'EMERGENCY_STOP'
    r.beat(sec=3.0)                        # 관제가 아직 등록하지 않음
    assert r.c.estop and r.state() == first
    r.beat('pinky1', sec=1.0)
    assert r.c.estop and r.state() == first
    r.beat()
    assert not r.c.estop and r.ok[-1] is True
    assert r.state() == ('MOVING', '')


@pytest.mark.parametrize('mode', ['log', 'off'])
def test_log_and_off_drive_as_before(monkeypatch, mode):
    """Log 는 로그 한 줄뿐, off 는 감지가 없다."""
    r = _Robot(monkeypatch, 'log')
    if mode == 'off':
        assert r.c._make_guard('off', 5.0, 0.05, 0.5) is None
        r.c.guard = None
    else:
        r.calm()
        r.imu(-12)
        r.t += 0.6
    assert r.state() == ('MOVING', '')
    assert r.cmd == [] and r.ok == []
    assert len(r.log) == (mode == 'log')
    r.beat('pinky1')
    assert r.c.estop
    r.beat()
    assert not r.c.estop


def test_not_watching_before_localized(monkeypatch):
    """시작 자리에 놓는 동안(위치를 잡기 전)은 보지 않는다."""
    r = _Robot(monkeypatch)
    r.c.have_truth = False
    r.calm()
    r.imu(-12)
    assert not r.c.estop
