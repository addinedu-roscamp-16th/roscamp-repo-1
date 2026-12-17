"""주행 허용 신호(drive_ok): 드라이버의 문과 제어기의 판정(작업 지시 71, T-134).

[수정 2026-12-17] 신규. 모터 쓰기와 발행만 대역이고 시각은 손으로 넘긴다.
실제 프로세스로 한 재현은 archive/sim_runs_2026-12-17/wo71_heartbeat/rig.py.
"""
import inspect
import types

from geometry_msgs.msg import Twist
import pytest
from std_msgs.msg import Bool
from test_arm_pose_link import _ctrl
from test_cmd_vel_timeout import _Motor
from test_cmd_vel_timeout import _robot_launch
from test_cmd_vel_timeout import pinky_driver

from frybot_interfaces.msg import FleetHeartbeat
from frybot_mobile import mobile_controller as mcm


class _Log:
    """등급과 상관없이 로그를 모은다."""

    def __init__(self):
        self.lines = []

    def info(self, msg, **_):
        """한 줄."""
        self.lines.append(msg)

    warn = error = info


@pytest.fixture(name='clock')
def _clock(monkeypatch):
    """두 모듈이 보는 단조 시계."""
    now = types.SimpleNamespace(t=100.0)
    for mod in (pinky_driver, mcm):
        monkeypatch.setattr(mod.time, 'monotonic', lambda: now.t)
    return now


def _driver(timeout=0.8):
    """문이 켜진(timeout > 0) 드라이버."""
    d = pinky_driver.Pinky.__new__(pinky_driver.Pinky)
    d.driver, d.log = _Motor(), _Log()
    d.get_logger = lambda: d.log
    d.wheel_radius, d.wheel_separation = 0.027, 0.0961
    d.cmd_timeout = pinky_driver.CMD_VEL_TIMEOUT_DEFAULT
    d._cmd_time, d._stop_pending, d._zero_failed = 100.0, False, False
    d.drive_ok_timeout = timeout
    return d


def _cmd(d, v):
    """속도 명령 하나."""
    m = Twist()
    m.linear.x = v
    d.twist_callback(m)


def _moving(d):
    """마지막으로 보낸 RPM 이 0 이 아닌지."""
    return bool(d.driver.sent) and any(d.driver.sent[-1])


def _run(d, clock, sec, v=None, ok=None):
    """sec 초 동안 30 Hz 로 돌린다. v 는 cmd_vel, ok 는 drive_ok(10 Hz)."""
    for i in range(round(sec * 30)):
        clock.t += 1 / 30
        d._watch_gate()
        d._watch_cmd_vel()
        if ok is not None and i % 3 == 0:
            d._on_drive_ok(Bool(data=ok))
        if v is not None:
            _cmd(d, v)


def test_never_received_blocks(clock):
    """한 번도 못 받았으면 움직이지 않고, 0 명령은 보낸다."""
    d = _driver()
    _run(d, clock, 2.0, v=0.08)
    assert d.driver.sent == []
    _cmd(d, 0.0)
    assert d.driver.sent == [(0.0, 0.0)]


def test_gate_off_drives_without_signal(clock):
    """끄면(수동 조종) 예전과 같다."""
    d = _driver(0.0)
    _run(d, clock, 0.5, v=0.08)
    assert _moving(d)


@pytest.mark.parametrize('ok', [None, False])
def test_stops_while_commands_keep_coming(clock, ok):
    """끊기면 0.8초 남짓 뒤, false 면 바로 서고 이어지는 명령을 버린다."""
    d = _driver()
    _run(d, clock, 1.0, v=0.08, ok=True)
    assert _moving(d)
    _run(d, clock, 0.1 if ok is False else 0.9, v=0.08, ok=ok)
    assert not _moving(d)
    n = len(d.driver.sent)
    _run(d, clock, 3.0, v=0.08, ok=ok)
    assert len(d.driver.sent) == n
    assert sum('막고 세움' in s for s in d.log.lines) == 1


def test_old_stream_does_not_resume(clock):
    """풀려도 옛 명령은 버리고, 0 이 오거나 끊긴 뒤의 명령부터 받는다."""
    d = _driver()
    _run(d, clock, 1.0, v=0.08, ok=True)
    _run(d, clock, 2.0, v=0.08)
    _run(d, clock, 2.0, v=0.08, ok=True)
    assert not _moving(d)
    _cmd(d, 0.0)
    _cmd(d, 0.05)
    assert _moving(d)
    _run(d, clock, 2.0, v=0.08, ok=False)
    _run(d, clock, 0.5, ok=True)         # 조용함
    _cmd(d, 0.05)
    assert _moving(d)


def test_failed_stop_is_retried(clock):
    """세우는 명령의 전송이 실패하면 다음 주기에 다시 보낸다."""
    d = _driver()
    _run(d, clock, 1.0, v=0.08, ok=True)
    good, d.driver.set_double_rpm = d.driver.set_double_rpm, lambda *_: False
    d._on_drive_ok(Bool(data=False))
    d.driver.set_double_rpm = good
    _run(d, clock, 0.05)
    assert not _moving(d)


def test_late_driver_reads_queue_first(clock):
    """드라이버 자신이 늦게 돈 것이면 밀린 신호를 읽기 전에 막지 않는다."""
    d = _driver()
    _run(d, clock, 1.0, v=0.08, ok=True)
    clock.t += 1.0
    d._watch_gate()
    assert d._gate_open
    clock.t += 0.03
    d._watch_gate()                       # 그래도 안 오면 막음
    assert not d._gate_open


def test_launch_argument():
    """비우면 0.8, 0 은 끔, 그 밖은 0.3~1.0 만 받는다."""
    f = _robot_launch().drive_ok_timeout
    assert (f(''), f('0'), f('0.5')) == (0.8, 0.0, 0.5)
    for bad in ('x', '0.1', '1.5', '-1'):
        with pytest.raises(ValueError):
            f(bad)
    # 드라이버만 띄우는 런치(bringup)는 값을 넘기지 않아 노드 기본(끔)
    assert pinky_driver.Pinky.drive_ok_timeout == 0.0
    assert 'drive_ok' not in inspect.getsource(
        _robot_launch().driver_actions)


# ---------------------------------------------------------------- 제어기
class _Pub:
    """발행을 모은다."""

    def __init__(self, listeners=0):
        self.got, self.listeners = [], listeners

    def publish(self, m):
        """한 건."""
        self.got.append(m.data)

    def get_subscription_count(self):
        """듣는 쪽 수."""
        return self.listeners


def _controller(clock, **kw):
    """생존 신호를 막 받은 제어기."""
    c, log = _ctrl(None, link=False)
    del c._fms_alive
    c.fms_timeout, c.hb_session, c.hb_lost = 1.0, '', False
    c.hb_t, c.estop, c.cur, c.void = clock.t, False, None, None
    c.md_on, c.md_pub, c.pub_ok = True, _Pub(), _Pub()
    c.pub_cmd = types.SimpleNamespace(publish=lambda m: None)
    for k, v in kw.items():
        setattr(c, k, v)
    return c, log


def _ticks(c, clock, sec, beat=True, loop=True):
    """sec 초 동안 10 Hz 로 돌린다."""
    for _ in range(round(sec * 10)):
        clock.t += 0.1
        if beat:
            c._heartbeat(FleetHeartbeat(session='a'))
        if loop and c.loop_t is not None:
            c.loop_t = clock.t
        c._drive_ok()


def test_true_only_with_heartbeat_and_no_estop(clock):
    """관제 신호가 살아 있고 비상 정지가 아닐 때만 true."""
    c, _ = _controller(clock, hb_t=None)
    c._drive_ok()
    assert c.pub_ok.got == [False]
    _ticks(c, clock, 1.0)
    assert c.pub_ok.got[-1] is True
    _ticks(c, clock, 1.3, beat=False)
    assert c.pub_ok.got[-1] is False
    _ticks(c, clock, 1.0)
    n = len(c.pub_ok.got)
    c._heartbeat(FleetHeartbeat(session='a', estop=[c.rid]))
    assert c.pub_ok.got[n:] == [False]    # 다음 주기를 기다리지 않음


def test_gate_opens_before_driving(clock):
    """true 를 낸 뒤 DRIVE_LEAD 가 지나야 주행 쪽이 움직인다."""
    c, _ = _controller(clock)
    _ticks(c, clock, 1.3, beat=False)
    c._heartbeat(FleetHeartbeat(session='a'))
    assert not c._fms_alive()             # 신호는 왔지만 아직 문을 열지 않음
    c._drive_ok()
    assert c.pub_ok.got[-1] is True and not c._fms_alive()
    _ticks(c, clock, 0.4)
    assert c._fms_alive()


def test_frozen_loop_turns_false(clock):
    """타이머는 돌아도 주행 반복문이 굳으면 false, 풀리면 1초 멈춘 뒤 true."""
    c, log = _controller(clock, loop_t=clock.t)
    _ticks(c, clock, 1.5, loop=False)
    assert c.pub_ok.got[-1] is True
    _ticks(c, clock, 1.0, loop=False)
    assert c.pub_ok.got[-1] is False
    _ticks(c, clock, 0.5)
    assert c.pub_ok.got[-1] is False and not c._fms_alive()
    _ticks(c, clock, 1.5)
    assert c.pub_ok.got[-1] is True and c._fms_alive()
    assert sum('주행 반복문' in s for s in log.lines) == 1


def test_own_stall_stops_first(clock):
    """프로세스가 멈췄다 풀리면 남은 명령을 끊을 시간을 둔다."""
    c, _ = _controller(clock)
    _ticks(c, clock, 1.0)
    clock.t += 3.0
    c._heartbeat(FleetHeartbeat(session='a'))
    c._drive_ok()
    assert c.pub_ok.got[-1] is False and not c._fms_alive()
    _ticks(c, clock, 1.5)
    assert c.pub_ok.got[-1] is True and c._fms_alive()


def test_route_end_clears_loop_watch(clock):
    """경로가 끝나거나 예외로 나가면 반복문 감시를 끈다."""
    c, _ = _controller(clock, loop_t=clock.t)

    def boom(_gh):
        raise ValueError

    c._navigate = boom
    with pytest.raises(ValueError):
        c._run_route(None)
    assert c.loop_t is None


def test_restart_stops_leftover_docking(clock):
    """새로 켠 제어기는 도킹 프로그램에 stop 을 한 번만 보낸다."""
    c, _ = _controller(clock)
    _ticks(c, clock, 0.5)
    assert c.md_pub.got == []
    c.md_pub.listeners = 1
    _ticks(c, clock, 0.5)
    assert c.md_pub.got == ['stop']
    c, _ = _controller(clock, md_pub=_Pub(1), cur=object())
    _ticks(c, clock, 0.5)                 # 이미 경로 실행 중이면 보내지 않음
    assert c.md_pub.got == []
