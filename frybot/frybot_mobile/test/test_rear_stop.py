"""뒤 라이다 정지 거리 12 cm 와 충전소에서 나올 때의 감속(T-138).

[수정 2026-12-17] 작업 지시 77: 신규. 실제 _md_back_out 을 가짜 시계로 돌린다.
로봇은 +x 를 보고 -x 로 물러난다.
"""
import types

import pytest
import rclpy
from test_dock_backwards import DOCK
from test_dock_backwards import PREV
from test_dock_backwards import _ctrl as _dock_ctrl
from test_dock_backwards import _docking

from frybot_mobile import mobile_controller as mcm

NODE = types.SimpleNamespace(node_id='A5', x=0.0, y=0.0)


class _Back:
    """충전소에서 나오는 로봇. rear(시각, x) 는 뒤 거리(None = 스캔 없음)."""

    def __init__(self, monkeypatch, rear, x=0.25, late=0.0) -> None:
        self.t, self.rear, self.sent = 0.0, rear, []
        monkeypatch.setattr(mcm, 'time', types.SimpleNamespace(
            time=lambda: 1000.0 + self.t, monotonic=lambda: self.t,
            sleep=self.sleep))
        monkeypatch.setattr(mcm.rclpy, 'ok', lambda *a, **k: True)
        c = self.c = mcm.MobileController.__new__(mcm.MobileController)
        say = types.SimpleNamespace(info=print, warn=print)
        c.get_logger = lambda: say
        c.rid, c.x, c.y, c.yaw = 'pinky3', x, 0.0, 0.0
        c.estop, c.void, c.nav_state = False, None, ''
        c.rear_stop, c.rear_slow, c.rear_wanted = 0.12, 0.16, 0.0
        c._loc_lost, c._fms_alive = (lambda: False), (lambda: True)
        c._stop = lambda: None
        c.pub_cmd = types.SimpleNamespace(
            publish=lambda m: self.sent.append(m.linear.x))
        self.late, c.rear, c.rear_t = late, None, 0.0
        self.scan()
        self.gh = c.cur = types.SimpleNamespace(is_cancel_requested=False)

    def scan(self) -> None:
        """지금 자리의 뒤 거리를 넣는다."""
        d = self.rear(self.t, self.c.x)
        if d is not None:
            self.c.rear, self.c.rear_t = d, mcm.time.monotonic() - self.late

    def sleep(self, s: float) -> None:
        """마지막 명령대로 움직이고 시계를 넘긴다."""
        self.t += s
        self.c.x += self.sent[-1] * s
        self.scan()

    def run(self) -> str:
        """앞 노드까지 물러난 결과."""
        return self.c._md_back_out(self.gh, NODE, 0.05)


@pytest.mark.parametrize(('rear', 'speed'), [
    (0.161, -0.08), (0.159, -0.04), (0.121, -0.04), (0.119, 0.0)])
def test_speed_by_rear_distance(monkeypatch, rear, speed):
    """16 cm 안이면 절반 속도, 12 cm 안이면 정지."""
    w = _Back(monkeypatch, lambda t, x: rear)
    w.run()
    assert w.sent[0] == pytest.approx(speed)


def test_slower_of_the_two_limits(monkeypatch):
    """도착 앞 감속이 더 느리면 그것을 따른다(둘을 곱하지 않음)."""
    for rear in (0.30, 0.15):
        w = _Back(monkeypatch, lambda t, x, d=rear: d, x=0.012)
        w.run()
        assert w.sent[0] == pytest.approx(-0.04 if rear < 0.16 else -0.048)
    w = _Back(monkeypatch, lambda t, x: 0.15, x=0.0105)
    w.c.rear_slow = 0.0                         # 끄면 예전 속도
    w.run()
    assert w.sent[0] == pytest.approx(-0.08 * (0.0105 / 0.04 + 0.3))


@pytest.mark.parametrize(('rear', 'late'), [
    (lambda t, x: None, 0.0), (lambda t, x: 0.5, 1.5)])
def test_no_or_old_scan_stays_stopped(monkeypatch, rear, late):
    """스캔이 없거나 1초 넘게 오래되면 움직이지 않고 6초 뒤 돌려준다."""
    w = _Back(monkeypatch, rear, late=late)
    assert w.run() == 'REAR_BLOCKED'
    assert set(w.sent) == {0.0} and 6.0 < w.t < 6.2


def test_goes_again_when_cleared(monkeypatch):
    """막혔다가 6초 안에 트이면 다시 나온다."""
    w = _Back(monkeypatch, lambda t, x: 0.11 if t < 5.0 else 0.5)
    assert w.run() == ''
    assert w.sent[0] == 0.0 and w.sent[-2] < 0.0


@pytest.mark.parametrize('over', [0.0, 0.01])
def test_slanted_neighbour_does_not_block_home_exit(monkeypatch, over):
    """A4 의 로봇이 비스듬해도(노드에서 13.2, 1 cm 더 가면 12.2) 나온다."""
    w = _Back(monkeypatch, lambda t, x: 0.132 - over + x)
    assert w.run() == ''
    assert 0.0 not in w.sent[:-1] and min(w.sent) >= -0.08
    assert w.c.x <= 0.01


def test_v06b_counter_dock_still_counts_as_arrival():
    """v06b 조리대: 도크 2 cm 앞에서 서도 도착(허용 4 cm)이다."""
    c, log = _dock_ctrl(backwards=True)
    c.rear_stop = 0.12
    h = _docking(c)
    c.x = DOCK['x'] + 0.021
    c.rear_since = mcm.time.monotonic() - 2.0
    c.rear_wanted = mcm.time.monotonic() + 2.0
    c.rear, c.rear_t = 0.119, mcm.time.monotonic()
    c._dock_segment((1, 1), DOCK, True, 0.05, PREV)
    assert h.canceled and c.dk['stage'] == 'trim' and c.dock_fail == ''
    assert any('rear lidar' in s for s in log.lines)


def test_defaults(monkeypatch):
    """노드 기본값이 정한 값이다."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v08')
    rclpy.init(args=['--ros-args', '-p', 'robot_id:=pinky1',
                     '-p', 'drive:=kinematic', '-p', 'pose_source:=gz'],
               domain_id=78)
    ctl = mcm.MobileController()
    try:
        assert (ctl.rear_stop, ctl.rear_slow) == (0.12, 0.16)
        assert ctl.person_stop is False
        assert min(ctl.speed, ctl.guide_speed) == 0.05     # 비켜 서기 속도
    finally:
        ctl.destroy_node()
        rclpy.try_shutdown()
