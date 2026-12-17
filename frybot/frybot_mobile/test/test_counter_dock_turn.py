"""조리대 마커 도킹 전에 벽 쪽으로 방향을 맞추는지(작업 지시 67 보충 5).

[수정 2026-12-16] 신규. 실제 _navigate·_md_turn 을 돌리고 바퀴와 도킹 프로그램만
대역이다. 시작 자세는 실기기 20261216_01 의 B1 도착 자세(168도)이다.
"""
import math
import threading
import time
import types

import pytest
from test_arm_pose_link import FakeRouteGoal
from test_arm_pose_link import _ctrl

from frybot_interfaces.msg import Waypoint
from frybot_mobile import mobile_controller as mcm


@pytest.fixture(autouse=True)
def _ros_ok(monkeypatch):
    """노드를 띄우지 않으므로 rclpy 가 살아 있는 것으로 둔다."""
    monkeypatch.setattr(mcm.rclpy, 'ok', lambda: True)


PRE = {'B1': (0.124, -0.036), 'A1': (0.124, 0.439)}


def _robot(turn=1.0, yaw=2.936, dock_yaw=0.0, back=True):
    """B1·A1 에 막 도착한 로봇. turn 은 돌라는 명령에 따르는 비율."""
    c, log = _ctrl(None, link=False)
    c.drive, c.md_on, c.md_id, c.md_last = 'nav2', True, 29, 'D1_STOP'
    c.md_from, c.md_chg, c.md_chg_yaw = {'A1', 'B1'}, {}, 0.0
    c.md_skip_gh = c.md_out_gh = None
    c.md_cut = False  # [수정 2026-12-17] 작업 지시 69
    c.md_moved_m, c.md_moved_rad = 0.15, math.radians(15)
    c.md_turn_timeout, c.dock_backwards = 0.6, back
    c.docks = {(0.014, 0.202): dict(yaw=dock_yaw)}
    c.follow_check, c.yaw = True, yaw
    c.pub_cmd = types.SimpleNamespace(publish=lambda m: None)
    c._stop, c._set_speed_limit = lambda: None, lambda v: None
    c.no_progress_sec = 20.0
    c._md_ready = lambda gh: c.md_skip_gh is not gh
    c.turning, c.started = False, []

    def rotate(err, tol, dt, rate):
        if abs(err) <= tol:
            return False
        c.turning = True
        step = min(abs(err), 1.0 * dt) * turn
        c.yaw = mcm.wrap(c.yaw + math.copysign(step, err))
        return True

    def dock(gh, dt, mid, face=None):
        c.started.append((mid, c.yaw))
        return 'OK'

    c._rotate, c._marker_dock = rotate, dock
    return c, log


def _run(c, pre='B1', stop=lambda c: None):
    """[앞, A1|B1, D1_IN, D1_STOP] 경로를 돌려 결과를 준다."""
    x, y = PRE[pre]
    c.x, c.y = x, y
    gh = FakeRouteGoal()
    gh.request.mode = 'NORMAL'
    gh.request.route = [
        Waypoint(node_id=pre, x=x, y=y),
        Waypoint(node_id='D1_IN', x=0.124, y=0.2015),
        Waypoint(node_id='D1_STOP', x=0.014, y=0.2015)]
    c.cur, c.grants = gh, {gh.request.plan_version: 2}
    out = []
    # 원래 이동으로 넘어간 것을 여기서 알아챔(그 뒤는 다른 시험이 봄)
    c._progress_watch = lambda watch, tgt: (None, True)
    job = threading.Thread(target=lambda: out.append(c._navigate(gh)),
                           daemon=True)
    job.start()
    stop(c)
    job.join(10.0)
    assert out, '경로가 끝나지 않음'
    return out[0]


@pytest.mark.parametrize('pre', PRE)
@pytest.mark.parametrize('yaw', [2.936, -2.9, math.pi])
def test_counter_dock_starts_facing_the_wall(pre, yaw):
    """B1·A1 어디서 어떤 방향으로 닿아도 벽(180도) 3도 안에서 시작한다."""
    c, _ = _robot(yaw=yaw)
    _run(c, pre)
    (mid, at), = c.started
    assert mid == 29
    assert abs(mcm.wrap(at - math.pi)) <= math.radians(3.0)


def test_direction_comes_from_the_map():
    """방향은 도크 자세에서 나온다(180도를 박아 두지 않음)."""
    node = Waypoint(node_id='D1_STOP', x=0.014, y=0.2015)
    assert _robot(dock_yaw=math.pi / 2)[0]._md_counter_yaw(
        node) == pytest.approx(-math.pi / 2)
    assert _robot(dock_yaw=0.5, back=False)[0]._md_counter_yaw(
        node) == pytest.approx(0.5)
    node.x = 9.0
    assert _robot()[0]._md_counter_yaw(node) is None


def test_stop_while_turning_does_not_dock():
    """도는 중 비상 정지면 도킹하지 않고 E_STOP 으로 끝난다."""
    c, _ = _robot(turn=0.01)

    def stop(c):
        end = time.monotonic() + 5.0
        while not c.turning and time.monotonic() < end:
            time.sleep(0.01)
        c.estop = True

    assert _run(c, stop=stop).reason == 'E_STOP'
    assert c.started == []


def test_failed_turn_goes_on_with_the_normal_docking():
    """돌지 못하면(시간 초과) 마커 도킹을 빼고 원래 이동으로 이어간다."""
    c, _ = _robot(turn=0.0)
    res = _run(c)
    assert c.started == [] and c.md_skip_gh is c.cur
    assert res.reason == 'NO_PROGRESS'  # 대역 감시: 원래 이동까지 갔다는 표시


# [수정 2026-12-17] 작업 지시 69(C-01)
def test_docking_cut_at_the_wall_gives_the_route_back():
    """벽 앞에서 끊긴 도킹은 덜 움직였어도 원래 이동으로 넘기지 않는다."""
    c, _ = _robot()

    def dock(gh, dt, mid, face=None):
        assert abs(mcm.wrap(face - math.pi)) < 0.01
        c.md_cut = True
        return 'MARKER_DOCK_FAILED'

    c._marker_dock = dock
    assert _run(c).reason == 'MARKER_DOCK_FAILED'
    assert c.md_skip_gh is None
