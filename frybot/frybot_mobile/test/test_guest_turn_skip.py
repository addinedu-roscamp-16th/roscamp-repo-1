# [수정 2026-12-23] 작업 지시 97(T-156): 신규
"""안내 중 크게 도는 구간의 손님 확인 미룸(실제 _navigate 로 돌림).

v07 의 B5(1.474) -> B4(1.199) -> B3(0.799), y = -0.036. 안내는 손님을 앞에
두고 후진하므로 yaw 0 이면 돌지 않고, yaw 90도면 B4 로 가려고 90도 돈다.
"""
import math
import threading
import time
import types

import pytest
import rclpy

from frybot_interfaces.action import NavigateRoute
from frybot_interfaces.msg import Waypoint
from frybot_mobile import mobile_controller as mcm

VISIT = 7
NODES = {'B5': (1.474, -0.036), 'B4': (1.199, -0.036), 'B3': (0.799, -0.036)}


# [수정 2026-12-23] T-159: first_done 추가(첫 구간 미룸을 이미 쓴 방문)
def _guide(monkeypatch, names, yaw, track, check=(), appear=None,
           timeout='0.6', first_done=True):
    """안내 경로를 돌려 (결과, 도착 인덱스, 피드백 상태 목록)을 준다.

    Args:
        names: 노드 이름 목록(첫 노드에서 출발).
        yaw: 출발 방향(rad).
        track: (visible, distance) 또는 None(추적 값 없음).
        check: 덧붙일 파라미터.
        appear: 이 시간(초) 뒤 손님이 가까이 보이게 바꿈.
        timeout: guest_timeout(초).
        first_done: True 면 이 방문의 첫 구간 미룸을 이미 쓴 것으로 둠
            (회전 구간 시험이 첫 구간 규칙에 가리지 않게 기본 True).
    """
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v07')
    args = ['--ros-args']
    for p in ('robot_id:=pinky1', 'drive:=kinematic', 'fms_timeout:=0.0',
              'guest_track_required:=true', f'guest_timeout:={timeout}',
              'guide_speed:=0.5', 'pose_source:=gz', *check):
        args += ['-p', p]
    rclpy.init(args=args, domain_id=78)
    ctl = mcm.MobileController()
    states = []
    try:
        goal = NavigateRoute.Goal(robot_id='pinky1', plan_version=1,
                                  mode='GUIDE', visit_id=VISIT)
        goal.route = [Waypoint(node_id=n, x=NODES[n][0], y=NODES[n][1])
                      for n in names]
        gh = types.SimpleNamespace(
            request=goal, is_cancel_requested=False, is_active=True,
            publish_feedback=lambda fb: fb.state == 'ACCEPTED' or
            states.append((fb.reached_index, fb.state)),
            abort=lambda: None, succeed=lambda: None, canceled=lambda: None)
        ctl.x, ctl.y = NODES[names[0]]
        ctl.yaw = yaw
        ctl.guide_first_visit = VISIT if first_done else None
        ctl.cur, ctl.grants = gh, {1: len(names) - 1}   # 판 1, 끝까지 허가
        if track:
            ctl.track = (VISIT, *track, time.monotonic() + 3600.0)
        out = []
        thread = threading.Thread(
            target=lambda: out.append(ctl._navigate(gh)), daemon=True)
        thread.start()
        if appear is not None:
            time.sleep(appear)
            ctl.track = (VISIT, True, 0.1, time.monotonic() + 3600.0)
        thread.join(20.0)
        return out[0].reason, out[0].reached_index, states
    finally:
        ctl.destroy_node()
        rclpy.try_shutdown()


HIDDEN = (False, 0.0)


def test_big_turn_does_not_stop_but_waits_at_the_last_node(monkeypatch):
    """90도 도는 마지막 구간: 서지 않고 B4 까지 가서 손님을 기다리다 끝."""
    reason, reached, states = _guide(monkeypatch, ['B5', 'B4'],
                                     math.pi / 2, HIDDEN)
    # [수정 2026-12-24] T-163: 확인 전에는 B4 도착을 알리지 않음
    assert (reason, reached) == ('GUEST_LOST', 0)
    assert states == [(0, 'PAUSED_GUEST')]


def test_last_node_finishes_when_the_guest_comes_back(monkeypatch):
    """마지막 노드에서 기다리다 손님이 다시 보이면 도착으로 끝냄."""
    reason, reached, states = _guide(
        monkeypatch, ['B5', 'B4'], math.pi / 2, HIDDEN, appear=1.5,
        timeout='10.0')
    assert (reason, reached) == ('OK', 1)
    assert states == [(0, 'PAUSED_GUEST')]  # [수정 2026-12-24] T-163


def test_checks_again_at_the_next_node(monkeypatch):
    """미룬 구간 다음 노드(B4)에서 다시 확인해 서고, 시간이 지나면 끝."""
    reason, reached, states = _guide(monkeypatch, ['B5', 'B4', 'B3'],
                                     math.pi / 2, HIDDEN)
    assert (reason, reached) == ('GUEST_LOST', 1)
    assert (1, 'PAUSED_GUEST') in states and (0, 'PAUSED_GUEST') not in states


def test_visible_guest_goes_through(monkeypatch):
    """손님이 보이면 크게 도는 경로도 끝까지 간다."""
    reason, reached, _ = _guide(monkeypatch, ['B5', 'B4', 'B3'],
                                math.pi / 2, (True, 0.1))
    assert (reason, reached) == ('OK', 2)


@pytest.mark.parametrize('deg', [0.0, 40.0])
def test_small_turn_stops_at_once_as_before(monkeypatch, deg):
    """45도 미만 구간은 예전처럼 바로 서서 기다린다."""
    reason, reached, states = _guide(monkeypatch, ['B5', 'B4'],
                                     math.radians(deg), HIDDEN)
    assert (reason, reached) == ('GUEST_LOST', 0)
    assert states[0] == (0, 'PAUSED_GUEST')


# [수정 2026-12-23] T-159: 신규 3개. 안내 첫 구간은 손님 확인 없이 감
@pytest.mark.parametrize('deg', [0.0, 40.0])
def test_first_leg_goes_without_the_check(monkeypatch, deg):
    """돌지 않는 첫 구간도 서지 않고 B4 까지 가서 손님을 기다린다."""
    reason, reached, states = _guide(
        monkeypatch, ['B5', 'B4'], math.radians(deg), HIDDEN,
        first_done=False)
    # [수정 2026-12-24] T-163: 확인 전에는 B4 도착을 알리지 않음
    assert (reason, reached) == ('GUEST_LOST', 0)
    assert states == [(0, 'PAUSED_GUEST')]


# [수정 2026-12-24] T-163: 신규. 거리 기준과 잠깐 놓침
@pytest.mark.parametrize('dist, want', [(0.55, 'OK'), (0.70, 'GUEST_LOST')])
def test_guest_distance_limit(monkeypatch, dist, want):
    """0.60 m 안의 손님은 따라오는 것으로 보고, 더 멀면 선다."""
    reason, _, _ = _guide(monkeypatch, ['B5', 'B4'], 0.0, (True, dist))
    assert reason == want


@pytest.mark.parametrize('ago, moving, want', [
    (0.3, True, False), (2.0, True, True), (0.3, False, True)])
def test_short_loss_is_forgiven_only_while_moving(ago, moving, want):
    """가는 중 1초 안에 놓친 것만 봐준다."""
    now = time.monotonic()
    ctl = types.SimpleNamespace(
        track=(VISIT, False, 0.0, now), track_stale=3.0, guest_grace=1.0,
        guest_seen=(VISIT, now - ago))
    assert mcm.MobileController._guest_away(ctl, VISIT, 0.6, moving) is want


def test_first_leg_checks_again_at_the_first_node(monkeypatch):
    """첫 노드(B4)에서 다시 확인해 서고, B3 로 넘어가지 않는다."""
    reason, reached, states = _guide(
        monkeypatch, ['B5', 'B4', 'B3'], 0.0, HIDDEN, first_done=False)
    assert (reason, reached) == ('GUEST_LOST', 1)
    assert (1, 'PAUSED_GUEST') in states


def test_first_leg_with_guest_goes_to_the_end(monkeypatch):
    """손님이 보이면 첫 구간 미룸 뒤에도 끝까지 간다."""
    reason, reached, _ = _guide(
        monkeypatch, ['B5', 'B4', 'B3'], 0.0, (True, 0.1),
        first_done=False)
    assert (reason, reached) == ('OK', 2)


def test_follow_check_off_ignores_the_guest(monkeypatch):
    """동행 확인을 끄면 마지막 노드에서도 기다리지 않는다."""
    reason, reached, states = _guide(
        monkeypatch, ['B5', 'B4'], math.pi / 2, HIDDEN,
        check=['guest_follow_check:=false'])
    assert (reason, reached) == ('OK', 1)
    assert all(s != 'PAUSED_GUEST' for _, s in states)


def test_no_tracking_and_not_required_does_not_wait(monkeypatch):
    """추적 값이 없고 필수가 아니면 마지막 노드에서도 기다리지 않는다."""
    reason, reached, _ = _guide(
        monkeypatch, ['B5', 'B4'], math.pi / 2, None,
        check=['guest_track_required:=false'])
    assert (reason, reached) == ('OK', 1)


def test_default_stale_is_three_seconds(monkeypatch):
    """guest_track_stale 기본 3.0 초(추가 2, 사장 결정)."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v07')
    rclpy.init(args=['--ros-args', '-p', 'robot_id:=pinky1'], domain_id=78)
    ctl = None
    try:
        ctl = mcm.MobileController()
        assert ctl.track_stale == 3.0
    finally:
        if ctl is not None:
            ctl.destroy_node()
        rclpy.try_shutdown()
