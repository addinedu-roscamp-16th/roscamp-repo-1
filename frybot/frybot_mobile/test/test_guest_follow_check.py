"""안내 중 손님 동행 확인을 끄는 설정(작업 지시 67).

[수정 2026-12-16] 작업 지시 67: 신규. 실제 MobileController 의 _navigate 로
안내 한 구간을 돌린다.
"""
import threading
import time
import types

import pytest
import rclpy

from frybot_interfaces.action import NavigateRoute
from frybot_interfaces.msg import Waypoint
from frybot_mobile import mobile_controller as mcm

VISIT = 7
# 추적 값: 안 보임, 멂, 오래됨, 온 적 없음(필요하다고 했을 때)
TRACKS = {'hidden': (VISIT, False, 0.1, 0.0), 'far': (VISIT, True, 9.0, 0.0),
          'stale': (VISIT, True, 0.1, -60.0), 'none': None}


def _guide(monkeypatch, track, check, estop=False):
    """B5 → B4 안내를 돌려 결과 사유를 준다."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v07')
    args = ['--ros-args']
    for p in ('robot_id:=pinky1', 'drive:=kinematic', 'fms_timeout:=0.0',
              'guest_track_required:=true', 'guest_timeout:=0.4',
              'guide_speed:=0.5', 'pose_source:=gz', *check):
        args += ['-p', p]
    rclpy.init(args=args, domain_id=78)
    ctl = mcm.MobileController()
    try:
        goal = NavigateRoute.Goal(robot_id='pinky1', plan_version=1,
                                  mode='GUIDE', visit_id=VISIT)
        goal.route = [Waypoint(node_id='B5', x=1.474, y=-0.036),
                      Waypoint(node_id='B4', x=1.199, y=-0.036)]
        gh = types.SimpleNamespace(
            request=goal, is_cancel_requested=False, is_active=True,
            publish_feedback=lambda fb: None, abort=lambda: None,
            succeed=lambda: None, canceled=lambda: None)
        ctl.x, ctl.y, ctl.yaw = 1.474, -0.036, 0.0
        ctl.cur, ctl.grants = gh, {1: 1}
        if track:
            ctl.track = (*track[:3], time.monotonic() + track[3])
        out = []
        thread = threading.Thread(
            target=lambda: out.append(ctl._navigate(gh)), daemon=True)
        if estop:
            ctl.estop = True
        thread.start()
        thread.join(20.0)
        return out[0].reason
    finally:
        ctl.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize('name', TRACKS)
def test_default_still_waits_for_the_guest(monkeypatch, name):
    """기본값은 예전과 같이 손님을 기다리다 GUEST_LOST 로 끝난다."""
    assert _guide(monkeypatch, TRACKS[name], []) == 'GUEST_LOST'


@pytest.mark.parametrize('name', TRACKS)
def test_switched_off_guides_whatever_the_tracking_says(monkeypatch, name):
    """끄면 추적 값이 어떻게 오든 테이블까지 간다."""
    off = ['guest_follow_check:=false']
    assert _guide(monkeypatch, TRACKS[name], off) == 'OK'


def test_emergency_stop_still_works_when_switched_off(monkeypatch):
    """동행 확인을 꺼도 비상 정지는 그대로 듣는다."""
    off = ['guest_follow_check:=false']
    assert _guide(monkeypatch, None, off, estop=True) == 'E_STOP'
