"""시작 자세 기본값(작업 지시 67): 홈에서 벽을 보는 자세.

[수정 2026-12-16] 작업 지시 67: 신규.
"""
import math

import pytest

from frybot_bringup.remote import start_poses
from frybot_control.layout import Graph

MAP = 'test_map_v07'
ROBOTS = ['pinky1', 'pinky2', 'pinky3']


def test_default_is_home_facing_the_wall():
    """값이 비면 세 대가 H1·H2·H3 에서 벽 쪽(+x)을 본다."""
    poses = start_poses('', MAP, ROBOTS, {})
    assert poses == {'pinky1': '1.681 -0.036 0.000',
                     'pinky2': '1.681 0.202 0.000',
                     'pinky3': '1.681 0.439 0.000'}


def test_wall_side_comes_from_the_map():
    """방향은 앞 지점에서 홈으로 가는 쪽이다(0 을 박아 둔 값이 아님)."""
    graph = Graph(MAP)
    graph.nodes['H2'] = (graph.nodes['C3'][0], graph.nodes['C3'][1] + 0.2)
    assert graph.home_yaw('pinky2') == pytest.approx(math.pi / 2)


def test_auto_leaves_the_robots_to_find_themselves():
    """예전의 빈 값(스스로 찾기)은 auto 로 남아 있다."""
    assert start_poses('auto', MAP, ROBOTS, {}) == {}


def test_given_poses_stay_as_they_were():
    """직접 준 값은 그대로이고, 적지 않은 로봇은 만들지 않는다."""
    assert start_poses('pinky1:A2,pinky3:H3:180', MAP, ROBOTS, {}) == {
        'pinky1': '0.462 0.439 0.000', 'pinky3': '1.681 0.439 3.142'}


def test_registry_pose_wins_over_the_default():
    """등록부에 자세가 있는 로봇에는 기본값을 넘기지 않는다."""
    reg = {'pinky1': {'initial_pose': '1 2 3'},
           'pinky2': {'launch_args': {'initial_pose': '1 2 3'}},
           'pinky3': {'launch_args': None}}
    assert list(start_poses('', MAP, ROBOTS, reg)) == ['pinky3']
