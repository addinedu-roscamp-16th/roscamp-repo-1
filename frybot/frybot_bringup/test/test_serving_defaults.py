"""작업 지시 95(T-154): real.launch 가 관제에 넘기는 서빙 관련 기본값."""
import importlib.util
import pathlib

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import pytest

LAUNCH = pathlib.Path(__file__).parents[1] / 'launch' / 'real.launch.py'


def _task_manager_params(**given: str) -> dict:
    """런치 인자를 주고 task_manager 에 넘기는 파라미터를 돌려준다."""
    spec = importlib.util.spec_from_file_location('real_launch', LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    context = LaunchContext()
    context.launch_configurations.update(
        map_id='test_map_v08', robots='pinky1,pinky2,pinky3',
        remote='false', rviz='false', **given)
    for entity in mod.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    node = next(a for a in mod.setup(context) if isinstance(a, Node)
                and a.node_executable == 'task_manager')
    out = {}
    for item in evaluate_parameters(context, node._Node__parameters):
        out.update(item)
    return out


@pytest.mark.parametrize('given, robots, online', [
    # [수정 2026-12-23] 기본이 '' -> pinky2(쟁반이 pinky2 에 있음)
    ({}, 'pinky2', True),               # 기본: pinky2, 늘 온라인
    ({'serving_robots': 'all'}, '', True),
    ({'serving_robots': 'pinky1'}, 'pinky1', True),
    ({'serving_arm_always_online': 'false'}, 'pinky2', False)])
def test_serving_arguments(given, robots, online):
    """비우면 등록부 mount 와 상관없이 모든 로봇."""
    params = _task_manager_params(**given)
    assert params['serving_robots'] == robots
    assert params['serving_arm_always_online'] is online
