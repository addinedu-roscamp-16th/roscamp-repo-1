"""조리 팔의 Raspberry Pi 에서 띄우는 것: cook_arm_driver(실물 구동부).

  웍 팔 Pi 에서:   ros2 launch frybot_arm cook_arm.launch.py arm_id:=cook_arm_b
  보조 팔 Pi 에서: ros2 launch frybot_arm cook_arm.launch.py arm_id:=cook_arm_a

  arm_id:=<팔>       cook_arm_b(웍 팔, 그리퍼 없음) | cook_arm_a(보조 팔,
                     그리퍼 있음). config/cook_arm_poses.yaml 의 그 팔 구역을 씀
  backend:=<값>      pymycobot(실물, 기본) | fake(PC 확인용 가짜 팔)
  python:=<경로>     노드를 돌릴 Python. 기본은 pymycobot 이 설치된 가상 환경
                     (~/venv/jetcobot). 비우면 ros2 의 기본 Python
  port, speed        직렬 포트, pymycobot 이동 속도(1~100, 0 이면 yaml 값)

액션 /<arm_id>/arm_job 과 /fleet/arm_status 는 arm_controller(대역)와
같아서, 관제 PC 쪽은 cook_cell.launch.py arm_driver:=none 으로 대역 팔
없이 Master(와 표시용 팔 모델·고정 TF·RViz)를 띄우면 됩니다.
[수정 2026-12-11] 작업 지시 48 E(T-115): cell_scene(장면 표시) 삭제.
실물을 움직이는 것은 사용자 확인 뒤에 합니다.
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 2단계(실물 구동부, 정정 5).
# frybot_mobile/launch/serving_arm.launch.py 와 같은 방식

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.launch_context import LaunchContext
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROLES = {'cook_arm_b': '웍 팔', 'cook_arm_a': '보조 팔'}


def setup(context: LaunchContext) -> list:
    """런치 인자를 읽어 cook_arm_driver 를 띄우는 액션을 만든다."""
    def g(key: str) -> str:
        return LaunchConfiguration(key).perform(context)

    arm = g('arm_id')
    params = {'arm_id': arm, 'backend': g('backend'), 'port': g('port'),
              'speed': int(g('speed'))}
    info = LogInfo(msg=f'cook_arm_driver: {arm} ({ROLES.get(arm, "?")}),'
                       f' backend {params["backend"]}')
    python = os.path.expanduser(g('python'))
    if not python or params['backend'] == 'fake':
        return [info, Node(package='frybot_arm',
                           executable='cook_arm_driver',
                           name='cook_arm_driver', namespace=arm,
                           output='screen', parameters=[params])]
    args = ['-r', '__node:=cook_arm_driver', '-r', f'__ns:=/{arm}']
    for key, value in params.items():
        args += ['-p', f'{key}:={value}']
    return [info, ExecuteProcess(
        cmd=[python, '-m', 'frybot_arm.cook_arm_driver', '--ros-args']
        + args, output='screen')]


def generate_launch_description() -> LaunchDescription:
    """arm_id, backend, port, speed, python 인자를 선언하고 setup 을 붙인다.

    Returns:
        LaunchDescription.
    """
    args = [('arm_id', 'cook_arm_b'), ('backend', 'pymycobot'),
            ('port', '/dev/ttyJETCOBOT'), ('speed', '0'),
            ('python', '~/venv/jetcobot/bin/python3')]
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args]
        + [OpaqueFunction(function=setup)])
