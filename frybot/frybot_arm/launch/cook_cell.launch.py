"""양팔 조리 셀만 띄운다 (Master + 팔 2 + 모델 2 + 장면 + RViz).

  ros2 launch frybot_arm cook_cell.launch.py
  ros2 launch frybot_arm cook_cell.launch.py arms:=cook_arm_b   # 오른팔 없이
  ros2 launch frybot_arm cook_cell.launch.py rviz:=false
  ros2 launch frybot_arm cook_cell.launch.py arm_driver:=fake  # 구동부(가짜 팔)
  ros2 launch frybot_arm cook_cell.launch.py arm_driver:=none  # 팔은 Pi 에서
  ros2 launch frybot_arm cook_cell.launch.py cell_plan:=ik  # 12-01 IK 동작

좌표계 cook_cell(휴머노이드형): 원점은 두 밑동의 가운데. 배치는
config/cook_cell.yaml 의 layout. 웍 팔은 0도(팀 기본 자세)에서, 오른팔은
대기 자세에서 시작합니다. [수정 2026-12-04] cell_plan:=motion(기본)이면 팀
동작 구간(config/cook_arm_poses.yaml)으로 움직이고, 팔은 그 파일의 base
(웍 팔 준비 자세, 오른팔 0도)에서 시작합니다. 팀 동작은 팀 장면
kitchen_table_wok_v4 배치 기준이라 이 셀 배치(밑동·화구 위치)와 다릅니다.
가상 매장 sim.launch.py 와 함께 띄우지 않습니다(같은 조리 팔 이름을 씀).
시뮬 도메인에서: export ROS_DOMAIN_ID=74
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 1단계(시뮬)

import os

from ament_index_python.packages import get_package_share_directory
from frybot_arm.choreography import Choreographer
from frybot_arm.cook_arm_driver import load_arm_config  # [수정 2026-12-04]
from frybot_arm.cook_cell import CookCell
from frybot_arm.cook_cell import load_config
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    """런치 인자를 읽어 노드 목록을 만든다."""
    cfg_path = LaunchConfiguration('config').perform(context) or None
    cell = CookCell(load_config(cfg_path))
    arms = [a for a in
            LaunchConfiguration('arms').perform(context).split(',') if a]
    urdf_path = os.path.join(
        get_package_share_directory('frybot_description'), 'jetcobot',
        'mycobot_280_pi.urdf')
    with open(urdf_path, encoding='utf-8') as f:
        urdf = f.read()
    # [수정 2026-12-04] cell_plan:=motion 이면 자세 파일의 base 에서 시작.
    # IK 자세 표(Choreographer)는 cell_plan:=ik 일 때만 만듦
    plan = LaunchConfiguration('cell_plan').perform(context)
    if plan == 'motion':
        poses = os.path.join(get_package_share_directory('frybot_arm'),
                             'config', 'cook_arm_poses.yaml')
        start = {a: load_arm_config(poses, a)['base']
                 for a in (cell.left, cell.right)}
    else:
        chor = Choreographer(cell)
        start = {cell.left: list(cell.motions['approach'][0]),
                 cell.right: list(chor.poses['a_wait'])}
    cfg_param = cfg_path or ''
    nodes = [Node(package='frybot_arm', executable='master_controller',
                  name='master_controller', output='screen',
                  parameters=[{'arm_ids': [cell.right, cell.left],
                               'cook_cell': True,
                               'cell_config': cfg_param,
                               'cell_plan': plan}])]
    # [수정 2026-12-01] 2단계: arm_driver 로 팔 노드를 고름. sim = 대역
    # arm_controller(키프레임 재생), fake = cook_arm_driver(가짜 팔, 자리
    # 표시 동작), none = 팔 노드를 띄우지 않음(실물 구동부는 팔 Pi 에서)
    driver = LaunchConfiguration('arm_driver').perform(context)
    for arm in arms if driver != 'none' else []:
        if driver == 'fake':
            nodes.append(Node(
                package='frybot_arm', executable='cook_arm_driver',
                name='cook_arm_driver', namespace=arm, output='screen',
                parameters=[{'arm_id': arm, 'backend': 'fake'}]))
            continue
        nodes.append(Node(
            package='frybot_arm', executable='arm_controller',
            name='arm_controller', namespace=arm, output='screen',
            parameters=[{'arm_id': arm,
                         'start_pose_deg': [float(v) for v in start[arm]]}]))
    # 모델 표시: 두 팔 모두(노드가 없는 팔도 기본 자세로 보임)
    bases = ((cell.left, cell.left_base), (cell.right, cell.right_base))
    for arm, (x, y, yaw) in bases:
        tf = [str(x), str(y), '0', str(yaw * 3.141592653589793 / 180)]
        nodes += [
            Node(package='robot_state_publisher',
                 executable='robot_state_publisher', namespace=arm,
                 parameters=[{'robot_description': urdf,
                              'frame_prefix': arm + '/'}]),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name='base_tf', namespace=arm,
                 arguments=['--x', tf[0], '--y', tf[1], '--z', tf[2],
                            '--yaw', tf[3], '--frame-id', 'cook_cell',
                            '--child-frame-id', arm + '/g_base']),
        ]
    nodes.append(Node(package='frybot_arm', executable='cell_scene',
                      output='screen',
                      parameters=[{'cell_config': cfg_param}]))
    rviz = os.path.join(get_package_share_directory('frybot_arm'), 'rviz',
                        'cook_cell.rviz')
    nodes.append(Node(package='rviz2', executable='rviz2',
                      arguments=['-d', rviz],
                      condition=IfCondition(LaunchConfiguration('rviz'))))
    return nodes


def generate_launch_description():
    """런치 설명을 만든다.

    Returns:
        arms(띄울 팔, 쉼표), rviz, config(cook_cell.yaml 경로),
        arm_driver(sim | fake | none), cell_plan(motion | ik,
        [수정 2026-12-04] 추가) 인자와 노드를 담은 LaunchDescription.
    """
    return LaunchDescription([
        DeclareLaunchArgument('arms', default_value='cook_arm_a,cook_arm_b'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('arm_driver', default_value='sim'),
        DeclareLaunchArgument('cell_plan', default_value='motion'),
        OpaqueFunction(function=_setup)])
