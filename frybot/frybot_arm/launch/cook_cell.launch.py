"""양팔 조리 셀만 띄운다 (Master + 팔 2 + 모델 2 + RViz).

  ros2 launch frybot_arm cook_cell.launch.py mode:=sim   # 도메인 86, 로컬 전용
  ros2 launch frybot_arm cook_cell.launch.py mode:=real  # 기존 드라이버 관찰
  ros2 launch frybot_arm cook_cell.launch.py             # 기존 대역
  ros2 launch frybot_arm cook_cell.launch.py arms:=cook_arm_b   # 오른팔 없이
  ros2 launch frybot_arm cook_cell.launch.py rviz:=false
  ros2 launch frybot_arm cook_cell.launch.py arm_driver:=fake  # 구동부(가짜 팔)
  ros2 launch frybot_arm cook_cell.launch.py arm_driver:=fake wok_order_sim:=true
  ros2 launch frybot_arm cook_cell.launch.py arm_driver:=none  # 팔은 Pi 에서

좌표계 cook_cell(휴머노이드형): 원점은 두 밑동의 가운데. 팔은 자세 파일
(config/cook_arm_poses.yaml)의 base(웍 팔 준비 자세, 오른팔 0도)에서
시작합니다. 가상 매장 sim.launch.py 와 함께 띄우지 않습니다(같은 조리 팔
이름을 씀). 시뮬 도메인에서: export ROS_DOMAIN_ID=74
[수정 2026-12-11] 작업 지시 48 E(T-115): IK 동작(cell_plan:=ik,
Choreographer)과 장면 표시(cell_scene)를 지우고, 인자 cell_plan·config
(cook_cell.yaml)를 없앰. 밑동 배치는 예전 cook_cell.yaml layout 값(간격
0.28 m, 안쪽 0도)을 아래 BASES 로 옮김(모델 표시에만 씀).
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 1단계(시뮬)

import os
from ament_index_python.packages import get_package_share_directory
from frybot_arm.cook_arm_driver import load_arm_config  # [수정 2026-12-04]
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable,
                            UnsetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# [수정 2026-12-11] 작업 지시 48 E(T-115): cook_cell.yaml·CookCell 대신. 팔
# → 밑동 (x, y, yaw 도), 왼팔 = 웍 팔(cook_arm_b), 오른팔 = cook_arm_a
BASES = {'cook_arm_b': (0.0, 0.14, 0.0), 'cook_arm_a': (0.0, -0.14, 0.0)}


TRANSFER = 'jetcobot_aa1f'


def _simulation_env(share):
    profile = os.path.join(share, 'config', 'fast_loopback.xml')
    if not os.path.isfile(profile):
        raise ValueError('시뮬레이션용 루프백 설정 누락')
    env = dict(ROS_DOMAIN_ID='86', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
               FASTDDS_DEFAULT_PROFILES_FILE=profile,
               FASTRTPS_DEFAULT_PROFILES_FILE=profile)
    return [UnsetEnvironmentVariable(k) for k in (
        'ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER',
        'ROS_SUPER_CLIENT', 'CYCLONEDDS_URI') if k in os.environ] + [
        SetEnvironmentVariable(k, v) for k, v in env.items()]


def _settings(context):
    mode = LaunchConfiguration('mode', default='').perform(context)
    driver = LaunchConfiguration('arm_driver').perform(context)
    if mode not in ('', 'sim', 'real') or driver not in ('auto', 'sim', 'fake', 'none'):
        raise ValueError('mode 또는 arm_driver 값 오류')
    if mode and driver != 'auto':
        raise ValueError('mode와 기존 arm_driver를 함께 지정할 수 없습니다.')
    if mode == 'real' and context.environment.get('ROS_DOMAIN_ID') == '86':
        raise ValueError('시뮬레이션 도메인에서는 실물 모드를 시작할 수 없습니다.')
    if mode:
        driver = 'fake' if mode == 'sim' else 'none'
    elif driver == 'auto':
        driver = 'sim'
    start = LaunchConfiguration('start_master', default='auto').perform(context)
    master = mode != 'real' if start == 'auto' else IfCondition(start).evaluate(context)
    return mode, driver, master


def _setup(context):
    """런치 인자를 읽어 노드 목록을 만든다."""
    arms = [a for a in
            LaunchConfiguration('arms').perform(context).split(',') if a]
    mode, driver, master = _settings(context)
    if not arms or len(set(arms)) != len(arms) or not set(arms) <= BASES.keys():
        raise ValueError('arms에는 조리 팔 이름을 중복 없이 지정해 주세요.')
    wok_order = IfCondition(LaunchConfiguration('wok_order_sim')).evaluate(context)
    if wok_order and (not master or driver != 'fake' or sorted(arms) != sorted(BASES)):
        raise ValueError('wok_order_sim은 arm_driver:=fake 및 양팔이 필요합니다.')
    share = get_package_share_directory('frybot_arm')
    nodes = _simulation_env(share) if mode == 'sim' else []
    if mode == 'sim':
        arms.append(TRANSFER)
    urdf_path = os.path.join(
        get_package_share_directory('frybot_description'), 'jetcobot',
        'mycobot_280_pi.urdf')
    with open(urdf_path, encoding='utf-8') as f:
        urdf = f.read()
    # [수정 2026-12-04] 자세 파일의 base 에서 시작
    poses = os.path.join(get_package_share_directory('frybot_arm'),
                         'config', 'cook_arm_poses.yaml')
    start = {a: load_arm_config(poses, a)['base'] for a in BASES}
    if master:
        nodes.append(Node(
            package='frybot_arm', executable='master_controller',
            name='master_controller', output='screen',
            parameters=[{'arm_ids': ['cook_arm_a', 'cook_arm_b'],
                         'wok_order_sim': wok_order}]))
    # [수정 2026-12-01] 2단계: arm_driver 로 팔 노드를 고름. sim = 대역
    # arm_controller(키프레임 재생), fake = cook_arm_driver(가짜 팔, 자리
    # 표시 동작), none = 팔 노드를 띄우지 않음(실물 구동부는 팔 Pi 에서)
    for arm in arms if driver != 'none' else []:
        if driver == 'fake':
            params = {'arm_id': arm, 'backend': 'fake'}
            if mode == 'sim':
                params.update(named_motions=True, simulate_motion=True)
            if wok_order:
                # 20 Hz 웍 궤적의 표본 간격에 맞춰 가상 서보가 다음 목표를 따라간다.
                params['fake_move_sec'] = 0.05
            nodes.append(Node(
                package='frybot_arm', executable='cook_arm_driver',
                name='cook_arm_driver', namespace=arm, output='screen',
                parameters=[params]))
            continue
        nodes.append(Node(
            package='frybot_arm', executable='arm_controller',
            name='arm_controller', namespace=arm, output='screen',
            parameters=[{'arm_id': arm,
                         'start_pose_deg': [float(v) for v in start[arm]]}]))
    # 모델 표시: 두 팔 모두(노드가 없는 팔도 기본 자세로 보임)
    for arm, (x, y, yaw) in BASES.items():
        tf = [str(x), str(y), '0', str(yaw * 3.141592653589793 / 180)]
        nodes += [
            Node(package='robot_state_publisher',
                 executable='robot_state_publisher', namespace=arm,
                 parameters=[{'robot_description': urdf,
                              'frame_prefix': arm + '/', 'publish_frequency': 30.0}]),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name='base_tf', namespace=arm,
                 arguments=['--x', tf[0], '--y', tf[1], '--z', tf[2],
                            '--yaw', tf[3], '--frame-id', 'cook_cell',
                            '--child-frame-id', arm + '/g_base']),
        ]
    rviz = os.path.join(share, 'rviz', 'cook_cell.rviz')
    nodes.append(Node(package='rviz2', executable='rviz2',
                      arguments=['-d', rviz],
                      condition=IfCondition(LaunchConfiguration('rviz'))))
    return nodes


def generate_launch_description():
    """런치 설명을 만든다.

    Returns:
        arms(띄울 팔, 쉼표), rviz, arm_driver(sim | fake | none) 인자와
        노드를 담은 LaunchDescription([수정 2026-12-11] 작업 지시 48 E:
        config, cell_plan 인자 삭제).
    """
    return LaunchDescription([
        DeclareLaunchArgument('arms', default_value='cook_arm_a,cook_arm_b'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('mode', default_value='',
                              description='sim: 로컬 FakeBackend, real: 기존 Pi 드라이버 관찰'),
        DeclareLaunchArgument('start_master', default_value='auto',
                              description='auto: real에서만 Master를 추가 실행하지 않음'),
        DeclareLaunchArgument('arm_driver', default_value='auto'),
        DeclareLaunchArgument('wok_order_sim', default_value='false',
                              description='가짜 양팔로 볶음밥 주문에 웍질과 젓기를 포함'),
        OpaqueFunction(function=_setup)])
