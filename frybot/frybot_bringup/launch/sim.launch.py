"""FryBot full system in the lightweight simulation.

  ros2 launch frybot_bringup sim.launch.py                       # RViz + all nodes
  ros2 launch frybot_bringup sim.launch.py planner:=sipp \
      scheduler:=fifo_nearest rviz:=false
  ([수정 2026-12-11] 작업 지시 48 F: 예시 planner cooperative_astar 삭제)

UIs:  http://localhost:8080 (reception / table / admin)   http://localhost:8090 (guest simulator)

[수정 2026-11-17] map_id:=<지도 이름> 으로 지도를 하나만 골라 띄움 (maps/ 의 폴더 이름)
  map_id:=proto          가상 매장 도면(기본값): 매장·손님·조리 팔까지 전부
  map_id:=test_map_v001  실측 지도: 관제 + 가상 로봇 + 그 지도만. 가상 매장용
                         노드와 화면은 띄우지 않음. 노드 간 이동만 지원.
                         지도에 store 키가 있으면(test_map_v06b·v07) 매장
                         노드도 띄움(store:=false 로 끔).

경량 시뮬레이션 전체(관제, 웹, 가상 로봇, 매장·손님·조리 팔 대역, RViz)를
한 번에 띄우는 런치. 로봇은 Nav2 없이 자세를 직접 움직임(drive:=kinematic).

[수정 2026-12-05] 작업 지시 33: 실물 자리 점유 카메라 값으로 시험
  sim_occupancy:=false occupancy_camera:=true
  [수정 2026-12-10] 작업 지시 43: 대역 ai_server 의 TABLE_OCCUPANCY 를 끄고
  tools/occupancy_lab 판정을 송신기(frybot_ai occupancy_lab_sender,
  occupancy_lab_url 기본 http://127.0.0.1:5174)로 보냄. occupancy_lab 은
  따로 띄움(tools/occupancy_lab/run_lab.sh 2). 시뮬 손님은 카메라에 보이지
  않음(착석 뒤 '사람 없음'으로 이용 종료될 수 있음)
  [수정 2026-12-15] 작업 지시 55: occupancy_source:=oneview 면 송신기가
  occupancy_lab 대신 OneView 융합 판정(C920 + 천장 카메라,
  occupancy_oneview_url 기본 http://127.0.0.1:5185)을 읽음. 기본 lab

[수정 2026-12-15] 작업 지시 59: voice(기본 true, 이전 false, 사용자 결정
  2026-12-15)면 관제의 단계별 안내 /voice_event 와 이 PC 의 voice_player 를
  함께 켬. voice:=false 면 둘 다 끔. 토픽으로 확인하려면
  ROS_DOMAIN_ID=74 ros2 topic echo /voice_event
"""
# [수정 2026-12-05] 작업 지시 29 11.5 B-7a: RViz 임시 폴더를 런치 종료 때 삭제
import atexit
import os
import re
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
# [수정 2026-12-10] 작업 지시 43: 자리 점유 안내 로그(LogInfo)
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

from frybot_arm.cooking import cooking_nodes
from frybot_bringup.sim_net import apply_sim_network
from frybot_bringup.urdf_tools import jetcobot_urdf, pinky_urdf
# [수정 2026-12-01] store_json: 실측 지도 매장 시뮬의 조리 팔 위치
from frybot_control.layout import COOK_ARMS, Graph, m, robot_ids, store_json
from frybot_control.map_catalog import PROTO_MAP_ID, map_ids, profile
from frybot_mobile.navigator import params_file
from frybot_mobile.navigator import serving_arm_sim_node

# RViz 에 그리는 AMR 위 서빙 팔(JetCobot) 모델의 축소 배율. 실제 크기로는
# 로봇 위에 실을 수 없어 0.3배로 표시함(조리 팔은 1.0배)
ARM_SCALE = 0.3


# [수정 2026-11-26] 서빙 팔 자세 연동: serving_arm 을 serving_robots 의 로봇에만
# 넘김. 이제 serving_arm:=real 인 로봇은 주행 전에 팔을 접는데(REST), 팔이 없는
# 로봇(예: pinky2)까지 real 이면 구동부가 없어 ARM_OFFLINE 으로 출발하지 못함.
# 실기기는 robot_remote 가 등록부 mount 의 로봇에만 real 을 줌(같은 방식)
# [수정 2026-12-01] 신규: 서빙 팔 대역 노드(받는 쪽을 런치가 고름)
def _serving_arm_sim_nodes(rid: str, mode: str) -> list:
    """로봇 하나의 서빙 팔 대역 노드 목록.

    Args:
        rid: 로봇 id.
        mode: 그 로봇에 넘기는 serving_arm 값('' 또는 'real').

    Returns:
        mode 가 '' 이면 serving_arm_sim 노드 하나, 아니면 빈 목록.
    """
    if mode:
        return []
    # [수정 2026-12-01] 작업 지시 24 mobile B-3: 노드 정의는
    # navigator.serving_arm_sim_node(robot.launch.py 와 같이 씀)
    return [serving_arm_sim_node(rid)]


def _serving_arm_for(rid: str, mode: str, serving_robots: str) -> str:
    """로봇 하나에 넘길 serving_arm 값.

    Args:
        rid: 로봇 이름.
        mode: 런치 인자 serving_arm('' 또는 'real').
        serving_robots: 런치 인자 serving_robots(쉼표 목록, '' 또는 'all').

    Returns:
        serving_robots 가 비었거나 'all' 이거나 rid 를 포함하면 mode, 아니면 ''.
    """
    names = {s.strip() for s in serving_robots.split(',') if s.strip()}
    if not names or 'all' in names or rid in names:
        return mode
    return ''


# [수정 2026-12-01] 작업 지시 24 mobile B-1: 실측 지도(measured_nodes)와
# 가상 매장(setup)에 두 벌 있던 로봇별 블록(파라미터까지 같았음)을 하나로
def _robot_nodes(rid, g, st, drive, speed, guide, pinky, arm_small) -> list:
    """로봇 하나의 제어기, 모델 표시 노드, 팔 장착 TF, 서빙 팔 대역.

    Args:
        rid: 로봇 id.
        g: 런치 인자 읽기 함수(이름 -> 문자열).
        st: use_sim_time 파라미터 dict.
        drive: 주행 방식(kinematic, nav2 등).
        speed: 일반 속도(m/s).
        guide: 안내 속도(m/s).
        pinky: Pinky URDF 문자열.
        arm_small: 축소 서빙 팔 URDF 문자열.

    Returns:
        launch_ros Node 목록.
    """
    nodes = []
    nodes += [
        # [수정 2026-11-18] P2(D2): 노드 이름 amr -> mobile_controller
        Node(package='frybot_mobile', executable='mobile_controller',
             name='mobile_controller', namespace=rid, output='screen',
             # [수정 2026-11-17] B3: 제어기 기본값이 실기기 값(nav2/tf)이
             # 되어 시뮬은 위치 추정원(gz)을 명시
             # [수정 2026-11-18] P1: base_frame 기본이 실기기 이름이 되어
             # 시뮬(공유 /tf)은 접두어 붙은 이름을 명시
             parameters=[{'robot_id': rid, 'drive': drive,
                          'pose_source': 'gz',
                          'base_frame': f'{rid}/base_footprint',
                          'speed': speed, 'guide_speed': guide,
                          # [수정 2026-12-17] 작업 지시 76: 사람 감속·정지
                          'person_stop': g('person_stop') == 'true',
                          # [수정 2026-11-20] 서빙 팔 실물 연결 시험
                          # [수정 2026-11-26] serving_robots 의 로봇만
                          'serving_arm': _serving_arm_for(
                              rid, g('serving_arm'),
                              g('serving_robots'))}, st]),
        Node(package='robot_state_publisher',
             executable='robot_state_publisher', namespace=rid,
             parameters=[{'robot_description': pinky,
                          'frame_prefix': rid + '/'}, st]),
        Node(package='robot_state_publisher',
             executable='robot_state_publisher', namespace=rid + '/arm',
             parameters=[{'robot_description': arm_small,
                          'frame_prefix': rid + '_arm/'}, st]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='arm_mount', namespace=rid,
             arguments=['--x', '0.0', '--y', '0', '--z', '0.105',
                        '--frame-id', rid + '/base_link',
                        '--child-frame-id', rid + '_arm/g_base']),
    ]
    # [수정 2026-12-01] 서빙 팔 대역 노드(제어기는 늘
    # /<rid>/serving_arm/arm_job 으로 넘김). serving_arm:=real 인 로봇은
    # 띄우지 않음(가짜·실물 구동부를 따로 띄워 시험)
    nodes += _serving_arm_sim_nodes(
        rid, _serving_arm_for(rid, g('serving_arm'),
                              g('serving_robots')))
    return nodes


# [수정 2026-11-20] D-17: 코스트맵 Map 표시 YAML 이 두 벌(들여쓰기만 다름)
# 있어 하나로 모음. 출력 문자열은 예전과 같음
def _costmap_map(name, topic, on, alpha, pad):
    """RViz Map(costmap) 표시 하나의 YAML 문자열.

    Args:
        name: 표시 이름.
        topic: 코스트맵 토픽.
        on: 처음부터 켤지 여부.
        alpha: 투명도.
        pad: 속성 줄 앞에 붙일 들여쓰기.

    Returns:
        'rviz_default_plugins/Map' 으로 시작하는 여러 줄 문자열.
    """
    flag = 'true' if on else 'false'
    body = [f'Name: {name}', f'Enabled: {flag}', f'Alpha: {alpha}',
            'Color Scheme: costmap', 'Draw Behind: false', 'Topic:',
            '  Depth: 1', '  Durability Policy: Transient Local',
            '  History Policy: Keep Last', '  Reliability Policy: Reliable',
            f'  Value: {topic}', 'Update Topic:', '  Depth: 5',
            '  Durability Policy: Volatile', '  History Policy: Keep Last',
            '  Reliability Policy: Reliable', f'  Value: {topic}_updates',
            'Use Timestamp: false', f'Value: {flag}']
    return 'rviz_default_plugins/Map\n' + ''.join(pad + b + '\n' for b in body)


def _nav2_displays(rid, show_global):
    """RViz group with what one robot's Nav2 sees and does: costmaps, footprint, lidar scan and the planned path.

    rid 는 로봇 이름, show_global 은 전역 코스트맵 표시를 처음부터 켤지.
    반환값은 rviz 설정 Displays 목록에 넣을 Group 항목 YAML 문자열.
    """
    # 그룹 안 항목(8칸 들여쓰기 "- Class:")으로 쓸 Map 표시 한 개
    # [수정 2026-11-20] D-17: 같은 YAML 을 _costmap_map 으로 만듦
    def cmap(name, topic, on, alpha):
        return '        - Class: ' + _costmap_map(name, topic, on, alpha,
                                                  ' ' * 10)
    return f"""rviz_common/Group
      Name: Nav2 {rid}
      Enabled: true
      Displays:
{cmap('local costmap (lidar)', f'/{rid}/local_costmap/costmap', True, 0.6)}{cmap('global costmap (map)', f'/{rid}/global_costmap/costmap', show_global, 0.35)}        - Class: rviz_default_plugins/Polygon
          Name: footprint
          Enabled: true
          Alpha: 1
          Color: 25; 25; 255
          Topic:
            Depth: 5
            Durability Policy: Volatile
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /{rid}/local_costmap/published_footprint
          Value: true
        - Class: rviz_default_plugins/LaserScan
          Name: scan
          Enabled: true
          Alpha: 1
          Color: 255; 0; 0
          Color Transformer: FlatColor
          Size (Pixels): 3
          Style: Points
          Topic:
            Depth: 5
            Durability Policy: Volatile
            History Policy: Keep Last
            Reliability Policy: Best Effort
            Value: /{rid}/scan
          Value: true
        - Class: rviz_default_plugins/Path
          Name: Nav2 plan
          Enabled: true
          Alpha: 1
          Color: 255; 0; 255
          Line Style: Billboards
          Line Width: 0.006
          Topic:
            Depth: 5
            Durability Policy: Volatile
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /{rid}/plan
          Value: true
"""


# [수정 2026-11-17] 실측 지도 시뮬의 전역 코스트맵 표시(실기기와 같은 토픽)
def _global_costmap_display(rid, on):
    """RViz 의 전역 코스트맵 표시 항목 하나를 만든다.

    Args:
        rid: 로봇 이름.
        on: 처음부터 켜 둘지 여부.

    Returns:
        rviz 설정의 Displays 목록에 넣을 문자열.
    """
    topic = f'/{rid}/global_costmap/costmap'
    # [수정 2026-11-20] D-17: 같은 YAML 을 _costmap_map 으로 만듦
    return _costmap_map(f'{rid} global costmap', topic, on, 0.45, ' ' * 6)


# [수정 2026-11-17] store, focus, costmaps 인자 추가: 실측 지도에서는 가상 매장
# 표시(Store 마커, 조리 팔)를 빼고, 시점을 그 지도 가운데로 옮기고, 로봇별
# 전역 코스트맵 표시를 넣음
def rviz_config(robots, nav2=False, store=True, focus=None, costmaps=False):
    """RViz config with one robot + serving-arm display per AMR (the file on disk holds pinky1's as the template).
    With Nav2 driving, a 'Nav2 <robot>' group per AMR shows its costmaps, footprint, scan and plan.
    store=False leaves out the displays of the virtual store (store markers, cooking arms);
    focus=(x, y) moves the view centre there.

    Args:
        robots: 로봇 이름 목록(pinky1..N).
        nav2: True 면 로봇마다 Nav2 표시 그룹을 넣음(drive:=nav2).
        store: False 면 가상 매장 표시(Store 마커, 조리 팔)를 뺌.
        focus: (x, y) 지도 좌표(m). 주면 RViz 시점 중심을 옮김.
        costmaps: True 면 로봇마다 전역 코스트맵 표시를 켜서 넣음.

    Returns:
        임시 폴더(frybot_rviz_*)에 쓴 sim_store.rviz 파일 경로.
    """
    # [수정 2026-11-18] P2: RViz 설정 이름 frybot.rviz -> sim_store.rviz
    src = open(os.path.join(get_package_share_directory('frybot_bringup'),
                            'rviz', 'sim_store.rviz')).read()
    # 최상위 Displays 항목(4칸 "- Class: ")마다 잘라서 로봇 표시만 바꿈.
    # base/arm: 파일의 pinky 표시·서빙 팔 표시를 pinky1 이름으로 바꾼 틀,
    # out 의 '@AMR@' 자리에 로봇별 표시를 나중에 끼움, tail: 버린 항목
    # 뒤에 이어져 있던 설정(다음 최상위 키)
    blocks = src.split('    - Class: ')
    out, base, arm, tail = [], None, None, ''
    for b in blocks:
        name = re.search(r'\n      Name: (\S+)', b)
        name = name.group(1) if name else ''
        # 로봇 몸체 표시: 첫 것만 틀로 쓰고, 그 자리에 '@AMR@' 하나만 남김
        if re.fullmatch(r'pinky\d+', name):
            base = base or b.replace(name, 'pinky1')
            if out[-1] != '@AMR@':
                out.append('@AMR@')
        # 서빙 팔 표시: 틀로만 쓰고 out 에는 넣지 않음
        elif re.fullmatch(r'pinky\d+_arm', name):
            arm = arm or b.replace(name[:-4], 'pinky1')
        elif not store and name in ('Store', 'cook_arm_a', 'cook_arm_b'):
            # 표시 항목(6칸 들여쓰기)만 버리고, 그 뒤에 이어진 설정은 남김
            lines = b.split('\n')[1:]
            rest = [k for k, ln in enumerate(lines)
                    if ln and not ln.startswith('      ')]
            if rest:
                tail += '\n'.join(lines[rest[0]:])
        else:
            out.append(b)
    # 로봇 몸체 표시 전부, 이어서 서빙 팔 표시 전부
    amr = [base.replace('pinky1', r) for r in robots] + [arm.replace('pinky1', r) for r in robots]
    if nav2:
        # 전역 코스트맵은 첫 로봇 것만 처음부터 켬
        amr += [_nav2_displays(r, i == 0) for i, r in enumerate(robots)]
    if costmaps:                               # 실기기 RViz 와 같이 모든 로봇 것을 켬
        amr += [_global_costmap_display(r, True) for r in robots]
    # 버린 매장 표시 뒤의 설정을 마지막 로봇 표시 뒤에 붙여 YAML 구조 유지
    amr[-1] += tail
    i = out.index('@AMR@')
    out[i:i + 1] = amr
    text = '    - Class: '.join(out)
    # 시점(Focal Point)의 X, Y 값만 바꿈
    if focus:
        text = re.sub(r'(Focal Point:\n\s+X: )\S+(\n\s+Y: )\S+',
                      lambda k: f'{k.group(1)}{focus[0]:.2f}{k.group(2)}{focus[1]:.2f}', text)
    # 실행마다 새 임시 폴더에 씀
    # [수정 2026-12-05] 작업 지시 29 11.5 B-7a(R16-45): 지우지 않던 폴더를
    # 런치 프로세스가 정상 종료할 때 atexit 로 지움(SIGKILL 이면 남음)
    folder = tempfile.mkdtemp(prefix='frybot_rviz_')
    atexit.register(shutil.rmtree, folder, ignore_errors=True)
    path = os.path.join(folder, 'sim_store.rviz')
    open(path, 'w').write(text)
    return path


# [수정 2026-11-17] 실측 지도 시뮬: 가상 매장용 노드(world, customer_ui,
# ai_server, 조리 팔)를 띄우지 않고 그 지도만 map_server 로 냄
def measured_nodes(map_id, robots, g, st):
    """실측 지도 한 장으로 도는 경량 시뮬의 노드 목록을 만든다.

    Args:
        map_id: maps/ 아래의 실측 지도 폴더 이름.
        robots: 로봇 이름 목록.
        g: 런치 인자 이름을 받아 값을 돌려주는 함수.
        st: 로봇 노드에 줄 시계 파라미터.

    Returns:
        런치 노드 목록.

    Raises:
        ValueError: 지도에 출발 노드가 없는 로봇이 있을 때.
    """
    graph = Graph(map_id)
    for rid in robots:                         # 출발 노드가 모자라면 여기서 멈춤
        graph.home_of(rid)
    drive, speed, guide = g('drive'), float(g('speed')), float(g('guide_speed'))
    # [수정 2026-12-01] 지도에 store(테이블·조리 팔)가 있고 store:=true(기본)
    # 면 매장 기능(접수·주문·조리·손님·AI 대역)을 함께 띄움. 실기기
    # (real.launch.py)는 기본 꺼짐이고 store:=true 면 store_ops 만 켬(대역
    # 노드는 띄우지 않음, 작업 지시 21).
    store = store_json(map_id) if g('store') == 'true' else None
    ops = store is not None
    # 관제 PC 쪽 노드: 업무 상태·기록, 임무 배정·경로·허가, 웹, 지도
    nodes = [
        # Central Control: 식당 상태, 실행 기록(runs/<run_id>)
        # [수정 2026-12-01] store_ops·vacant_sec(12-05 작업 지시 28 10.6 에서
        # qr_vacant_sec 를 바꾼 이름): 매장 시뮬 접수·주문
        Node(package='frybot_control', executable='central_control',
             output='screen',
             parameters=[{'run_id': g('run_id'),
                          'scenario': g('scenario_name'), 'robot_ids': robots,
                          'store_ops': ops,
                          'vacant_sec': float(g('vacant_sec')),
                          # [수정 2026-12-15] 작업 지시 59: 단계별 안내
                          'voice': g('voice') == 'true',
                          # [수정 2026-12-17] 작업 지시 76: 사람 감속·정지
                          'person_stop': g('person_stop') == 'true',
                          # [수정 2026-12-05] 작업 지시 28 10.3
                          **occupancy_params(g)}]),
        *voice_nodes(g),
        # Task Manager: 스케줄러·플래너·속도와 출발 노드 자동 이동 등
        Node(package='frybot_control', executable='task_manager', output='screen',
             parameters=[{'scheduler': g('scheduler'), 'planner': g('planner'), 'speed': speed, 'guide_speed': guide,
                          'robot_ids': robots, 'use_standby': g('standby') == 'true',
                          # [수정 2026-11-17] 실기기 런치와 같은 출발 노드
                          # 자동 이동(시뮬 로봇은 출발 노드에서 시작)
                          'auto_home': g('auto_home') == 'true',
                          # [수정 2026-11-18] W6: 계획 구간 지연(초)
                          'plan_overhead': float(g('plan_overhead')),
                          # [수정 2026-12-16] 작업 지시 66: 화면 동안 섬(초)
                          'guide_start_hold': float(g('guide_start_hold')),
                          'guide_arrive_hold': float(g('guide_arrive_hold')),
                          # [수정 2026-12-21] 작업 지시 93: 입구 회전
                          'greet_wait_sec': float(g('greet_wait_sec')),
                          'greet_turn_tol_deg': float(
                              g('greet_turn_tol_deg')),
                          # [수정 2026-12-17] 작업 지시 72: 먼저 보내기
                          'serve_lead_sec': float(g('serve_lead_sec')),
                          # [수정 2026-12-23] 작업 지시 99: 서빙 묶기
                          'tray_capacity': int(g('tray_capacity')),
                          # [수정 2026-12-23] 작업 지시 99 보충 2:
                          # bundle_wait_sec 삭제(사용자 결정
                          # "무조건 음식을 다 실어야 출발", 보충 1 기본 300초)
                          # [수정 2026-12-17] 작업 지시 76: 사람 감속·정지
                          'front_alarm_sec': (
                              10.0 if g('person_stop') == 'true' else 0.0),
                          # [수정 2026-12-17] 작업 지시 78(T-139): 재출발 음성을
                          # 기다리는 최대 시간(초), 사고 잠금 파일
                          'restart_voice_sec': (
                              2.0 if g('voice') == 'true' else 0.0),
                          'incident_file': g('incident_file'),
                          # [수정 2026-11-20] T-47: SERVE·COLLECT 를 받을
                          # 로봇(쉼표, 비면 모든 로봇)
                          'serving_robots': g('serving_robots'),
                          # [수정 2026-12-21] 작업 지시 95(T-154)
                          'serving_arm_always_online':
                              g('serving_arm_always_online') == 'true',
                          # [수정 2026-12-01] 매장 시뮬: COOK 받기, 조리
                          # 시간 축소
                          'cooking': ops,
                          'cook_time_scale': float(g('cook_time_scale'))}]),
        # Web Service(HTTP :8080) 는 아래 [수정] 주석 참고
        # [수정 2026-11-18] P1: web_service 기본이 실기기 값(관리자 명령은
        # 관제 PC 만)이 되어 시뮬은 예전 값을 명시
        Node(package='frybot_web', executable='web_service', output='screen',
             parameters=[{'admin_local_only': False,
                          # [수정 2026-11-18] P3: 매장 시뮬 상태 구독
                          'sim_world': True,
                          # [수정 2026-12-01] /api/layout 에 지도의 store
                          'store_ops': ops}]),
        # 실측 지도 이미지를 /map 으로 냄(RViz, 아래 전역 코스트맵이 받음)
        Node(package='nav2_map_server', executable='map_server', output='screen',
             parameters=[{'yaml_filename': profile(map_id)['yaml']}]),
    ]
    # [수정 2026-11-17] 로봇별 전역 코스트맵: 실기기와 같은 nav2_store.yaml 값
    # (지도 + inflation)과 같은 토픽 /<로봇>/global_costmap/costmap. 시뮬에
    # 맞춘 것은 좌표계 이름과 지도 토픽뿐. 라이다가 없어 지역 코스트맵은 없음
    managed = ['map_server']
    # 로봇마다 단독 전역 코스트맵 노드 하나(Nav2 나머지는 띄우지 않음)
    for rid in robots:
        nodes.append(Node(
            package='nav2_costmap_2d', executable='nav2_costmap_2d', name='global_costmap',
            namespace=f'{rid}/global_costmap', output='screen',
            parameters=[params_file(rid, True, measured=True),
                        {'robot_base_frame': f'{rid}/base_footprint', 'static_layer.map_topic': '/map'}]))
        managed.append(f'/{rid}/global_costmap/global_costmap')
    # map_server 와 코스트맵들을 활성화. bond_timeout 0 = 노드가 죽어도
    # 감시하지 않음
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
                      output='screen', parameters=[{'autostart': True, 'bond_timeout': 0.0, 'node_names': managed}]))
    # RViz 로봇 모델(Pinky, 축소한 서빙 팔)의 URDF 문자열
    pinky, arm_small = pinky_urdf(), jetcobot_urdf(ARM_SCALE)
    # 로봇마다 제어기 + 모델 표시용 robot_state_publisher 2개 + 팔 장착 TF
    for rid in robots:
        # [수정 2026-12-01] 작업 지시 24 mobile B-1: 로봇별 블록은 _robot_nodes
        nodes += _robot_nodes(rid, g, st, drive, speed, guide, pinky,
                              arm_small)
    if ops:
        nodes += store_nodes(store, g)
    # RViz 시점: 로드맵 노드들을 둘러싼 사각형의 가운데
    xs, ys = zip(*graph.nodes.values())
    focus = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
    # rviz:=true 일 때만. 전역 코스트맵 켬. 매장 표시는 매장 시뮬일 때만
    # [수정 2026-12-01] store=ops (전에는 항상 False)
    nodes.append(Node(
        package='rviz2', executable='rviz2', condition=IfCondition(LC('rviz')),
        arguments=['-d', rviz_config(robots, drive == 'nav2', store=ops,
                                     focus=focus, costmaps=True)]))
    return nodes


# [수정 2026-12-01] 신규: 실측 지도 매장 시뮬에 더하는 노드
def store_nodes(store: dict, g) -> list:
    """실측 지도 매장 시뮬에 더할 매장 대역 노드를 만든다.

    AI 서버 대역, 매장·손님(world), 손님 시뮬레이터 화면, 조리 팔 대역
    (frybot_arm cooking_nodes 그대로)과 조리 팔 모델·고정 TF.

    Args:
        store: layout.store_json() 결과(cook_arms 의 pos·yaw 를 씀).
        g: 런치 인자 이름을 받아 값을 돌려주는 함수.

    Returns:
        런치 노드 목록.
    """
    # [수정 2026-12-05] 작업 지시 28 10.3: ai_server 에 시험용 추가 착석 인원
    nodes = [ai_server_node(g)] + occupancy_camera_nodes(g)
    nodes += [Node(package='frybot_sim', executable=name, output='screen')
              for name in ('world', 'customer_ui')]
    nodes += cooking_nodes(tuple(COOK_ARMS),
                           undercooked_prob=float(g('undercooked_prob')),
                           # [수정 2026-12-11] 작업 지시 47 C-10(T-109)
                           play_time_scale=_cook_play_scale(g))
    arm_full = jetcobot_urdf(1.0)
    for arm_id in COOK_ARMS:
        arm = store['cook_arms'].get(arm_id)
        if not arm:
            continue
        x, y = arm['pos']
        nodes += [
            Node(package='robot_state_publisher',
                 executable='robot_state_publisher', namespace=arm_id,
                 parameters=[{'robot_description': arm_full,
                              'frame_prefix': arm_id + '/'}]),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name='base_tf', namespace=arm_id,
                 arguments=['--x', str(x), '--y', str(y), '--z', '0.0',
                            '--yaw', str(arm['yaw']), '--frame-id', 'map',
                            '--child-frame-id', arm_id + '/g_base']),
        ]
    return nodes


# [수정 2026-12-05] 작업 지시 28 10.3: 신규
def occupancy_params(g) -> dict:
    """central_control 의 자리 점유 파라미터(런치 인자 그대로).

    Args:
        g: 런치 인자 이름을 받아 값을 돌려주는 함수.

    Returns:
        occupancy_guide, occupancy_gate, occupancy_valid_sec.
    """
    return {'occupancy_guide': g('occupancy_guide') == 'true',
            'occupancy_gate': g('occupancy_gate') == 'true',
            'occupancy_valid_sec': float(g('occupancy_valid_sec'))}


# [수정 2026-12-05] 작업 지시 28 10.3: 신규
def ai_server_node(g) -> Node:
    """AI 서버 대역 노드(occupancy_extra 를 주면 시험용 추가 인원 파일).

    Args:
        g: 런치 인자 이름을 받아 값을 돌려주는 함수.

    Returns:
        런치 노드.
    """
    extra = g('occupancy_extra')
    args = ['--occupancy-extra', extra] if extra else []
    # [수정 2026-12-05] 작업 지시 33: sim_occupancy:=false 면 대역의
    # TABLE_OCCUPANCY 를 보내지 않음(실물 자리 점유 카메라 값과 섞이지 않게)
    if g('sim_occupancy') == 'false':
        args.append('--no-occupancy')
    return Node(package='frybot_sim', executable='ai_server', output='screen',
                arguments=args)


# [수정 2026-12-15] 작업 지시 59: 신규
def voice_nodes(g) -> list:
    """이 PC 의 음성 재생 노드(voice:=true 일 때).

    Args:
        g: 런치 인자 이름을 받아 값을 돌려주는 함수.

    Returns:
        런치 노드 목록(끄면 빈 목록).
    """
    if g('voice') != 'true':
        return []
    return [Node(package='frybot_voice', executable='voice_player',
                 output='screen')]


# [수정 2026-12-05] 작업 지시 33: 신규
# [수정 2026-12-10] 작업 지시 43: occupancy_cam 대신 occupancy_lab 송신기
def occupancy_camera_nodes(g) -> list:
    """자리 점유 송신 노드(occupancy_camera:=true 일 때).

    tools/occupancy_lab(포트 5174)의 판정을 TABLE_OCCUPANCY 로 보낸다.
    occupancy_lab 자체는 띄우지 않는다(자체 venv·브라우저 설정).

    Args:
        g: 런치 인자 이름을 받아 값을 돌려주는 함수.

    Returns:
        런치 노드 목록(끄면 빈 목록).
    """
    if g('occupancy_camera') != 'true':
        return []
    # [수정 2026-12-15] 작업 지시 55: 송신기 입력 선택(occupancy_source)
    if g('occupancy_source') == 'oneview':
        msg = ('자리 점유(C920 + 천장 카메라): tools/occupancy_lab/oneview/'
               'scripts/table_pose_server.py 를 따로 띄우세요('
               f"{g('occupancy_oneview_url')})")
    else:
        msg = ('자리 점유: tools/occupancy_lab/run_lab.sh 2 를 따로 '
               f"띄우세요(포트 5174, {g('occupancy_lab_url')})")
    return [LogInfo(msg=msg),
            Node(package='frybot_ai', executable='occupancy_lab_sender',
                 output='screen',
                 arguments=['--source', g('occupancy_source'),
                            '--lab-url', g('occupancy_lab_url'),
                            '--oneview-url', g('occupancy_oneview_url'),
                            '--central-url',
                            'http://127.0.0.1:8100/ai/result'])]


def setup(context):
    """런치 인자를 읽어 띄울 노드 목록을 만든다(OpaqueFunction 콜백).

    map_id 가 실측 지도면 measured_nodes 로 넘기고, proto(가상 매장)면
    매장·손님·AI 서버·조리 팔까지 포함한 목록을 만든다.

    Args:
        context: launch 의 LaunchContext(인자 값을 읽는 데 씀).

    Returns:
        런치 노드(액션) 목록.

    Raises:
        ValueError: map_id 가 없는 지도이거나, 실측 지도에 출발 노드가
            모자랄 때.
    """
    # g('이름'): 런치 인자 값을 문자열로 읽음
    # [수정 2026-12-05] 작업 지시 29 Q-6: E731 lambda 대입 → def
    def g(k):
        return LC(k).perform(context)
    # [수정 2026-11-17] A2: 통신 범위 설정을 sim_net 으로 옮김. 기본(net:=sim)은
    # 시뮬 전용 도메인이라 켜져 있는 Pinky 가 시뮬의 경로를 받지 않음
    apply_sim_network(g('net'), g('sim_domain'))
    # 주행 방식과 일반·안내 속도(m/s). 관제와 로봇에 같은 값을 줌
    drive, speed, guide = g('drive'), float(g('speed')), float(g('guide_speed'))
    # 로봇 쪽 노드에 붙일 시계 파라미터(use_sim_time)
    st = {'use_sim_time': g('sim_time') == 'true'}
    ROBOTS = robot_ids(g('robots'))            # robots:=N -> pinky1..pinkyN (cooking arms are fixed)
    # [수정 2026-11-17] 지도를 하나만 골라 띄움. 인자가 없으면 환경 변수
    # FRYBOT_MAP_ID, 그것도 없으면 가상 매장 도면(proto)
    map_id = g('map_id') or os.environ.get('FRYBOT_MAP_ID', '') or PROTO_MAP_ID
    # maps/ 에 없는 지도 이름이면 쓸 수 있는 값을 보여 주고 멈춤
    if map_id != PROTO_MAP_ID and map_id not in map_ids():
        raise ValueError(f'map_id:={map_id} 는 없는 지도입니다. '
                         f'쓸 수 있는 값: {[PROTO_MAP_ID] + map_ids()}')
    os.environ['FRYBOT_MAP_ID'] = map_id       # 아래 노드들이 이 값으로 지도를 고름
    # proto 가 아니면 실측 지도: 가상 매장 없는 구성으로 따로 만듦
    measured = map_id != PROTO_MAP_ID
    if measured:
        return measured_nodes(map_id, ROBOTS, g, st)
    # 가상 매장(proto): 관제 PC 노드 + 매장 대역(AI 서버, 매장·손님, 손님 UI)
    nodes = [
        # Central Control: vacant_sec = 자리 점유 카메라가 사람 없음을 본 뒤
        # 이용 종료까지(초). [수정 2026-12-05] 작업 지시 28 10.6:
        # qr_vacant_sec 에서 이름 바꿈(의자 QR 삭제)
        Node(package='frybot_control', executable='central_control', output='screen',
             parameters=[{'run_id': g('run_id'), 'scenario': g('scenario_name'),
                          'vacant_sec': float(g('vacant_sec')),
                          'robot_ids': ROBOTS,
                          # [수정 2026-12-15] 작업 지시 59: 단계별 안내
                          'voice': g('voice') == 'true',
                          # [수정 2026-12-17] 작업 지시 76: 사람 감속·정지
                          'person_stop': g('person_stop') == 'true',
                          # [수정 2026-12-05] 작업 지시 28 10.3
                          **occupancy_params(g)}]),
        *voice_nodes(g),
        # Task Manager: cook_time_scale = 조리 시간 축소 배율
        Node(package='frybot_control', executable='task_manager', output='screen',
             parameters=[{'scheduler': g('scheduler'), 'planner': g('planner'), 'speed': speed, 'guide_speed': guide,
                          'cook_time_scale': float(g('cook_time_scale')), 'robot_ids': ROBOTS,
                          'use_standby': g('standby') == 'true',
                          # [수정 2026-11-18] P1: auto_home 기본이 켬(실기기 값)이
                          # 되어 가상 매장은 예전 값(끔)을 명시
                          'auto_home': False,
                          # [수정 2026-11-18] W6: 계획 구간 지연(초)
                          # [수정 2026-12-16] 작업 지시 66: 화면 동안 섬(초)
                          'guide_start_hold': float(g('guide_start_hold')),
                          'guide_arrive_hold': float(g('guide_arrive_hold')),
                          # [수정 2026-12-21] 작업 지시 93: 입구 회전
                          'greet_wait_sec': float(g('greet_wait_sec')),
                          'greet_turn_tol_deg': float(
                              g('greet_turn_tol_deg')),
                          # [수정 2026-12-17] 작업 지시 72: 먼저 보내기
                          'serve_lead_sec': float(g('serve_lead_sec')),
                          # [수정 2026-12-23] 작업 지시 99: 서빙 묶기
                          'tray_capacity': int(g('tray_capacity')),
                          # [수정 2026-12-23] 작업 지시 99 보충 2:
                          # bundle_wait_sec 삭제(사용자 결정
                          # "무조건 음식을 다 실어야 출발", 보충 1 기본 300초)
                          # [수정 2026-12-17] 작업 지시 76: 사람 감속·정지
                          'front_alarm_sec': (
                              10.0 if g('person_stop') == 'true' else 0.0),
                          # [수정 2026-12-17] 작업 지시 78(T-139): 재출발 음성을
                          # 기다리는 최대 시간(초), 사고 잠금 파일
                          'restart_voice_sec': (
                              2.0 if g('voice') == 'true' else 0.0),
                          'incident_file': g('incident_file'),
                          'plan_overhead': float(g('plan_overhead'))}]),
        # [수정 2026-11-18] P1: web_service 기본이 실기기 값(관리자 명령은
        # 관제 PC 만)이 되어 시뮬은 예전 값을 명시
        Node(package='frybot_web', executable='web_service', output='screen',
             parameters=[{'admin_local_only': False,
                          # [수정 2026-11-18] P3: 매장 시뮬 상태 구독
                          'sim_world': True}]),
        # AI 서버 대역(UDP :9100 수신, 결과를 HTTP :8100 으로)
        # [수정 2026-12-05] 작업 지시 28 10.3: TABLE_OCCUPANCY 도 보냄
        ai_server_node(g),
        # [수정 2026-12-05] 작업 지시 33: 실물 자리 점유 카메라(기본 끔)
        *occupancy_camera_nodes(g),
        # 가상 매장·손님(/sim/world_state, RViz 마커)
        Node(package='frybot_sim', executable='world', output='screen'),
        # 손님 시뮬레이터 화면(HTTP :8090)
        Node(package='frybot_sim', executable='customer_ui', output='screen'),
    ]
    # RViz 모델: Pinky, 축소 서빙 팔(arm_small), 실제 크기 조리 팔(arm_full)
    pinky = pinky_urdf()
    arm_small, arm_full = jetcobot_urdf(ARM_SCALE), jetcobot_urdf(1.0)
    # 로봇마다 제어기 + 모델 표시용 robot_state_publisher 2개 + 팔 장착 TF
    for rid in ROBOTS:
        # [수정 2026-12-01] 작업 지시 24 mobile B-1: 로봇별 블록은 _robot_nodes
        nodes += _robot_nodes(rid, g, st, drive, speed, guide, pinky,
                              arm_small)
    # [수정 2026-11-17] 조리 팔은 frybot_sim 대신 frybot_arm 패키지
    # (Master Controller + Arm Controller A/B)
    nodes += cooking_nodes(tuple(COOK_ARMS),
                           undercooked_prob=float(g('undercooked_prob')),
                           # [수정 2026-12-11] 작업 지시 47 C-10(T-109)
                           play_time_scale=_cook_play_scale(g))
    # 조리 팔 모델 표시: 도면의 팔 위치(cm -> m)에 map 기준 고정 TF(180도 회전)
    for arm_id, info in COOK_ARMS.items():
        x, y = m(*info['pos_cm'])
        nodes += [
            Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=arm_id,
                 parameters=[{'robot_description': arm_full, 'frame_prefix': arm_id + '/'}]),
            Node(package='tf2_ros', executable='static_transform_publisher', name='base_tf', namespace=arm_id,
                 arguments=['--x', str(x), '--y', str(y), '--z', '0.0', '--yaw', '3.14159', '--frame-id', 'map',
                            '--child-frame-id', arm_id + '/g_base']),
        ]
    # rviz:=true 일 때만. 가상 매장 표시 포함
    nodes.append(Node(package='rviz2', executable='rviz2', condition=IfCondition(LC('rviz')),
                      arguments=['-d', rviz_config(ROBOTS, drive == 'nav2')]))
    return nodes


# [수정 2026-12-11] 작업 지시 47 C-10(T-109): sim_cook_time:=fast 일 때 대역
# 조리 팔의 키프레임 재생 배율(볶음밥 도구 동작 계획 약 87초 → 약 15초)
SIM_COOK_FAST_SCALE = 6.0


def _cook_play_scale(g) -> float:
    """sim_cook_time 인자 → 대역 팔 재생 배율.

    Args:
        g: 런치 인자 이름을 받아 값을 돌려주는 함수.

    Returns:
        real 이면 1.0, fast 면 SIM_COOK_FAST_SCALE.

    Raises:
        ValueError: real·fast 가 아닌 값.
    """
    mode = g('sim_cook_time')
    if mode not in ('real', 'fast'):
        raise ValueError(f'sim_cook_time:={mode!r} (real 또는 fast)')
    return 1.0 if mode == 'real' else SIM_COOK_FAST_SCALE


def generate_launch_description():
    """런치 인자를 선언하고 setup 을 OpaqueFunction 으로 붙인다.

    Returns:
        LaunchDescription(인자 선언 + setup).
    """
    # (인자 이름, 기본값). 뜻은 src/frybot/README.md 의 런치 인자 표.
    # auto_home 기본 true 는 실측 지도 시뮬에만 쓰이고, 가상 매장은
    # setup 에서 False 로 고정함
    # [수정 2026-12-09] 기본 플래너 sipp -> ccbs. T-103: CCBS 수정 뒤 가상 매장
    # 6조건·v07 30회 모두 --check 통과, 혼잡할 때 sipp 보다 빠름
    args = [('scheduler', 'min_cost_eta_rh'), ('planner', 'ccbs'), ('rviz', 'true'), ('drive', 'kinematic'),
            ('speed', '0.08'), ('guide_speed', '0.05'),
            ('cook_time_scale', '20.0'),
            # [수정 2026-12-11] 작업 지시 47 C-10(T-109): 볶음밥 셀 작업의 대역
            # 팔 재생 시간 real(계획 시간, 약 90초) / fast(약 15초)
            ('sim_cook_time', 'real'),
            # [수정 2026-12-05] 작업 지시 28 10.6: qr_vacant_sec -> vacant_sec
            ('vacant_sec', '8.0'),
            ('undercooked_prob', '0.25'), ('run_id', ''), ('standby', 'true'), ('sim_time', 'false'), ('scenario_name', 'interactive'),
            # [수정 2026-11-17] A2: net 기본값 lan -> sim (시뮬 전용 도메인
            # sim_domain). 시뮬의 관제와 /pinky1..3 이 실기기와 같은 도메인(73)에
            # 보이면 켜져 있는 Pinky 가 시뮬의 경로를 주행할 수 있음.
            # 다른 터미널의 ros2 명령은 export ROS_DOMAIN_ID=74 뒤에 실행
            ('robots', '3'), ('net', 'sim'), ('sim_domain', '74'), ('map_id', ''),
            ('auto_home', 'true'),
            # [수정 2026-12-15] 작업 지시 59: 단계별 음성 안내. 기본값
            # false -> true(사용자 결정 2026-12-15). 끄기: voice:=false
            ('voice', 'true'),
            # [수정 2026-11-18] W6: 계획의 구간 지연(초). 경량 시뮬의 로봇은
            # 지연 없이 움직이므로 0.0
            ('plan_overhead', '0.0'),
            # [수정 2026-12-16] 작업 지시 66: 안내 시작의 happy, 자리 도착
            # 문구를 보이는 동안 서 있는 시간(초). 0 이면 바로 움직임
            # [수정 2026-12-21] 작업 지시 93: 시작 3.5 -> 4.5(happy 3.4초 +
            # 문구 1초 + 전달 지연). 입구 옆 자리를 기다리는 상한(초)과,
            # 손님 쪽에서 이만큼(도) 넘게 벗어났으면 도는 기준
            ('guide_start_hold', '4.5'), ('guide_arrive_hold', '2.0'),
            ('greet_wait_sec', '10.0'), ('greet_turn_tol_deg', '25.0'),
            # [수정 2026-12-17] 작업 지시 72: 음식이 완성되기 몇 초 전에 서빙
            # 로봇을 조리대 옆으로 보낼지. 0 = 완성된 뒤(기본). 켜면 SERVE 의
            # 생성·배정 시각이 완성 시각보다 앞서게 됨(팀 DB 협의 필요)
            ('serve_lead_sec', '0.0'),
            # [수정 2026-12-23] 작업 지시 99: 같은 주문의 접시를 한 로봇이 몇
            # 개까지 함께 싣는지(1 = 묶지 않음, 기본)
            # [수정 2026-12-23] 작업 지시 99 보충 2:
            # bundle_wait_sec 삭제(사용자 결정
            # "무조건 음식을 다 실어야 출발", 보충 1 기본 300초)
            # [수정 2026-12-23] 사용자 결정: 기본 1 -> 2(묶기 켬)
            ('tray_capacity', '2'),
            # [수정 2026-12-17] 작업 지시 78(T-139): 사고 잠금을 저장할 파일.
            # '' = 저장 안 함(시뮬의 사고가 실기기 잠금으로 남지 않게)
            ('incident_file', ''),
            # [수정 2026-12-17] 작업 지시 76(T-137): true 면 안내가 아닌
            # 임무의 전진 중 사람이 보이고 앞이 가까울 때 감속·정지(기본 꺼짐)
            ('person_stop', 'false'),
            # [수정 2026-11-20] '' = 서빙 팔 대역, real = 팔 작업을
            # /<로봇>/serving_arm/arm_job 으로 넘김(가짜 서버로 시험)
            ('serving_arm', ''),
            # [수정 2026-11-20] T-47: 실측 지도 시뮬에서 SERVE·COLLECT 를
            # 받을 로봇(쉼표). 비우면 모든 로봇(예전 동작)
            ('serving_robots', ''),
            # [수정 2026-12-21] 작업 지시 95(T-154): 서빙 팔 OFFLINE 보고를
            # 온라인(대기)으로 봄. false = 예전처럼 알람·배정 제외
            ('serving_arm_always_online', 'true'),
            # [수정 2026-12-01] 실측 지도에 store 가 있으면 매장 기능을 켬.
            # false 면 예전 구성(노드 간 이동만)
            ('store', 'true'),
            # [수정 2026-12-05] 작업 지시 28 10.3: 자리 점유 기반 안내
            # (occupancy_guide), 회수·비우기 전 확인(occupancy_gate), 관측
            # 유효 시간(초), 시험용 추가 착석 인원 JSON 파일(ai_server)
            ('occupancy_guide', 'false'), ('occupancy_gate', 'false'),
            ('occupancy_valid_sec', '5.0'), ('occupancy_extra', ''),
            # [수정 2026-12-05] 작업 지시 33: 대역 ai_server 의 자리 점유
            # 송신(기본 true = 예전과 같음), 실물 자리 점유 카메라 판정·송신
            # (기본 끔)
            # [수정 2026-12-10] 작업 지시 43: 송신기는 occupancy_lab_sender,
            # occupancy_lab 주소 인자. 장치·판정 화면 인자(occupancy_device·
            # occupancy_show·occupancy_show_geometry)는 occupancy_cam 과
            # 함께 지움
            ('sim_occupancy', 'true'), ('occupancy_camera', 'false'),
            ('occupancy_lab_url', 'http://127.0.0.1:5174'),
            # [수정 2026-12-15] 작업 지시 55: 송신기 입력(lab·oneview),
            # OneView 융합 판정 주소
            ('occupancy_source', 'lab'),
            ('occupancy_oneview_url', 'http://127.0.0.1:5185')]
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args] + [OpaqueFunction(function=setup)])
