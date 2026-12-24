"""FryBot with REAL AMRs, started from the central PC with one command:

  ros2 launch frybot_bringup real.launch.py map_id:=test_map_v001

Starts the central side (Web Service, Central Control, Task Manager) AND, over SSH, the robot side
(`ros2 launch frybot_mobile robot.launch.py`) on every robot registered in
frybot_bringup/config/registry/robots.yaml (address, user and password
per robot).
Ctrl-C stops both sides.
[수정 2026-12-18] 작업 지시 92: 등록부를 저장소의 config/registry/ 로 옮김
(사용자 결정, 비밀번호 포함). 그 파일이 없으면 예전
~/.config/frybot/robots.yaml.
[수정 2026-11-18] T-30: (옛 기록) 등록부는 저장소 밖에 뒀음.
없으면 관제만 뜨고 그 사실을 로그로 알림. 형식은 config/robots.example.yaml.
  robots:=N        [수정 2026-12-24] 등록부에서 켜진 로봇의 앞에서부터 N대
                   (전에는 늘 pinky1..N. default: every registered robot;
                   pinky1.. when nothing is registered or remote:=false)
  robots:=pinky1,pinky3   exactly these robots
  poses:=pinky1:A2,pinky3:W3   where each robot stands at start (roadmap node, optional :heading in degrees,
                   0 = +x): given to AMCL as the initial pose, so no RViz "2D Pose Estimate" is needed
                   [수정 2026-12-16] 작업 지시 67: 비우면(기본) 각 로봇이 자기
                   홈(roadmap homes)에서 벽을 보고 선 것으로 시작. 등록부
                   initial_pose 가 있는 로봇은 그 값. 실제 자리가 다르면 틀린
                   위치로 시작하므로 poses 를 주거나 poses:=auto(스캔으로
                   스스로 찾음, 예전 기본)
  remote:=false    do not touch the robots: start robot.launch.py on each Pinky by hand, as before
  rviz:=false      do not open the fleet RViz view. [수정 2026-11-17] 기본값을 true 로 바꿈: 실행할 때마다
                   런치에 든 모든 로봇의 전역·지역 코스트맵이 켜진 RViz 가 함께 뜸
  auto_home:=true  [수정 2026-11-20] T-48: 기본 false(이전 기본 true). 연결된
      로봇은 지금 자리에서 대기(사용자 요청). true 면 위치가 잡힌 로봇이 자기
      출발 노드(roadmap.json 의 homes, 대기 위치)로 한 번 스스로 이동함
      ([수정 2026-11-17]).
  prefer_yield:=false   let robots drive round each other as before instead of waiting / stepping aside
  bringup_stagger:=false  [수정 2026-12-18] 작업 지시 89: 로봇 프로그램을
                   예전처럼 한꺼번에 띄움. 기본(true)은 한 대씩: 앞 로봇의 상태
                   보고를 관제가 받거나 bringup_wait_sec(기본 60)초가 지나면
                   다음 로봇(세 대 동시 기동의 DDS 탐색 폭주를 나눔)
[수정 2026-11-17] B4: map_id 는 필수이며 실측 지도여야 함(비었거나 proto 이거나 없는 지도면 런치를 멈춤).
실물 조리 팔은 아래 cooking:=true(작업 지시 20)로 연결함.
  plan_overhead:=2.27  [수정 2026-11-18] W6: 계획의 구간 지연(초), 기본 0.0.
                   speed:=0.135 와 함께 쓰는 보정값은 실기기 확인 필요
  discovery:=subnet  [수정 2026-11-18] T-38: 기본 peers.
      peers: 로봇은 자기 안과 관제 PC 만 탐색하고, 관제 PC 는 로봇들을
      탐색 상대로 지정함(로봇끼리는 서로 탐색하지 않음).
      subnet: 예전처럼 같은 대역 전체를 탐색(로봇이 늘면 기동이 느려짐)
  rviz_wait:=true  [수정 2026-11-19] T-40: 기본 false(예전처럼 곧바로 띄움).
      true: 런치에 든 로봇이 모두 상태를 보고한 뒤(또는 rviz_wait_sec 초,
      기본 120 뒤)에 RViz 를 띄움. poses:= 가 없는 로봇이 있으면 초기
      자세를 RViz 에서 찍어야 하므로 기다리지 않음.
      실기기 시험(C4)에서 RViz 가 뜬 직후 상태 보고가 4~8초 끊겼고 그때
      로봇이 자동 홈 이동 중이었음. 그래서 기본으로 켜지 않음
  rviz_displays:=false  [수정 2026-11-19] 기본 true. false 면 RViz 왼쪽의
      Displays 창 없이 띄움(화면 녹화용). RViz 메뉴 Panels > Add New
      Panel > Displays 로 다시 열 수 있음
  serving_robots:=pinky1  [수정 2026-11-20] T-47: SERVE·COLLECT 를 맡길
      로봇(쉼표). 비우거나 all 이면 모든 로봇. 준 로봇이 런치에
      하나도 없으면 SERVE 를 거절
      [수정 2026-12-23] 기본 '' -> pinky2(쟁반이 pinky2 에 있음)
      [수정 2026-12-21] 작업 지시 95(T-154): 비웠을 때 등록부 mount 의
      로봇만 받던 것을 모든 로봇으로. mount 는 실물 팔이 올라간 로봇만 뜻함
      [수정 2026-12-01] 팔 작업을 받는 쪽은 로봇마다 robot.launch.py 가
      고름: 등록부 mount 로봇은 serving_arm:=real(팔 Pi 구동부), 나머지는
      서빙 팔 대역 serving_arm_sim 을 로봇에서 함께 띄움
  serving_arm_always_online:=false  [수정 2026-12-21] 작업 지시 95(T-154):
      기본 true. 로봇이 서빙 팔 OFFLINE 을 보고해도 관제가 대기(온라인)로
      봄. 실제 끊김은 이력에 SERVING_ARM_LINK 로 남음. false 면 예전처럼
      연결 안 됨·두절을 알리고 그 로봇에 SERVE·COLLECT 를 안 줌
  ceiling_camera:=false  [수정 2026-11-23] T-55: 기본 true. 관제 PC 의 천장
      카메라 노드(ceiling_locator)를 띄움. 로봇 자동 위치 추정이 모호하면
      후보 자리를 물어 봄(답하지 못하면 예전 규칙). 빈 바닥 기준 화면이
      있어야 답함(ceiling_tool reference). ceiling_device:= 기본은 천장 USB
      카메라의 by-id 경로(2026-12-01, 예전 /dev/video0 은 이 PC 의 내장
      웹캠). 내장 웹캠이면 판정하지 않음(CAMERA_FAIL). test_map_v06b 용
      기준 화면이 아직 없어 지금은 NO_REFERENCE 로 답함
      [수정 2026-11-23] T-57: false 면 로봇에도 localize_camera:=false 를
      넘겨, 모호할 때 카메라를 기다리지 않음(robot_remote 직접 기동은 켬)
  store:=true  [수정 2026-12-01] 작업 지시 21: 기본 false(예전과 같음).
      true 면 매장 기능(접수·주문·조리)을 켬: central_control·web_service
      store_ops(지도 roadmap.json 의 store 테이블로 접수·주문, 화면이 매장
      을 그림)와 아래 cooking 경로를 함께 켬. 손님·AI·조리 팔 대역과 손님
      시뮬레이터는 띄우지 않음(사람·실물이 대신)
  occupancy_guide:=true  [수정 2026-12-05] 작업 지시 28 10.3: 기본 false.
      true 면 central_control 이 TABLE_OCCUPANCY(자리 점유 카메라 착석
      인원)로 접수 배정(사람 있는 테이블 제외, 빈 테이블 우선)과 안내 전
      재확인을 함. 자리 점유 카메라는 로봇 위치 판정 카메라
      (ceiling_locator)와 다른 USB 카메라 Logitech C920(매장 위에서 테이블
      6개를 비스듬히 내려다봄, 판정은 tools/occupancy_lab).
      occupancy_gate:=true 는 회수·비우기 전 사람 없음 확인(따로 켬),
      occupancy_valid_sec:=5.0 은 관측 유효 시간(초). store:=true 일 때만 의미
  occupancy_camera:=true  [수정 2026-12-05] 작업 지시 33: 기본 false.
      [수정 2026-12-10] 작업 지시 43: true 이고 store:=true 면 송신기
      (frybot_ai occupancy_lab_sender)를 띄워 1초마다 tools/occupancy_lab
      판정(occupancy_lab_url, 기본 http://127.0.0.1:5174/api/monitor)을
      테이블별 TABLE_OCCUPANCY 로 central_control(:ai_http_port)에 보냄.
      occupancy_lab 자체는 띄우지 않음: tools/occupancy_lab/run_lab.sh 2 를
      따로 띄우고 브라우저 /setup·/setup/lab 에서 좌석 영역·빈 기준을 만듦.
      판정이 없는 의자가 있는 테이블은 보내지 않음(관제는 '모름'). 배정에
      쓰려면 occupancy_guide:=true 를 함께 줌. 예전 occupancy_device·
      occupancy_show·occupancy_show_geometry 인자는 지움(판정 화면은
      occupancy_lab 의 /live)
  occupancy_source:=oneview  [수정 2026-12-15] 작업 지시 55: 기본 lab.
      oneview 면 위 송신기가 occupancy_lab(C920) 대신 OneView 융합 판정
      (C920 + 천장 카메라, occupancy_oneview_url 기본
      http://127.0.0.1:5185)을 읽음. 둘 중 하나만 보냄. OneView 는 따로
      띄움(tools/occupancy_lab/oneview/scripts/table_pose_server.py, 5174 의
      /preview/C920·/preview/LKZC 영상이 있어야 함). 실기기 확인 필요
  guest_track_required:=false  [수정 2026-12-01] 작업 지시 21: 비우면(기본)
      로봇 런치 기본값(true: 손님 추적 값이 없으면 안내 구간을 출발하지
      않음). false 면 원격 기동한 로봇에 guest_track_required:=false 를 넘김
      (손님 추적 입력 없이 안내 시험)
  guest_follow_check:=false  [수정 2026-12-16] 작업 지시 67: 기본 true. false
      면 추적 값이 어떻게 오든(안 보임·오래됨·멂) 안내가 멈추지 않음. 비상
      정지·장애물·통행 허가는 그대로(시험용)
  person_stop:=true  [수정 2026-12-17] 작업 지시 76(T-137): 기본 false.
      true 면 안내가 아닌 임무(서빙·회수·홈 복귀·이동)로 전진할 때 앞
      카메라에 사람이 보이고 앞 라이다에 무엇이 가까우면 감속(앞끝 30 cm
      안)·정지(10 cm 안). 로봇 카메라 영상 송신과 AI 서버(guest_tracker)가
      있어야 동작하고, 없으면 쉼. 10초 넘게 서면 관리자 알람, 30초면
      NAV2_FAILED 로 경로를 돌려받아 다시 보냄. 실기기 확인 필요
  collision:=off|log|stop  [수정 2026-12-17] 작업 지시 82(T-140): 기본 log.
      로봇의 IMU·라이다로 외부 충돌을 판정함. log 는 로봇 로그에만 남김,
      stop 은 로봇이 바로 서고 사고(또는 충돌 확인 필요)로 등록됨. 기준값은
      추정이라 log 로 값을 모으기 전에는 stop 을 쓰지 않음. 실기기 확인 필요
  cooking:=true  [수정 2026-12-01] 작업 지시 20: 기본 false(예전과 같음).
      true 면 관제의 조리(COOK) 접수를 켜고(task_manager cooking, 볶음밥은
      양팔 조리 셀 공정), 관제 PC 에 Master Controller 를 띄움([수정
      2026-12-11] 작업 지시 47 C-10: cook_cell 파라미터는 지움). 팔
      구동부(cook_arm_driver)와 손목 카메라도 SSH 로 켬([수정 2026-12-22]
      전에는 팔 Pi 에서 사용자가 기동. 끄기 arm_drivers:=false). 이미 켜져
      있으면 그대로 두고, 런치를 끝내면 여기서 켠 것만 끔. 등록부의 켜진
      조리 팔(role cooking) 주소를 관제 PC 의 탐색 상대에 더함. 접수·주문
      (매장 기능)은 켜지 않음(COOK 은 /fms/submit_task 로 직접 접수)
  voice:=false  [수정 2026-12-15] 작업 지시 59: 기본 true(이전 false, 사용자
      결정 2026-12-15). false 면 음성·표정 안내를 끔. true 면 관제의 단계별 안내
      (/voice_event)와 관제 PC 스피커 재생(voice_player)을 켜고, 원격 기동한
      로봇에 expression:=true(LCD 표정·LED)를 넘김. 예전 voice_robot_id 인자는
      지움(모든 로봇의 단계를 로봇 이름과 함께 냄)
  imu:=false       [수정 2026-12-15] 작업 지시 60: 기본 true(사용자 결정
      2026-12-15). 로봇이 IMU 값(/<robot>/imu_raw)을 냄(기록용). false 면
      원격 기동한 로봇에 imu:=false 를 넘겨 끔
  admin_token:=<값>  [수정 2026-11-17] D6: 관제 PC 가 아닌 기기에서 관리자 명령을 보낼 때 쓰는 토큰.
                   비워 두면(기본) 관리자 명령은 관제 PC(localhost)에서만 받음
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
# [수정 2026-11-19] T-40: 로봇 온라인 뒤 RViz 시작에 씀
from launch.actions import LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

# [수정 2026-11-18] T-30: registry_notice 추가. T-38: static_peers 추가
# [수정 2026-11-20] T-47: serving_robots 추가
# [수정 2026-12-01] 작업 지시 20: cooking_arm_hosts 추가
# [수정 2026-12-22] cooking_arm_bringup 추가
from frybot_bringup.remote import (cooking_arm_bringup, cooking_arm_hosts,
                                   serving_arm_bringup,  # [수정 2026-12-22]
                                   fleet_rviz_config,
                                   pick_robots, registered,
                                   registry_notice, remote_bringup,
                                   start_poses, static_peers)
from frybot_control.layout import Graph
from frybot_control.map_catalog import PROTO_MAP_ID, map_ids


def setup(context):
    """런치 인자로 관제 PC 노드, 로봇 원격 기동, RViz 를 만든다.

    Args:
        context: 런치 컨텍스트.

    Returns:
        런치 액션 목록.

    Raises:
        ValueError: map_id 가 실측 지도가 아니거나, discovery 값이 틀리거나,
            로봇의 출발 노드(homes)가 지도에 없을 때.
    """
    # [수정 2026-12-05] 작업 지시 29 Q-6: E731 lambda 대입 → def
    def g(k):  # 런치 인자 값(문자열)
        return LC(k).perform(context)
    # remote:=false 면 원격 기동 없음(등록부는 로봇 이름에만 씀)
    reg = registered(g('robots_file')) if g('remote') != 'false' else {}
    # [수정 2026-12-24] pinky1 사용 불가: remote:=false 여도 로봇 이름은
    # 등록부에서 켜진 로봇으로 고름(전에는 pinky1 부터)
    robots = pick_robots(g('robots'), reg or registered(g('robots_file')))
    map_id = g('map_id')
    # [수정 2026-11-17] B4: 실측 지도가 아니면 아무것도 띄우지 않고 멈춤
    if not map_id or map_id == PROTO_MAP_ID or map_id not in map_ids():
        raise ValueError(
            'real.launch.py 에는 실측 지도가 필요합니다: '
            f'map_id:={map_id or "(없음)"} -> 쓸 수 있는 값: {map_ids()}')
    # [수정 2026-11-18] T-38: DDS 탐색 범위. peers 면 로봇끼리 탐색하지 않음
    discovery = g('discovery')
    if discovery not in ('peers', 'subnet'):
        raise ValueError(
            f'discovery:={discovery} 는 peers | subnet 중 하나여야 합니다.')
    for rid in robots:                         # every robot needs a start vertex on the map (raises if not)
        Graph(map_id).home_of(rid)
    # [수정 2026-11-20] T-47: SERVE·COLLECT 를 받을 로봇
    # [수정 2026-12-21] 작업 지시 95(T-154): 비면 등록부 mount 의 로봇만
    # 받던 것을 모든 로봇으로('all' 과 같음)
    serving = g('serving_robots')
    serving = '' if serving == 'all' else serving
    # [수정 2026-12-01] 작업 지시 20: 조리 팔 연결(관제 COOK + Master)
    # [수정 2026-12-01] 작업 지시 21: store:=true 면 cooking 도 켬
    store = g('store') == 'true'
    cooking = g('cooking') == 'true' or store
    cook_hosts = cooking_arm_hosts(g('robots_file')) if cooking else []
    # 관제 PC 노드: 지도 환경 변수, central_control, task_manager, web_service
    nodes = [
        SetEnvironmentVariable('FRYBOT_MAP_ID', map_id),
        Node(package='frybot_control', executable='central_control', output='screen',
             parameters=[{'run_id': g('run_id'), 'scenario': 'real', 'robot_ids': robots,
                          'ai_http_port': int(g('ai_http_port')),
                          # [수정 2026-12-15] 작업 지시 59: 단계별 안내
                          'voice': g('voice') == 'true',
                          # [수정 2026-12-17] 작업 지시 76: 사람 감속·정지
                          'person_stop': g('person_stop') == 'true',
                          # [수정 2026-12-01] 작업 지시 21: 매장 접수·주문
                          'store_ops': store,
                          # [수정 2026-12-05] 작업 지시 28 10.3: 자리 점유
                          'occupancy_guide': g('occupancy_guide') == 'true',
                          'occupancy_gate': g('occupancy_gate') == 'true',
                          'occupancy_valid_sec':
                              float(g('occupancy_valid_sec'))}]),
        Node(package='frybot_control', executable='task_manager', output='screen',
             parameters=[{'scheduler': g('scheduler'), 'planner': g('planner'), 'speed': float(g('speed')),
                          'guide_speed': float(g('guide_speed')), 'cook_time_scale': float(g('cook_time_scale')),
                          'robot_ids': robots, 'use_standby': g('standby') == 'true',
                          'prefer_yield': g('prefer_yield') == 'true',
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
                          # [수정 2026-11-20] T-47: 서빙 팔을 올린 로봇
                          'serving_robots': serving,
                          # [수정 2026-12-21] 작업 지시 95(T-154)
                          'serving_arm_always_online':
                              g('serving_arm_always_online') == 'true',
                          # [수정 2026-12-01] 작업 지시 20: COOK 접수와
                          # 볶음밥 양팔 셀 공정(cooking:=true 일 때만)
                          # [수정 2026-12-11] 작업 지시 47 C-10(T-109):
                          # task_manager cook_cell 파라미터 삭제(늘 셀 공정)
                          'cooking': cooking}]),
        # [수정 2026-11-17] D6: 실기기에서는 관리자 명령을 관제 PC 에서만,
        # 다른 기기는 admin_token 이 맞을 때만 받음
        Node(package='frybot_web', executable='web_service', output='screen',
             parameters=[{'port': int(g('web_port')), 'admin_local_only': True,
                          'admin_token': g('admin_token'),
                          # [수정 2026-12-01] 작업 지시 21: 매장 도면(store)
                          'store_ops': store}]),
    ]
    # [수정 2026-12-15] 작업 지시 59: 관제 PC 스피커
    if g('voice') == 'true':
        nodes.append(Node(package='frybot_voice', executable='voice_player',
                          output='screen'))
    # [수정 2026-11-23] T-55: 천장 카메라 후보 판정(실측 지도에서만, 이
    # 런치는 실측 지도 전용). 기준 화면이 없거나 카메라가 없으면 노드는
    # ok=false 로 답하고 로봇은 예전 규칙으로 감
    if g('ceiling_camera') == 'true':
        nodes.append(Node(
            package='frybot_control', executable='ceiling_locator',
            output='screen',
            parameters=[{'device': g('ceiling_device'),
                         'robot_ids': robots}]))
    # [수정 2026-12-05] 작업 지시 33: 자리 점유 카메라 판정·송신(매장
    # 기능을 켤 때만. 카메라가 없는 실행이 깨지지 않게 기본 끔)
    # [수정 2026-12-10] 작업 지시 43: occupancy_cam 대신 occupancy_lab
    # 송신기. occupancy_lab(자체 venv·브라우저 설정)은 런치가 띄우지 않음
    if g('occupancy_camera') == 'true':
        if store:
            # [수정 2026-12-15] 작업 지시 55: 송신기 입력 선택
            if g('occupancy_source') == 'oneview':
                msg = ('자리 점유(C920 + 천장 카메라): tools/occupancy_lab/'
                       'oneview/scripts/table_pose_server.py 를 따로 '
                       f"띄우세요({g('occupancy_oneview_url')})")
            else:
                msg = ('자리 점유: tools/occupancy_lab/run_lab.sh 2 를 '
                       f"따로 띄우세요(포트 5174, {g('occupancy_lab_url')})")
            nodes += [
                LogInfo(msg=msg),
                Node(package='frybot_ai', executable='occupancy_lab_sender',
                     output='screen',
                     arguments=['--source', g('occupancy_source'),
                                '--lab-url', g('occupancy_lab_url'),
                                '--oneview-url', g('occupancy_oneview_url'),
                                '--central-url',
                                f"http://127.0.0.1:{g('ai_http_port')}"
                                '/ai/result'])]
        else:
            nodes.append(LogInfo(msg='occupancy_camera:=true 는 store:=true '
                                     '일 때만 띄움(이번에는 안 띄움)'))
    # [수정 2026-12-01] 작업 지시 20: 조리 팔 Master Controller(양팔 셀).
    # 대역·모델은 띄우지 않음
    if cooking:
        nodes += [
            Node(package='frybot_arm', executable='master_controller',
                 name='master_controller', output='screen',
                 # [수정 2026-12-11] 작업 지시 47 C-10(T-109): Master 의
                 # cook_cell 파라미터 삭제(늘 셀 준비)
                 # [수정 2026-12-17] 작업 지시 71(T-134): 관제 신호 없이는
                 # 작업을 시작하지 않음
                 parameters=[{'arm_ids': ['cook_arm_a', 'cook_arm_b'],
                              'fms_required': True}]),
            LogInfo(msg='cooking: Master Controller 를 띄움. '
                        f'탐색할 조리 팔: {cook_hosts or "(등록부에 없음)"}')]
        # [수정 2026-12-22] 조리 팔 Pi 의 구동부도 AMR 처럼 관제가 켬(사용자 요청.
        # 전에는 현장에서 직접). 팔은 조리 작업이 와야 움직임
        if g('arm_drivers') == 'true' and g('remote') != 'false':
            nodes += cooking_arm_bringup(g('robots_file'))
        else:
            nodes.append(LogInfo(msg='조리 팔 구동부는 팔 Pi 에서 기동하세요'))
    # [수정 2026-12-22] 쓰는 로봇에 올린 접시 이송 팔(aa1f)의 구동부도 켬(사용자 요청).
    # 접시 싣기 명령은 AMR 이 도착한 뒤 관제 -> AMR -> 팔 로 감
    if g('arm_drivers') == 'true' and g('remote') != 'false':
        nodes += serving_arm_bringup(robots, g('robots_file'))
    # [수정 2026-11-18] T-30: remote 인데 등록부가 없으면 안내 로그
    if g('remote') != 'false':
        nodes += registry_notice(g('robots_file'))
    # [수정 2026-11-19] T-40: 출발 위치를 한 번만 계산해 아래 두 곳에서 씀
    # [수정 2026-12-16] 작업 지시 67: 비우면 홈에서 벽을 보는 자세
    poses = start_poses(g('poses'), map_id, robots, reg)
    if not g('poses').strip() and poses:
        nodes.append(LogInfo(msg='시작 자세(x y yaw): 홈에서 벽 쪽 '
                             f'{poses}. 실제 자리가 다르면 poses:= 로 주거나 '
                             'poses:=auto'))
    if reg:                                    # robot side of every registered robot, over SSH
        # [수정 2026-11-18] map:= 인자를 지움(사용자 결정). 다른 yaml 을
        # 끼우면 roadmap.json 과 지도 이미지가 어긋남. 필요하면 maps/ 에
        # 새 map_id 로 추가
        # [수정 2026-11-23] T-57: 천장 카메라를 끄면 로봇도 묻지 않게 함
        # (켜 두면 모호할 때마다 노드 생성 뒤 최대 35 s 를 기다림)
        extra = ([] if g('ceiling_camera') == 'true'
                 else ['localize_camera:=false'])
        # [수정 2026-12-01] 작업 지시 21: 손님 추적 없이 안내 시험
        if g('guest_track_required') in ('true', 'false'):
            extra.append(
                f"guest_track_required:={g('guest_track_required')}")
        # [수정 2026-12-16] 작업 지시 67: 동행 확인을 통째로 끔(끌 때만 넘김)
        if g('guest_follow_check') == 'false':
            extra.append('guest_follow_check:=false')
        # [수정 2026-12-17] 작업 지시 76(T-137): 사람 감속·정지(켤 때만
        # 넘김. 이 인자를 모르는 옛 로봇 코드와 섞여도 기본 실행은 그대로)
        if g('person_stop') == 'true':
            extra.append('person_stop:=true')
        # [수정 2026-12-17] 작업 지시 82(T-140): 기본(log)이면 넘기지 않음
        if g('collision') != 'log':
            extra.append(f'collision:={g("collision")}')
        # [수정 2026-12-15] 작업 지시 59: 로봇의 표정·LED. 패키지가 없는
        # 로봇은 건너뛰므로(robot.launch.py) 기동에 영향 없음
        if g('voice') == 'true':
            extra.append('expression:=true')
        # [수정 2026-12-15] 작업 지시 60: 로봇 런치의 기본이 켬이라 끌 때만 넘김
        if g('imu') != 'true':
            extra.append('imu:=false')
        # [수정 2026-12-18] 작업 지시 89: bringup_stagger:=true 면 한 대씩
        # (앞 로봇의 상태 보고 또는 bringup_wait_sec 초 뒤 다음 로봇)
        stagger_sec = (float(g('bringup_wait_sec'))
                       if g('bringup_stagger') == 'true' else 0.0)
        nodes += remote_bringup(robots, map_id, robots_file=g('robots_file'),
                                poses=poses,
                                discovery=discovery, extra_args=extra,
                                stagger_sec=stagger_sec)
    # [수정 2026-11-18] T-38: 관제 PC 노드가 로봇을 직접 찾도록 로봇
    # 주소를 탐색 상대로 지정(터미널에 있던 값은 앞에 유지). 노드보다
    # 먼저 적용되도록 FRYBOT_MAP_ID 바로 뒤에 넣음
    # [수정 2026-12-01] 작업 지시 20: cooking 이면 조리 팔 Pi 주소도 더함
    # (원격 기동이 없어도). 들여쓰기를 if reg 밖으로 옮김
    if discovery == 'peers' and (reg or cook_hosts):
        peers = ';'.join(x for x in [static_peers(robots, reg), *cook_hosts]
                         if x)
        nodes.insert(1, SetEnvironmentVariable('ROS_STATIC_PEERS', peers))
    if g('rviz') == 'true':  # fleet_rviz 중계 + rviz2
        # [수정 2026-11-19] rviz_displays:=false 면 Displays 창 없이 띄움
        config = fleet_rviz_config(
            robots, hide_displays=g('rviz_displays') == 'false')
        # [수정 2026-11-19] map_id 를 넘겨 로드맵(노드·통로)도 그리게 함
        views = [Node(package='frybot_bringup', executable='fleet_rviz',
                      output='screen', parameters=[{'robot_ids': robots,
                                                    'map_id': map_id}]),
                 Node(package='rviz2', executable='rviz2', output='screen',
                      arguments=['-d', str(config)])]
        # [수정 2026-11-19] T-40: RViz 를 로봇 온라인 뒤에 띄움. 실측 지도의
        # 로봇은 위치가 잡혀야 상태를 보고하므로, poses 가 없는 로봇이
        # 있으면(RViz 에서 초기 자세를 찍어야 함) 기다리지 않음
        no_pose = [rid for rid in robots if rid not in poses]
        if g('rviz_wait') != 'true':
            nodes += views
        elif no_pose:
            nodes += [LogInfo(msg=f'poses 가 없는 로봇 {no_pose}: RViz 를 '
                                  '기다리지 않고 바로 띄웁니다.')] + views
        else:
            waiter = Node(package='frybot_bringup', executable='wait_online',
                          output='screen',
                          parameters=[{'robot_ids': robots, 'timeout_sec':
                                       float(g('rviz_wait_sec'))}])

            def start_views(event, context):
                # 런치를 내리는 중(Ctrl-C)에 끝난 것이면 띄우지 않음
                return None if context.is_shutdown else views

            nodes += [waiter, RegisterEventHandler(OnProcessExit(
                target_action=waiter, on_exit=start_views))]
    from frybot_control.control_guard import lease, preflight
    domain = int(context.environment.get('ROS_DOMAIN_ID', '0'))
    context.frybot_real_lease = lease(domain, 'real_launch')
    preflight(domain)
    return nodes


def generate_launch_description():
    """실기기 런치 인자를 선언하고 setup 을 붙인다.

    Returns:
        LaunchDescription. 인자의 뜻은 모듈 docstring 과 README 참고.
    """
    # (인자 이름, 기본값) 목록
    # [수정 2026-12-09] 기본 플래너 sipp -> ccbs. T-103: CCBS 수정 뒤 가상 매장
    # 6조건·v07 30회 모두 --check 통과, 혼잡할 때 sipp 보다 빠름
    args = [('robots', ''), ('scheduler', 'min_cost_eta_rh'), ('planner', 'ccbs'), ('speed', '0.08'),
            ('guide_speed', '0.05'), ('cook_time_scale', '20.0'), ('standby', 'false'),
            ('run_id', ''), ('map_id', ''), ('web_port', '8080'), ('ai_http_port', '8100'),
            # [수정 2026-12-15] 작업 지시 59: voice_robot_id -> voice. 기본값
            # false -> true(사용자 결정 2026-12-15). 끄기: voice:=false
            ('voice', 'true'),
            # [수정 2026-12-15] 작업 지시 60: 로봇 IMU 값 발행(기본 켬)
            ('imu', 'true'),
            ('remote', 'true'), ('robots_file', ''), ('rviz', 'true'), ('prefer_yield', 'true'), ('poses', ''),
            # [수정 2026-11-20] T-48: auto_home 기본 false(이전 'true').
            # 연결된 로봇은 지금 자리에서 대기
            ('auto_home', 'false'), ('admin_token', ''),
            # [수정 2026-11-18] T-38: 로봇·관제의 DDS 탐색 범위
            ('discovery', 'peers'),
            # [수정 2026-11-19] T-40: RViz 를 로봇 온라인 뒤에 띄울지와
            # 기다리는 시간 제한(초). 실기기 시험(C4)에서 RViz 가 뜬 직후
            # 주행 중인 로봇의 상태 보고가 4~8초 끊겨 기본은 false
            ('rviz_wait', 'false'), ('rviz_wait_sec', '120'),
            # [수정 2026-11-19] false 면 RViz 의 Displays 창 없이 띄움(녹화용)
            ('rviz_displays', 'true'),
            # [수정 2026-11-18] W6: 계획의 구간 지연(초). 기본 0.0. 보정값
            # (plan_overhead:=2.27 speed:=0.135)은 실기기 확인 필요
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
            # 관제를 다시 켜도 "사고 종료" 전에는 풀리지 않음
            ('incident_file', '~/frybot_ws/runs/incidents.json'),
            # [수정 2026-12-17] 작업 지시 76(T-137): true 면 안내가 아닌
            # 임무의 전진 중 사람이 보이고 앞이 가까울 때 감속·정지(기본 꺼짐)
            ('person_stop', 'false'),
            # [수정 2026-12-17] 작업 지시 82(T-140): 외부 충돌 감지
            ('collision', 'log'),
            # [수정 2026-11-20] T-47: SERVE·COLLECT 를 받을 로봇(쉼표).
            # [수정 2026-12-21] 작업 지시 95(T-154): 비우면 모든 로봇(예전
            # 등록부 mount). 서빙 팔 OFFLINE 보고를 온라인으로 봄(기본 켬)
            # [수정 2026-12-23] 사용자: 쟁반이 pinky2 에 있어 기본을
            # '' (모든 로봇) -> 'pinky2' 로 바꿈. 쟁반을 옮기면 함께 바꿀 것
            ('serving_robots', 'pinky2'),
            ('serving_arm_always_online', 'true'),
            # [수정 2026-11-23] T-55: 천장 카메라 후보 판정 노드와 장치
            # [수정 2026-12-01] 작업 지시 24 F5: 천장 카메라 by-id 경로(예전
            # /dev/video0 은 이 PC 의 내장 웹캠)
            ('ceiling_camera', 'true'),
            ('ceiling_device',
             '/dev/v4l/by-id/usb-LKZC_USB_Camera_200901010001-video-index0'),
            # [수정 2026-12-01] 작업 지시 20: 조리 팔 연결(기본 꺼짐)
            ('cooking', 'false'),
            # [수정 2026-12-22] cooking(또는 store)일 때 조리 팔 Pi 의 구동부도 켬
            ('arm_drivers', 'true'),
            # [수정 2026-12-01] 작업 지시 21: 매장 기능(기본 꺼짐), 로봇의
            # 손님 추적 요구(비우면 로봇 런치 기본값)
            ('store', 'false'), ('guest_track_required', ''),
            # [수정 2026-12-16] 작업 지시 67: 안내 중 손님 동행 확인(기본 켬)
            ('guest_follow_check', 'true'),
            # [수정 2026-12-05] 작업 지시 28 10.3: 자리 점유(TABLE_OCCUPANCY)
            ('occupancy_guide', 'false'), ('occupancy_gate', 'false'),
            ('occupancy_valid_sec', '5.0'),
            # [수정 2026-12-05] 작업 지시 33: 자리 점유 카메라 판정·송신
            # (store:=true 일 때만)
            # [수정 2026-12-10] 작업 지시 43: occupancy_lab 주소. 장치·판정
            # 화면 인자(occupancy_device·occupancy_show·
            # occupancy_show_geometry)는 occupancy_cam 과 함께 지움
            ('occupancy_camera', 'false'),
            ('occupancy_lab_url', 'http://127.0.0.1:5174'),
            # [수정 2026-12-15] 작업 지시 55: 송신기 입력(lab·oneview),
            # OneView 융합 판정 주소
            ('occupancy_source', 'lab'),
            ('occupancy_oneview_url', 'http://127.0.0.1:5185'),
            # [수정 2026-12-18] 작업 지시 89: 로봇 프로그램 차례 기동(기본
            # 켬)과 한 대를 기다리는 상한(초). false 면 예전처럼 동시에
            ('bringup_stagger', 'true'), ('bringup_wait_sec', '60')]
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args] +
                             [OpaqueFunction(function=setup)])
