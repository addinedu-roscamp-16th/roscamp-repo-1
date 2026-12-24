"""Launch actions that start the registered robots over SSH.

See robot_remote.py and the registry config/registry/robots.yaml.
[수정 2026-12-18] 작업 지시 92: 등록부를 저장소(config/registry/)로 옮김.
[수정 2026-11-18] P2: 등록부 위치를 실제 경로로(예전 config/robots.yaml).
"""
# [수정 2026-12-05] 작업 지시 29 11.5 B-7a: RViz 임시 폴더를 런치 종료 때 삭제
import atexit
import os
import shutil

# [수정 2026-12-18] 작업 지시 89: 차례 기동(time, 사건 처리, wait_online 노드)
import time

from ament_index_python.packages import get_package_prefix
from launch.actions import ExecuteProcess, LogInfo
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

from .robot_remote import load_arms
from .robot_remote import load_registry
from .robot_remote import registry_file
from .robot_remote import registry_missing


def registered(robots_file=''):
    """Enabled robots of the registry, {} when there is no usable registry."""
    try:  # 등록부가 없거나(OSError) 형식 오류(ValueError)면 빈 dict
        return load_registry(robots_file)
    except (OSError, ValueError):
        return {}


# [수정 2026-11-18] T-30: remote 기동인데 등록부가 없으면 아무 말 없이
# 관제만 뜨던 것을, 같은 동작에 안내 로그를 남기도록 함
def registry_notice(robots_file: str = '') -> list:
    """등록부가 없을 때 런치에 넣을 안내 로그를 돌려준다.

    Args:
        robots_file: 런치의 robots_file 인자.

    Returns:
        등록부가 있으면 빈 목록, 없으면 LogInfo 하나가 든 목록.
    """
    missing = registry_missing(robots_file)
    if not missing:
        return []
    return [LogInfo(msg=missing + ' -> 로봇 쪽은 기동하지 않음')]


# [수정 2026-12-21] 작업 지시 95(T-154): serving_robots() 삭제. 서빙을 맡길
# 로봇의 기본값이 등록부 mount 에서 모든 로봇으로 바뀌어 쓰는 곳이 없음


# [수정 2026-12-01] 작업 지시 20: 신규. 관제 PC 가 탐색할 조리 팔 Pi
def cooking_arm_hosts(robots_file: str = '') -> list:
    """등록부에서 켜진 조리 팔(role cooking)의 주소를 돌려준다.

    real.launch.py cooking:=true 가 관제 PC 의 탐색 상대(ROS_STATIC_PEERS)에
    더한다(Master 와 팔 Pi 의 cook_arm_driver 가 서로 보이게).

    Args:
        robots_file: 런치의 robots_file 인자. 비우면 기본 위치.

    Returns:
        주소 목록(팔 이름 순). 등록부나 arms 구역이 없거나 읽지 못하면 빈
        목록.
    """
    try:
        arms = load_arms(robots_file)
    except (OSError, ValueError):
        return []
    return [str(cfg['host']) for _, cfg in sorted(arms.items())
            if cfg.get('role') == 'cooking']


# [수정 2026-12-22] 신규(사용자 요청): AMR 처럼 조리 팔 구동부도 관제가 켬
def cooking_arm_bringup(robots_file: str = '') -> list:
    """켜진 조리 팔마다 구동부를 켜는 프로세스(robot_remote --arm-driver)를 만든다.

    팔을 움직이지는 않는다. 런치를 끝내면 여기서 켠 구동부만 끈다.

    Args:
        robots_file: 런치의 robots_file 인자. 비우면 기본 위치.

    Returns:
        런치 동작 목록. 등록부에 조리 팔이 없으면 안내 로그 하나.
    """
    try:
        arms = load_arms(robots_file)
    except (OSError, ValueError):
        arms = {}
    names = [n for n, cfg in sorted(arms.items()) if cfg.get('role') == 'cooking']
    if not names:
        return [LogInfo(msg='등록부에 조리 팔(role: cooking)이 없어 구동부를 켜지 않음')]
    return _arm_processes(names, robots_file)


# [수정 2026-12-22] 신규(사용자 요청): 접시 이송 팔(aa1f)도 관제가 켬
def serving_arm_bringup(robots: list, robots_file: str = '') -> list:
    """쓰는 로봇에 올린 서빙 팔(등록부 mount)마다 구동부를 켜는 프로세스를 만든다.

    팔을 움직이지는 않는다. 명령은 AMR 이 전달하고 관제는 켜기만 한다.

    Args:
        robots: 이번에 쓰는 로봇 이름.
        robots_file: 런치의 robots_file 인자. 비우면 기본 위치.

    Returns:
        런치 동작 목록. 해당하는 팔이 없으면 빈 목록.
    """
    try:
        arms = load_arms(robots_file)
    except (OSError, ValueError):
        return []
    return _arm_processes([n for n, cfg in sorted(arms.items())
                           if cfg.get('role', 'serving') == 'serving'
                           and set(robots) & set(cfg.get('mounts', ()))], robots_file)


def _arm_processes(names: list, robots_file: str) -> list:
    """팔마다 robot_remote --arm-driver 프로세스 하나."""
    exe = os.path.join(get_package_prefix('frybot_bringup'), 'lib', 'frybot_bringup', 'robot_remote')
    extra = ['--robots-file', robots_file] if robots_file else []
    # 끌 때 정지를 3번(회당 25초)까지 시도할 시간
    return [ExecuteProcess(cmd=[exe, n, '--arm-driver', *extra], name=f'arm_{n}',
                           output='screen', emulate_tty=True,
                           sigterm_timeout='90', sigkill_timeout='10') for n in names]


def pick_robots(arg, reg):
    """이번 런치에 쓸 로봇 이름을 고른다.

    Args:
        arg: 런치 인자 robots. 'pinky2,pinky3' 은 그 로봇들, '2' 는 등록부에서
            켜진 로봇의 앞에서부터 2대, 빈 값은 켜진 로봇 전부.
        reg: registered() 가 돌려준 등록부. 비었으면 '2' 는 pinky1..pinky2.

    Returns:
        로봇 이름 목록.

    Raises:
        ValueError: 숫자가 1 보다 작거나 켜진 로봇보다 많을 때.
    """
    from frybot_control.layout import robot_ids
    arg = arg.strip()  # 런치 인자 robots 의 값
    if arg and not arg.isdigit():  # 'pinky1,pinky3': 적은 이름 그대로
        return [s.strip() for s in arg.split(',') if s.strip()]
    # [수정 2026-12-24] pinky1 사용 불가: robots:=2 가 꺼 둔 pinky1 을
    # 고르지 않게, 등록부가 있으면 켜진 로봇의 앞에서부터 N대
    if arg and reg:
        if not 1 <= int(arg) <= len(reg):
            raise ValueError(f'robots:={arg}: 등록부에서 켜진 로봇은 '
                             f'{len(reg)}대입니다({", ".join(reg)})')
        return list(reg)[:int(arg)]
    if arg:  # 등록부 없음: pinky1..pinkyN (범위 밖이면 ValueError)
        return robot_ids(arg)
    return list(reg) or robot_ids(1)  # 빈 값: 등록부 전부, 없으면 pinky1


# [수정 2026-11-19] hide_displays 추가: 화면 녹화용으로 왼쪽 Displays 창
# 없이 띄움 (RViz 메뉴 Panels > Add New Panel > Displays 로 다시 열 수 있음).
# 설정의 "Hide Left Dock" 은 창이 뜨기 전에 적용돼 듣지 않아 쓰지 않음
def fleet_rviz_config(robot_ids, hide_displays: bool = False):
    """RViz config for exactly these robots, made from rviz/fleet.rviz (which is written for pinky1 and pinky2):
    one display group per robot (global / local costmap, footprint, model) and one "2D Pose Estimate" tool per robot
    (in robot order) that publishes on /<robot>/initialpose for that robot's AMCL.

    Args:
        robot_ids: 표시할 로봇 이름 목록.
        hide_displays: True 면 왼쪽 Displays 창 없이 띄운다.

    Returns:
        만든 설정 파일의 경로.
    """
    import tempfile
    from ament_index_python.packages import get_package_share_directory
    # 원본 설정(rviz/fleet.rviz)을 문자열로 읽어 로봇 수만큼 늘림
    # [수정 2026-11-18] P2: RViz 설정 이름 fleet_real.rviz -> fleet.rviz
    text = open(os.path.join(get_package_share_directory('frybot_bringup'),
                             'rviz', 'fleet.rviz')).read()
    # 자르는 기준 줄: mark = 로봇별 표시 그룹의 시작, tail_mark = 그룹 뒤
    # MarkerArray 표시의 시작, tools = 도구 목록의 시작
    mark, tail_mark, tools = '  - Class: rviz_common/Group\n', '  - Class: rviz_default_plugins/MarkerArray\n', '  Tools:\n'
    head, rest = text.split(mark, 1)  # head: 첫 그룹 앞(공용 표시)
    group = mark + rest.split(mark, 1)[0]  # 첫 그룹(pinky1)을 틀로 씀
    tail = tail_mark + text.split(tail_mark, 1)[1]  # 원본의 다른 그룹은 버림
    # 로봇마다 /<rid>/initialpose 로 내는 2D Pose Estimate 도구 하나씩
    pose = ''.join(f'  - Class: rviz_default_plugins/SetInitialPose\n    Covariance x: 0.02\n    Covariance y: 0.02\n'
                   f'    Covariance yaw: 0.03\n    Topic:\n      Depth: 5\n      Durability Policy: Volatile\n'
                   f'      History Policy: Keep Last\n      Reliability Policy: Reliable\n'
                   f'      Value: /{rid}/initialpose\n' for rid in robot_ids)
    # 도구는 Tools 목록 끝('  Views:' 바로 앞)에 넣고, head 의
    # /pinky1/map(실측 지도 표시)은 첫 로봇 이름으로 바꿈
    before, after = tail.split(tools, 1)
    out = head.replace('pinky1', robot_ids[0]) + ''.join(group.replace('pinky1', rid) for rid in robot_ids) + \
        before + tools + after.replace('  Views:\n', pose + '  Views:\n', 1)
    # Panels 목록의 유일한 항목(Displays 창)을 빈 목록으로 바꿈
    if hide_displays:
        out = out.replace('Panels:\n- Class: rviz_common/Displays\n'
                          '  Name: Displays\n', 'Panels: []\n', 1)
    # [수정 2026-12-05] 작업 지시 29 11.5 B-7a: 지우지 않던 임시 폴더를
    # 런치 프로세스(real·fleet_rviz)가 정상 종료할 때 atexit 로 지움
    folder = tempfile.mkdtemp(prefix='frybot_fleet_rviz_')
    atexit.register(shutil.rmtree, folder, ignore_errors=True)
    path = os.path.join(folder, 'fleet.rviz')
    with open(path, 'w') as stream:
        stream.write(out)
    return path


# [수정 2026-12-16] 작업 지시 67: 값이 비면 홈에서 벽을 보는 자세(사용자
# 결정). 'auto' 는 예전 빈 값과 같음(로봇이 스스로 위치를 찾음)
def home_poses(map_id: str, robot_ids: list, reg: dict) -> dict:
    """각 로봇이 자기 홈에서 벽을 보고 선 자세를 만든다.

    Args:
        map_id: 지도 이름.
        robot_ids: 이번 런치에 든 로봇 이름.
        reg: 등록부. 로봇 항목의 initial_pose(launch_args 안도)가 있으면 그
            값이 우선이라 만들지 않는다.

    Returns:
        {로봇: 'x y yaw'}(m, m, rad).

    Raises:
        ValueError: 홈이 없거나 벽 쪽을 정할 수 없을 때(Graph.home_yaw).
    """
    from frybot_control.layout import Graph
    graph, out = Graph(map_id), {}
    for rid in robot_ids:
        cfg = reg.get(rid) or {}
        if (cfg.get('initial_pose')
                or (cfg.get('launch_args') or {}).get('initial_pose')):
            continue
        x, y = graph.nodes[graph.home_of(rid)]
        out[rid] = f'{x:.3f} {y:.3f} {graph.home_yaw(rid):.3f}'
    return out


def start_poses(arg, map_id, robot_ids=(), reg=None):
    """런치 인자 poses 를 로봇별 시작 자세(AMCL 초기 자세)로 바꾼다.

    Args:
        arg: 'pinky1:A2,pinky3:W3:90'(로봇:노드[:방향(도, 0 = +x)]). 적지
            않은 로봇은 스스로 위치를 찾음. '' 는 홈에서 벽을 보는 자세
            (home_poses), 'auto' 는 모두 스스로 찾음.
        map_id: 지도 이름.
        robot_ids: 이번 런치에 든 로봇(arg 가 빌 때만 씀).
        reg: 등록부(arg 가 빌 때만 씀).

    Returns:
        {로봇: 'x y yaw'}(m, m, rad).

    Raises:
        ValueError: 형식이 틀리거나 지도에 없는 노드일 때.
    """
    if not arg.strip():
        return home_poses(map_id, robot_ids, reg or {})
    if arg.strip() == 'auto':
        return {}
    import math
    from frybot_control.layout import Graph
    out = {}
    graph = Graph(map_id)
    for item in arg.split(','):
        if not item.strip():
            continue
        parts = item.strip().split(':')
        # '로봇:노드[:방향(도)]'. 노드는 이 지도의 로드맵에 있어야 함
        if len(parts) < 2 or parts[1] not in graph.nodes:
            raise ValueError(f'poses: "{item}" must be robot:node[:heading_deg] with a node of the map')
        x, y = graph.nodes[parts[1]]
        yaw = math.radians(float(parts[2])) if len(parts) > 2 else 0.0
        # 'x y yaw'(m, m, rad): robot.launch.py 의 initial_pose 형식
        out[parts[0]] = f'{x:.3f} {y:.3f} {yaw:.3f}'
    return out


# [수정 2026-11-18] T-38: 관제 PC 가 탐색 상대로 삼을 로봇 주소 목록
def static_peers(robot_ids: list, reg: dict) -> str:
    """관제 PC 의 ROS_STATIC_PEERS 값을 만든다.

    Args:
        robot_ids: 이번 런치에 든 로봇 이름.
        reg: load_registry 가 돌려준 등록부.

    Returns:
        터미널에 있던 ROS_STATIC_PEERS 값 뒤에 등록된 로봇의 host 를
        ';' 로 이은 문자열. 없으면 빈 문자열.
    """
    hosts = [str(reg[rid]['host']) for rid in robot_ids if rid in reg]
    old = os.environ.get('ROS_STATIC_PEERS', '')  # 터미널의 기존 값은 앞에 둠
    return ';'.join(([old] if old else []) + hosts)


# [수정 2026-11-18] map_yaml 인자(--map)를 지움(사용자 결정). 다른 yaml 을
# 끼우면 roadmap.json 과 지도 이미지가 어긋남. 필요하면 maps/ 에 새 map_id
# 로 추가
# [수정 2026-11-18] T-38: discovery 인자를 robot_remote 에 넘김
# [수정 2026-11-23] T-57: extra_args(robot.launch.py 인자 '키:=값' 목록)를
# 모든 로봇에 --arg 로 넘김. real.launch 의 ceiling_camera:=false 용
# [수정 2026-12-18] 작업 지시 89: stagger_sec 추가(0 보다 크면 한 대씩)
def remote_bringup(robot_ids, map_id='', robots_file='', poses=None,
                   discovery='peers', extra_args=(), stagger_sec=0.0):
    """One SSH bring-up process per robot.

    Ctrl-C on the launch stops the robots too.
    stagger_sec 가 0 보다 크면 세 대를 한꺼번에 띄우지 않고 stagger() 로
    한 대씩 띄운다(앞 로봇이 상태를 보고하거나 stagger_sec 초가 지나면 다음).
    """
    # 로봇마다 robot_remote <rid> 프로세스 하나(robot_remote.up). 등록부에
    # 없는 로봇은 기동하지 않고 손으로 띄우라는 로그만 남김
    reg = registered(robots_file)
    exe = os.path.join(get_package_prefix('frybot_bringup'), 'lib', 'frybot_bringup', 'robot_remote')
    acts = []
    steps = []  # [수정 2026-12-18] 작업 지시 89: (로봇, 기동 동작) 순서
    for rid in robot_ids:
        if rid not in reg:
            acts.append(LogInfo(msg=f'{rid} is not in {registry_file(robots_file)}: start it on the robot by hand'))
            continue
        cmd = [exe, rid]
        if map_id:
            cmd += ['--map-id', map_id]
        if robots_file:
            cmd += ['--robots-file', robots_file]
        if poses and rid in poses:  # poses:= 로 준 출발 자세를 AMCL 초기 자세로
            cmd += ['--arg', f'initial_pose:={poses[rid]}']
        cmd += ['--discovery', discovery]
        for arg in extra_args:
            cmd += ['--arg', arg]
        # sigterm_timeout 100초: 종료 신호 뒤 robot_remote 가 로봇 쪽
        # 스택 정지를 재시도(최대 4회, 회당 22초 제한)할 시간을 줌
        acts.append(ExecuteProcess(cmd=cmd, name=f'remote_{rid}', output='screen', emulate_tty=True,
                                   sigterm_timeout='100', sigkill_timeout='20'))
        steps.append((rid, acts[-1]))
    # [수정 2026-12-18] 작업 지시 89: 차례 기동이면 기동 프로세스만 사슬로
    if stagger_sec > 0 and len(steps) > 1:
        notes = [a for a in acts if not isinstance(a, ExecuteProcess)]
        return notes + stagger(steps, stagger_sec)
    return acts


# [수정 2026-12-18] 작업 지시 89: 신규. 세 대 동시 기동의 DDS 탐색 폭주를
# 나누려고(86: 기동 중 PC→로봇 바이트의 97 % 가 탐색) 한 대씩 띄움
def wait_online_node(rid: str, wait_sec: float) -> Node:
    """로봇 한 대가 상태를 보고하거나 wait_sec 이 지나면 끝나는 노드.

    Args:
        rid: 기다릴 로봇.
        wait_sec: 상한(초). 넘으면 경고를 남기고 끝남(wait_online).

    Returns:
        wait_online 노드 동작.
    """
    return Node(package='frybot_bringup', executable='wait_online',
                name=f'wait_online_{rid}', output='screen',
                parameters=[{'robot_ids': [rid],
                             'timeout_sec': float(wait_sec)}])


def stagger(steps: list, wait_sec: float, waiter=wait_online_node) -> list:
    """기동 동작을 한 대씩 이어지게 묶는다.

    로봇을 띄운 뒤 waiter(그 로봇)가 끝나면 다음 로봇을 띄운다. 기본
    waiter 는 관제가 그 로봇의 상태 보고(/fleet/robot_status)를 처음 받을
    때 끝난다. mobile_controller 가 준비돼 상태를 내기 시작한 때라서 Nav2·
    위치 추정까지 올라온 뒤다. 런치를 내리는 중이면 다음 로봇을 띄우지 않음.

    Args:
        steps: [(로봇 이름, 그 로봇의 기동 동작), ...] 띄울 순서.
        wait_sec: 한 대를 기다리는 상한(초).
        waiter: (로봇, 상한) -> 끝나면 다음으로 넘어갈 프로세스 동작.

    Returns:
        런치에 넣을 동작 목록(첫 로봇 것. 나머지는 사건 처리로 이어짐).
    """
    total = len(steps)

    def chain(i: int) -> list:
        rid, act = steps[i]
        out = [LogInfo(msg=f'차례 기동 {i + 1}/{total}: {rid} 시작 '
                           f'({time.strftime("%H:%M:%S")})'), act]
        if i + 1 == total:
            return out
        wait = waiter(rid, wait_sec)

        def go_next(event, context):
            # Ctrl-C 로 런치를 내리는 중에 끝난 것이면 다음을 띄우지 않음
            return None if context.is_shutdown else chain(i + 1)
        return out + [wait, RegisterEventHandler(OnProcessExit(
            target_action=wait, on_exit=go_next))]
    return chain(0) if steps else []
