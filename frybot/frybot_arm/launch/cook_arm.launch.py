"""조리 팔의 Raspberry Pi 에서 띄우는 것: cook_arm_driver(실물 구동부).

  웍 팔 Pi 에서:   ros2 launch frybot_arm cook_arm.launch.py arm_id:=cook_arm_b
  보조 팔 Pi 에서: ros2 launch frybot_arm cook_arm.launch.py arm_id:=cook_arm_a

  arm_id:=<팔>       cook_arm_b(웍 팔, 그리퍼 없음) | cook_arm_a(보조 팔,
                     그리퍼 있음) | jetcobot_aa1f(AMR 접시 이송, 조리 셀과 독립)
                     config/cook_arm_poses.yaml 의 그 팔 구역을 씀
  backend:=<값>      pymycobot(실물, 기본) | fake(PC 확인용 가짜 팔)
  python:=<경로>     노드를 돌릴 Python. 기본은 pymycobot 이 설치된 가상 환경
                     (~/venv/mycobot, 젯코봇 도구 agent.py 가 먼저 쓰는 것과
                     같음). 비우면 ros2 의 기본 Python
  named_motions:=true  로봇에 저장된 MOTION_* 작업 허용 (기본 false)

[수정 2026-12-14] 기본 Python 을 ~/venv/jetcobot → ~/venv/mycobot 로(실제로
쓰던 환경, 젯코봇 도구와 같은 SDK). 가상 환경에 없는 yaml 등은 시스템
dist-packages 에서 찾도록 PYTHONPATH 끝에 붙임. 터미널과 무관하게 띄우려면
systemd/frybot-cook-arm@.service (사용자 서비스) 를 씀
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

# [수정 2026-12-14] 작업 지시 54(T-122): 종료 때 구동부에 SIGINT 넘김
import signal

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_context import LaunchContext
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROLES = {'cook_arm_b': '웍 팔', 'cook_arm_a': '보조 팔',
         'jetcobot_aa1f': 'AMR 접시 이송 팔'}
DIST = '/usr/lib/python3/dist-packages'   # [수정 2026-12-14]


def venv_site(python: str) -> list:
    """[수정 2026-12-21] 가상 환경 Python 의 site-packages 경로(없으면 빈 목록).

    aa85 튀김 C0001(10:11) COOK_CHECK_FAILED no_tag: PYTHONPATH 끝의 DIST 가 가상 환경
    site-packages 보다 앞서 시스템 cv2 4.6(ArucoDetector 없음)이 가상 환경 cv2 5.0 을 가림
    → 태그를 못 찾음(같은 사진을 가상 환경 cv2 로는 검출). DIST 앞에 넣으려고 구함.

    Args:
        python: 가상 환경 python 경로(예 ~/venv/mycobot/bin/python).

    Returns:
        list[str]: <venv>/lib/python3*/site-packages 중 있는 것.
    """
    import glob
    # 가상 환경 python 은 보통 /usr/bin/python3 로의 링크라 링크를 풀지 않음
    venv = os.path.dirname(os.path.dirname(os.path.abspath(python)))
    return sorted(glob.glob(os.path.join(venv, 'lib', 'python3*', 'site-packages')))


def has_cv2(site: str) -> bool:
    """[수정 2026-12-21] site-packages 에 cv2 가 있는지(폴더 cv2 또는 cv2*.so).

    Args:
        site: site-packages 경로.

    Returns:
        bool: 있으면 True.
    """
    import glob
    return (os.path.isdir(os.path.join(site, 'cv2'))
            or bool(glob.glob(os.path.join(site, 'cv2*.so'))))


def driver_pythonpath(path: str, python: str) -> str:
    """[수정 2026-12-21] 구동부 PYTHONPATH: 기존 경로 → (cv2 가 있는) 가상 환경 site-packages → DIST.

    [수정 2026-12-21 2차] aa1f PR #36 배포 확인(11:57, aa1f 탭 Pi 재현): aa1f 가상 환경에는
    cv2 가 없고 numpy 2.5.5 만 있음. 가상 환경을 DIST 앞에 두면 numpy 2 가 먼저 잡혀 시스템 cv2
    4.6(numpy 1.x 빌드) import 가 'numpy.core.multiarray failed to import' 로 실패
    → AA1F_VISION_UNAVAILABLE. 그래서 cv2 가 있는 가상 환경만 앞에 둠(aa85·aab4: venv cv2 5.0
    그대로, aa1f: 예전 순서 = DIST 의 numpy 1.26 + cv2 4.6).

    Args:
        path: 지금 PYTHONPATH(ROS 경로들).
        python: 가상 환경 python 경로.

    Returns:
        str: ':' 로 이은 경로.
    """
    parts = ([p for p in path.split(':') if p]
             + [s for s in venv_site(python) if has_cv2(s)] + [DIST])
    return ':'.join(parts)


# [수정 2026-12-14] 작업 지시 54(T-122): 신규. 터미널이 있는 launch(ssh -tt
# 포함)는 Ctrl+C 로 꺼질 때 SIGINT 가 자식에게도 갔다고 보고 넘기지 않음
# (launch 의 send_sigint = not due_to_sigint or noninteractive). launch 에만
# SIGINT 를 보내면(pkill -INT -f "ros2 launch ...", 12-14 실기기) 구동부는
# 5 s 뒤 SIGTERM 까지 자세를 계속 보냈음. 그 경우에만 여기서 넘김(구동부는
# 두 번 받아도 같게 처리)
def forward_sigint(proc) -> RegisterEventHandler:
    """Ctrl+C 로 launch 가 꺼질 때 proc 에 SIGINT 를 보낸다.

    Args:
        proc: ExecuteProcess 또는 Node 액션.

    Returns:
        OnShutdown 처리기를 등록하는 액션.
    """
    def send(event, context) -> None:
        details = proc.process_details
        if (getattr(event, 'due_to_sigint', False)
                and not context.noninteractive and details):
            try:
                os.kill(details['pid'], signal.SIGINT)
            except ProcessLookupError:
                pass

    return RegisterEventHandler(OnShutdown(on_shutdown=send))


def setup(context: LaunchContext) -> list:
    """런치 인자를 읽어 cook_arm_driver 를 띄우는 액션을 만든다."""
    def g(key: str) -> str:
        return LaunchConfiguration(key).perform(context)

    arm = g('arm_id')
    params = {'arm_id': arm, 'backend': g('backend'), 'port': g('port'),
              'speed': int(g('speed')),
              'named_motions': g('named_motions').lower() == 'true',
              # [수정 2026-12-17] 작업 지시 71(T-134): 관제 신호 필수
              # ([수정 2026-12-21] GitHub Pjt_1_20261219 fb8dc9c 에서 합침)
              'fms_required': g('fms_required') == 'true'}
    info = LogInfo(msg=f'cook_arm_driver: {arm} ({ROLES.get(arm, "?")}),'
                       f' backend {params["backend"]}')
    python = os.path.expanduser(g('python'))
    # [수정 2026-12-14] 작업 지시 54(T-122): 두 경우 모두 forward_sigint
    if not python or params['backend'] == 'fake':
        proc = Node(package='frybot_arm', executable='cook_arm_driver',
                    name='cook_arm_driver', namespace=arm,
                    output='screen', parameters=[params])
        return [info, proc, forward_sigint(proc)]
    args = ['-r', '__node:=cook_arm_driver', '-r', f'__ns:=/{arm}']
    for key, value in params.items():
        args += ['-p', f'{key}:={value}']
    # [수정 2026-12-14] 가상 환경 Python 이 ROS 쪽 yaml 등을 찾도록(뒤에 붙여
    # 가상 환경의 pymycobot 이 먼저 쓰임)
    # [수정 2026-12-21] 가상 환경 site-packages 를 DIST 앞에(시스템 cv2 4.6 이 가리지 않게)
    env = {'PYTHONPATH': driver_pythonpath(os.environ.get('PYTHONPATH', ''), python)}
    proc = ExecuteProcess(
        cmd=[python, '-m', 'frybot_arm.cook_arm_driver', '--ros-args']
        + args, output='screen', additional_env=env)
    return [info, proc, forward_sigint(proc)]


def generate_launch_description() -> LaunchDescription:
    """arm_id, backend, port, speed, python 인자를 선언하고 setup 을 붙인다.

    Returns:
        LaunchDescription.
    """
    args = [('arm_id', 'cook_arm_b'), ('backend', 'pymycobot'),
            ('port', '/dev/ttyJETCOBOT'), ('speed', '0'), ('named_motions', 'false'),
            # [수정 2026-12-17] 작업 지시 71(T-134): robot_remote 가 true 로
            # 줌(매장). 기본은 팔 단독 시험([수정 2026-12-21] GitHub 에서 합침)
            ('fms_required', 'false'),
            ('python', '~/venv/mycobot/bin/python3')]   # [수정 2026-12-14]
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args]
        + [OpaqueFunction(function=setup)])
