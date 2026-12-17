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

ROLES = {'cook_arm_b': '웍 팔', 'cook_arm_a': '보조 팔'}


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
              # [수정 2026-12-17] 작업 지시 71(T-134): 관제 신호 필수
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
    proc = ExecuteProcess(
        cmd=[python, '-m', 'frybot_arm.cook_arm_driver', '--ros-args']
        + args, output='screen')
    return [info, proc, forward_sigint(proc)]


def generate_launch_description() -> LaunchDescription:
    """arm_id, backend, port, speed, python 인자를 선언하고 setup 을 붙인다.

    Returns:
        LaunchDescription.
    """
    args = [('arm_id', 'cook_arm_b'), ('backend', 'pymycobot'),
            ('port', '/dev/ttyJETCOBOT'), ('speed', '0'),
            # [수정 2026-12-17] 작업 지시 71(T-134): robot_remote 가 true 로
            # 줌(매장). 기본은 팔 단독 시험
            ('fms_required', 'false'),
            ('python', '~/venv/jetcobot/bin/python3')]
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args]
        + [OpaqueFunction(function=setup)])
