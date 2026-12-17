"""서빙 팔(JetCobot 280)의 Raspberry Pi 에서 띄우는 것: serving_arm_driver.

  ros2 launch frybot_mobile serving_arm.launch.py robot_id:=pinky1

  robot_id:=<pinky>   팔을 올린 AMR. 액션 이름이 /<pinky>/serving_arm/arm_job
  python:=<경로>      노드를 돌릴 Python. 기본은 pymycobot 이 설치된 가상 환경
                      (~/venv/jetcobot). 비우면 ros2 의 기본 Python 을 씀
  port, speed         직렬 포트, pymycobot 이동 속도(1~100)

[수정 2026-11-20] 신규. 팔 Pi 의 pymycobot 은 가상 환경에만 있어, ROS 설정을
불러온 셸에서 가상 환경의 Python 으로 모듈을 직접 실행함.
[수정 2026-12-01] 같은 액션을 받는 대역은 serving_arm_sim(팔 없는 로봇은
robot.launch.py 가, 시뮬은 sim.launch.py 가 띄움). 로봇 런치에
serving_arm:=real 을 줄 때만 이 런치의 구동부가 받음.
"""
import os

# [수정 2026-12-14] 작업 지시 54(T-122): 종료 때 구동부에 SIGINT 넘김
import signal

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_context import LaunchContext
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# [수정 2026-12-14] 작업 지시 54(T-122): 신규. 터미널이 있는 launch(ssh -tt
# 포함)는 Ctrl+C 로 꺼질 때 SIGINT 가 자식에게도 갔다고 보고 넘기지 않음
# (launch 의 send_sigint = not due_to_sigint or noninteractive). launch 에만
# SIGINT 를 보내면 구동부는 5 s 뒤 SIGTERM 까지 작업을 계속했음. 그 경우에만
# 여기서 넘김(frybot_arm cook_arm.launch.py 와 같음)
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
    """런치 인자를 읽어 serving_arm_driver 를 띄우는 액션을 만든다."""
    def g(key: str) -> str:
        return LaunchConfiguration(key).perform(context)

    params = {'robot_id': g('robot_id'), 'port': g('port'),
              'speed': int(g('speed')),
              # [수정 2026-12-17] 작업 지시 71(T-134): 관제 신호 필수
              'fms_required': g('fms_required') == 'true'}
    python = os.path.expanduser(g('python'))
    # python:= 를 비우면 보통의 ROS 노드로(ros2 의 기본 Python)
    # [수정 2026-12-14] 작업 지시 54(T-122): 두 경우 모두 forward_sigint
    if not python:
        proc = Node(package='frybot_mobile', executable='serving_arm_driver',
                    output='screen', parameters=[params])
        return [proc, forward_sigint(proc)]
    # 가상 환경 Python 으로 모듈을 직접 실행. 파라미터는 --ros-args -p 로
    args = []
    for key, value in params.items():
        args += ['-p', f'{key}:={value}']
    proc = ExecuteProcess(
        cmd=[python, '-m', 'frybot_mobile.serving_arm_driver', '--ros-args']
        + args, output='screen')
    return [proc, forward_sigint(proc)]


def generate_launch_description() -> LaunchDescription:
    """robot_id, port, speed, python 인자를 선언하고 setup 을 붙인다.

    Returns:
        LaunchDescription.
    """
    # [수정 2026-11-20] speed 기본 '60'(구동부 기본과 같게, 20 → 10 → 70
    # → 60)
    args = [('robot_id', 'pinky1'), ('port', '/dev/ttyJETCOBOT'),
            ('speed', '60'),
            # [수정 2026-12-17] 작업 지시 71(T-134): robot_remote 가 true 로
            # 줌(매장). 기본은 팔 단독 시험
            ('fms_required', 'false'),
            ('python', '~/venv/jetcobot/bin/python3')]
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args]
        + [OpaqueFunction(function=setup)])
