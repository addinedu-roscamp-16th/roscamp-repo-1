"""서빙 팔 대역(시뮬·팔 없는 로봇): /<robot>/serving_arm/arm_job 을 받는 노드.

[수정 2026-12-01] 신규: Pinky Pro 구조처럼 위층(mobile_controller)은 늘 같은
액션(/<robot>/serving_arm/arm_job)으로 넘기고, 받는 쪽을 런치가 고른다.
  serving_arm:='' (기본)  이 노드(대역). 시간(duration)만 지나면 성공
  serving_arm:=real       serving_arm_driver(팔의 Pi, JetCobot 280 실물)
전에는 mobile_controller 안에 있던 대역과 같은 동작이다: duration(최소
0.2 s) 동안 피드백(phase=작업 이름, progress 0~1)을 내고 성공. 취소를 받으면
멈추고 CANCELED. 비상 정지는 mobile_controller 가 넘긴 목표를 취소해 전한다.
RViz 팔 모델(/<robot>/arm/joint_states)은 mobile_controller 가 이 피드백으로
그린다.

  ros2 run frybot_mobile serving_arm_sim --ros-args -p robot_id:=pinky1
"""
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.action import GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from frybot_interfaces.action import ArmJob

MIN_DURATION = 0.2   # 작업 하나의 최소 시간(초), 예전 대역과 같음
STEP_SEC = 0.05      # 피드백 주기(초)


class ServingArmSim(Node):
    """서빙 팔 대역: 작업을 duration 동안 진행한 뒤 성공으로 돌려준다."""

    def __init__(self) -> None:
        super().__init__('serving_arm_sim')
        self.rid = self.declare_parameter('robot_id', 'pinky1').value
        cb = ReentrantCallbackGroup()
        # 취소 콜백이 실행 중에도 돌도록 재진입 그룹 + 다중 스레드 실행기
        self.server = ActionServer(
            self, ArmJob, f'/{self.rid}/serving_arm/arm_job',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=cb)
        self.get_logger().info(
            f'{self.rid}: serving arm stand-in on '
            f'/{self.rid}/serving_arm/arm_job')

    def _execute(self, gh) -> ArmJob.Result:
        """작업 하나를 duration 동안 진행한다.

        Args:
            gh: 받은 목표의 핸들.

        Returns:
            성공이면 (True, 'OK'), 취소면 (False, 'CANCELED').
        """
        g = gh.request
        self.get_logger().info(f'{self.rid}: arm job {g.job} ({g.task_id})')
        t0, dur = time.time(), max(MIN_DURATION, g.duration)
        while rclpy.ok():
            if gh.is_cancel_requested:
                gh.canceled()
                return ArmJob.Result(success=False, reason='CANCELED')
            pr = (time.time() - t0) / dur  # 진행률(0~1)
            if pr >= 1.0:
                break
            gh.publish_feedback(ArmJob.Feedback(phase=g.job,
                                                progress=float(pr)))
            time.sleep(STEP_SEC)
        gh.succeed()
        return ArmJob.Result(success=True, reason='OK')


def main() -> None:
    """serving_arm_sim 노드를 띄운다."""
    rclpy.init()
    node = ServingArmSim()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
