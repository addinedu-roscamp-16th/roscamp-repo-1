"""FrybotArm Controller: 조리 팔 한 대 (A 치킨 / B 웍).

ArmJob 액션(/<arm_id>/arm_job)을 받아 팔을 움직이고, Camera Streamer 로
AI 서버에 영상을 보냅니다. 작업은 FrybotArm Master Controller 가 넘겨줍니다.

이 노드는 대역입니다(실물은 cook_arm_driver): 작업 시간 동안 관절
애니메이션만 내보내고(/<arm_id>/joint_states), 팔 A 는 가상의 튀김기도
맡아 카메라 프레임에 바구니의 '황금색 비율'을 실어 보냅니다.

[수정 2026-11-17] frybot_sim/cook_arm_node.py 를 옮겨 옴 (동작은 같음).
취소는 아래 키프레임 하위 작업만 받습니다.
[수정 2026-12-01] import 에 math, CancelResponse, GoalResponse,
choreography 추가. 양팔 조리 셀: params_json 에 keyframes 가 있는 하위
작업(Master Controller 가 보냄)은 키프레임을 관절 공간 직선 보간으로
재생하고 취소를 받습니다(취소되면 그 자리에 멈춤). keyframes 가 없는
기존 작업은 예전과 같습니다(애니메이션, 취소 거절).
"""
# [수정 2026-12-11] 작업 지시 48 C(T-113): params_json 은 job_params 로 읽어
# json 을 직접 쓰지 않음(import json 삭제)
# [수정 2026-12-23] RECOVER_PLAN 답(PLAN JSON)을 쓰려고 json 을 다시 씀
import json
import math
import os
import random
import time

from ament_index_python.packages import PackageNotFoundError
from ament_index_python.packages import get_package_share_directory

import rclpy
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.action import GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
import yaml

from frybot_interfaces.action import ArmJob
from frybot_interfaces.msg import ArmStatus

from frybot_arm import job_params
from frybot_arm.core import joint_motion
from frybot_arm.arm_motion import JOINTS, REST, arm_pose
from frybot_arm.arm_motion import cook_status_state
from frybot_arm.camera_streamer import CameraStreamer
# [수정 2026-12-11] 작업 지시 48 E(T-115): choreography 삭제로 cell_types
from frybot_arm.cell_types import first_segment_sec
from frybot_arm.cell_types import interpolate

# [수정 2026-12-01] 키프레임 재생 주기(초)와 관절값 발행 최소 간격(초)
_PLAY_SEC = 0.02
_PLAY_PUB_SEC = 1.0 / 30.0
# 첫 키프레임까지 지금 자세에서 움직일 때 쓰는 관절 속도(도/초)
_FIRST_SPEED_DPS = 40.0


# [수정 2026-12-11] 작업 지시 47 C-10(T-109): 신규
def _load_base(path: str, arm_id: str) -> list:
    """자세 파일에서 그 팔의 대기 자세(base, 라디안)를 읽는다.

    Args:
        path: cook_arm_poses.yaml 경로. 비우면 설치된 frybot_arm 의 파일.
        arm_id: 팔 이름.

    Returns:
        관절 6개(라디안). 파일·항목이 없으면 휴식 자세 REST.
    """
    try:
        if not path:
            path = os.path.join(get_package_share_directory('frybot_arm'),
                                'config', 'cook_arm_poses.yaml')
        with open(path, encoding='utf-8') as fh:
            data = yaml.safe_load(fh) or {}
        base = ((data.get('arms') or {}).get(arm_id) or {}).get('base')
    except (PackageNotFoundError, OSError, yaml.YAMLError):
        base = None
    if not base or len(base) != 6:
        return list(REST)
    return [math.radians(float(v)) for v in base]


class ArmController(Node):
    """조리 팔 한 대의 Arm Controller + Camera Streamer."""

    def __init__(self) -> None:
        super().__init__('arm_controller')
        p = self.declare_parameter
        # arm_id: 팔 이름(cook_arm_a | cook_arm_b). 토픽·액션 이름과 보고에 씀
        # undercooked_prob: 튀김이 덜 익어 나올 확률(튀김기 대역)
        self.arm_id = p('arm_id', 'cook_arm_a').value
        self.p_under = p('undercooked_prob', 0.25).value
        # 지금 관절값과 작업 이름('IDLE' = 쉬는 중), 그 작업의 임무 id
        self.q, self.job = list(REST), 'IDLE'
        # [수정 2026-12-01] start_pose_deg: 시작 자세(도). 비면 휴식 자세
        # (양팔 조리 셀 런치가 웍 팔 0도, 오른팔 대기 자세를 줌)
        start = list(p('start_pose_deg', [0.0]).value)
        if len(start) == 6:
            self.q = [math.radians(v) for v in start]
        self.task_id = ''
        self.basket = None                 # dict(task, t0, need)
        # [수정 2026-12-11] 작업 지시 47 C-10(T-109): play_time_scale = 키프레임
        # 재생 속도 배율(1 = 계획 시간 그대로 real, sim_cook_time:=fast 는 더
        # 크게). 대기 자세(base) = 자세 파일(poses_file, 비우면 설치된
        # config/cook_arm_poses.yaml)의 그 팔 base(도). RECOVER 가 여기로 감
        # (실물 구동부와 같은 자세라 관제의 재시도 전 대기 자세 확인과 맞음)
        self.play_scale = max(0.1, float(p('play_time_scale', 1.0).value))
        self.base = _load_base(p('poses_file', '').value, self.arm_id)
        cb = ReentrantCallbackGroup()
        # 관절값(RViz 모델용)
        self.pub_js = self.create_publisher(
            JointState, f'/{self.arm_id}/joint_states', 10)
        # [수정 2026-12-01] 작업 액션. 목표는 모두 받고, 취소는 키프레임
        # 하위 작업만 받음(기존 작업은 예전처럼 거절)
        ActionServer(self, ArmJob, f'/{self.arm_id}/arm_job',
                     execute_callback=self._job, callback_group=cb,
                     goal_callback=lambda _: GoalResponse.ACCEPT,
                     cancel_callback=self._on_cancel)
        # 카메라 대역: ai_host:ai_udp_port 로 JSON 프레임 전송
        self.cam = CameraStreamer(self.arm_id,
                                  host=p('ai_host', '127.0.0.1').value,
                                  port=p('ai_udp_port', 9100).value)
        # 관절값 10 Hz, 카메라 프레임 2 Hz
        self.create_timer(0.1, self._publish, callback_group=cb)
        self.create_timer(0.5, self._stream, callback_group=cb)
        # [수정 2026-11-17] UR-17, 19: 팔의 상태·오류를 관제에 보고
        self.pub_status = self.create_publisher(
            ArmStatus, '/fleet/arm_status', 20)
        self.create_timer(0.5, self._status, callback_group=cb)  # 2 Hz
        self.get_logger().info(f'{self.arm_id} ready')

    # [수정 2026-12-01] 키프레임 하위 작업만 취소를 받음
    # [수정 2026-12-05] 작업 지시 35 C: 대기 자세 복귀(RECOVER)도 받음
    @staticmethod
    def _on_cancel(gh: ServerGoalHandle) -> CancelResponse:
        if gh.request.job == 'RECOVER':
            return CancelResponse.ACCEPT
        # [수정 2026-12-11] 작업 지시 48 C(R09-22, T-113): JSON 객체가 아니면
        # 거절(전에는 숫자면 아래 in 에서 예외)
        try:
            params = job_params.load(gh.request.params_json)
        except ValueError:
            return CancelResponse.REJECT
        return (CancelResponse.ACCEPT if 'keyframes' in params
                else CancelResponse.REJECT)

    def _job(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """작업 하나를 duration 초 동안 수행한다(대역: 관절 애니메이션)."""
        g = gh.request
        if g.job == joint_motion.READY_JOB:
            if g.arm_id != self.arm_id or self.job != 'IDLE':
                gh.abort()
                return ArmJob.Result(success=False, reason='REJECTED')
            gh.succeed()
            return ArmJob.Result(success=True, reason=joint_motion.READY_OK)
        # [추가 2026-12-23] 복귀 계획(움직이지 않음). 대역은 물건을 들지 않으므로
        # 늘 빈손·대기 자세로 답함. RECOVER 는 params 의 part 와 상관없이 base 로 감
        if g.job == 'RECOVER_PLAN':
            if g.arm_id != self.arm_id or self.job != 'IDLE':
                gh.abort()
                return ArmJob.Result(success=False, reason='REJECTED')
            plan = {'holding': None, 'stage': '', 'auto': True, 'parts': [],
                    'need_person': '', 'skip': [], 'notice': '',
                    'at_rest': True}
            gh.succeed()
            return ArmJob.Result(success=True,
                                 reason='PLAN ' + json.dumps(plan))
        # [수정 2026-12-01] 작업 지시 24 리뷰 D: 깨진 params_json 이면 예외로
        # 액션이 끝나지 않게 실패(BAD_PARAMS)로 돌려줌
        # [수정 2026-12-11] 작업 지시 48 C(R09-22, T-113): JSON 객체가 아닌
        # 값(목록·숫자)도 BAD_PARAMS(전에는 뒤의 .get 에서 예외)
        try:
            params = job_params.load(g.params_json)
        except ValueError:
            gh.abort()
            return ArmJob.Result(success=False, reason='BAD_PARAMS')
        # [수정 2026-12-01] 양팔 조리 셀의 하위 작업은 키프레임 재생
        if 'keyframes' in params:
            return self._play(gh, params)
        # [수정 2026-12-05] 작업 지시 35 C: 대기 자세 복귀(실물 구동부와 같은
        # 이름). 지금 자세에서 휴식 자세로 duration 동안 직선 이동, 취소 받음
        if g.job == 'RECOVER':
            return self._recover(gh)
        # 보고용 임무 id: 조리 임무 id(params), 없으면 목표의 task_id
        self.job = g.job
        self.task_id = params.get('cook_task_id', '') or g.task_id
        t0, dur = time.time(), max(0.2, g.duration)  # 최소 0.2초
        # 진행률이 1 이 될 때까지 20 Hz 로 자세 갱신·피드백
        while rclpy.ok():
            pr = (time.time() - t0) / dur
            if pr >= 1.0:
                break
            self.q = arm_pose(g.job, pr, time.time())
            gh.publish_feedback(
                ArmJob.Feedback(phase=g.job, progress=float(pr)))
            time.sleep(0.05)
        # 튀김기 대역: 바구니가 황금색(비율 1)이 되기까지 걸리는 시간 need.
        # 확률 p_under 로 fry_time 보다 12~30% 길게(덜 익음), 아니면 8% 짧게.
        # fry_time 이 params 에 없으면 30초. 건지면(LIFT_DRAIN) 바구니를 비움
        if g.job == 'DROP_IN_FRYER':
            extra = (random.uniform(0.12, 0.3)
                     if random.random() < self.p_under else -0.08)
            self.basket = dict(
                task=params.get('cook_task_id', ''), t0=time.time(),
                need=params.get('fry_time', 30.0) * (1.0 + extra))
        elif g.job == 'LIFT_DRAIN':
            self.basket = None
        self.q, self.job = list(REST), 'IDLE'
        gh.succeed()
        return ArmJob.Result(success=True, reason='OK')

    # [수정 2026-12-05] 작업 지시 35 C: 신규
    def _recover(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """지금 자세에서 휴식 자세로 돌아간다(대역).

        Args:
            gh: 목표 핸들(job RECOVER).

        Returns:
            ArmJob.Result(취소되면 CANCELED, 그 자리에 멈춤).
        """
        g = gh.request
        self.job, self.task_id = g.job, g.task_id
        start = list(self.q)
        t0, dur = time.time(), max(0.2, min(g.duration, 5.0))
        while rclpy.ok():
            if gh.is_cancel_requested:
                gh.canceled()
                self.job = 'IDLE'
                return ArmJob.Result(success=False, reason='CANCELED')
            pr = min(1.0, (time.time() - t0) / dur)
            # [수정 2026-12-11] 작업 지시 47 C-10(T-109): 휴식 자세 → base
            self.q = [a + (b - a) * pr for a, b in zip(start, self.base,
                                                        strict=True)]
            gh.publish_feedback(ArmJob.Feedback(phase='RECOVER:to_base',
                                                progress=float(pr)))
            if pr >= 1.0:
                break
            time.sleep(0.05)
        self.q, self.job = list(self.base), 'IDLE'
        gh.succeed()
        return ArmJob.Result(success=True, reason='OK')

    # [수정 2026-12-01] 새 메서드: 양팔 조리 셀 하위 작업의 키프레임 재생
    def _play(self, gh: ServerGoalHandle, params: dict) -> ArmJob.Result:
        """키프레임(도)을 관절 공간 직선 보간으로 재생한다.

        첫 키프레임이 지금 자세에서 멀면 그만큼 시간을 늦춰 전체를 밉니다.
        취소되면 그 자리에 멈추고 CANCELED 로 끝냅니다.

        Args:
            gh: 목표 핸들(job 은 하위 작업 이름).
            params: params_json(keyframes: [{t, q, label}], cell_job 등).

        Returns:
            ArmJob.Result.
        """
        g = gh.request
        kfs = params['keyframes']
        self.job = g.job
        self.task_id = params.get('cook_task_id', '') or g.task_id
        start = [math.degrees(v) for v in self.q]
        shift = 0.0
        if kfs:
            need = first_segment_sec(start, kfs[0]['q'], _FIRST_SPEED_DPS)
            shift = max(0.0, need - kfs[0]['t'])
        frames = [dict(k, t=k['t'] + shift) for k in kfs]
        total = frames[-1]['t'] if frames else 0.0
        t0 = time.time()
        # [수정 2026-12-11] 작업 지시 47 C-10(T-109): 재생 시각 배율
        scale = self.play_scale
        last_pub = 0.0
        while rclpy.ok():
            t = (time.time() - t0) * scale
            if gh.is_cancel_requested:
                gh.canceled()
                self.job = 'IDLE'
                self.get_logger().info(f'{g.job} canceled at {t:.1f} s')
                return ArmJob.Result(success=False, reason='CANCELED')
            q = interpolate(start, frames, t)
            self.q = [math.radians(v) for v in q]
            label = next((k['label'] for k in reversed(frames)
                          if k['t'] <= t), 'start')
            gh.publish_feedback(ArmJob.Feedback(
                phase=f'{g.job}:{label}',
                progress=float(min(1.0, t / total) if total else 1.0)))
            if t - last_pub >= _PLAY_PUB_SEC:
                self._publish()
                last_pub = t
            if t >= total:
                break
            time.sleep(_PLAY_SEC)
        # 끝난 자세를 유지(기존 작업과 달리 휴식 자세로 돌아가지 않음)
        self.job = 'IDLE'
        self._publish()
        gh.succeed()
        return ArmJob.Result(success=True, reason='OK')

    def _status(self) -> None:
        """팔의 상태를 /fleet/arm_status 로 보낸다 (대역: 오류 없음)."""
        busy = self.job != 'IDLE'
        # [수정 2026-12-01] 작업 지시 24 arm B-8: 상태 이름은
        # arm_motion.cook_status_state 로
        state = cook_status_state(self.job)
        self.pub_status.publish(ArmStatus(
            stamp=self.get_clock().now().to_msg(), arm_id=self.arm_id,
            state=state, job=self.job if busy else '',
            task_id=self.task_id if busy else '', error=''))

    # 카메라 프레임: 튀기는 중이면 'fryer'(황금색 비율 0..1), 아니면 'idle'
    def _stream(self) -> None:
        if self.basket:
            ratio = min(1.0, (time.time() - self.basket['t0'])
                        / self.basket['need'])
            self.cam.send('fryer', cook_task_id=self.basket['task'],
                          golden_ratio=round(ratio, 3))
        else:
            self.cam.send('idle', job=self.job)

    # 지금 관절값을 /<arm_id>/joint_states 로 발행
    def _publish(self) -> None:
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name, js.position = JOINTS, [float(v) for v in self.q]
        self.pub_js.publish(js)


def main() -> None:
    """Arm Controller 노드를 4 스레드 실행기로 돌린다."""
    rclpy.init()
    node = ArmController()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
