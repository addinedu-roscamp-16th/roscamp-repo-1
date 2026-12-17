"""FrybotMobile Arm Controller 의 실물 구동부: AMR 위의 서빙 팔(JetCobot 280).

팔에 달린 Raspberry Pi 에서 돕니다. ArmJob 액션
(/<robot_id>/serving_arm/arm_job)을 받아 pymycobot 으로 팔을 움직이고,
읽은 관절값을 /<robot_id>/serving_arm/joint_states 로 냅니다.

  ros2 launch frybot_mobile serving_arm.launch.py robot_id:=pinky1

작업별 자세는 config/serving_arm.yaml 에서 읽습니다. 자세가 비어 있는
작업은 팔을 움직이지 않고 NO_POSE 로 실패합니다. REST 는 rest(주행용 접은
자세)로, HOME 은 0도 home 자세로 갑니다(2026-11-26 작업 이름 통일, 사용자
결정). 그 밖의 작업은 home -> 작업 자세들 -> rest 순서이고, 이미 닿아 있는
자세는 명령 없이 지나갑니다. 취소가 오면 팔을 그 자리에 세웁니다(모터는 켠
채로 유지).

mobile_controller 는 /<robot>/arm_job 을 늘 /<robot>/serving_arm/arm_job
으로 넘깁니다(_arm_forward). serving_arm:=real 이면 이 노드가, 비우면 대역
노드 serving_arm_sim(robot.launch.py·sim.launch.py 가 띄움)이 받습니다.

[수정 2026-12-11] 작업 지시 47 D(T-110): 0.5초마다 상태를
/<robot_id>/serving_arm/status(ArmStatus)로 냅니다. 작업 중 ARM_OPERATING,
쉬는 중 IDLE, 쉬는 중 팔 관절값을 2초 넘게 읽지 못하면 OFFLINE
(COMMUNICATION_ERROR). mobile_controller 가 이것을 관제에 넘기고, 받지
못하면 팔을 OFFLINE 으로 봅니다.

[수정 2026-11-20] 신규.
[수정 2026-12-01] 작업 지시 24 C: 11-20·11-26·12-01 의 원문·정정 여러 겹을
지금 동작 하나로 고쳐 씀.
"""
import math
import os

# [수정 2026-12-14] 작업 지시 54(T-122): 종료 신호를 직접 받음
import signal
import sys
import threading
import time

from ament_index_python.packages import get_package_share_directory
from pymycobot.mycobot280 import MyCobot280
import rclpy
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.action import GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
import yaml

from frybot_interfaces.action import ArmJob
from frybot_interfaces.msg import ArmStatus
from frybot_interfaces.msg import FleetHeartbeat
from frybot_mobile.arm_common import JOINTS
from frybot_mobile.fms_watch import FmsWatch

# [수정 2026-12-14] 작업 지시 54(T-122): 노드 종료(SIGINT·SIGTERM)로 멈춘
# 작업의 결과 사유(취소 요청이 없던 목표라 canceled 가 아닌 abort), 종료 신호
# 뒤 작업이 결과를 보낼 때까지 기다리는 최대 시간(s), 신호 뒤 이 시간(s) 안에
# 끝나지 않으면 프로세스를 바로 끝냄(조리 팔 cook_arm_driver 와 같은 값)
SHUTDOWN_REASON = 'SHUTDOWN'
SHUTDOWN_GRACE_SEC = 2.0
EXIT_LIMIT_SEC = 4.0

# myCobot 280 의 관절 한계(도), J1~J6. pymycobot 3.9.2 의 검사 값과 같음
LIMITS_DEG = ((-168, 168), (-135, 135), (-150, 150), (-145, 145),
              (-165, 165), (-180, 180))
# [수정 2026-11-26] 작업 이름 통일(사용자 결정): 11-20 에 넣은 HOME(rest 로
# 감)의 동작은 REST 로 이름을 바꾸고, HOME 은 0도 home 자세로 가는 작업이 됨
# (HOME 의 뜻이 바뀜). home 은 충전소 대기 자세이자 LOAD·UNLOAD 등을
# 시작하기 전에 거치는 자세
REST_JOB = 'REST'  # rest(주행용 접은 자세)로 가는 작업 이름
HOME_JOB = 'HOME'  # home(0도) 자세로 가는 작업 이름
# [수정 2026-11-20] 그리퍼 값 범위(0 닫힘 ~ 100 열림, pymycobot)
GRIPPER_MIN, GRIPPER_MAX = 0, 100


# [수정 2026-11-20] rest_gripper(rest 로 갈 때의 그리퍼 값)도 읽어 돌려줌
def load_poses(path: str) -> tuple[list[float], int | None,
                                   dict[str, list[list[float]]]]:
    """자세 파일을 읽고 관절 한계를 검사한다.

    Args:
        path: config/serving_arm.yaml 형식의 파일 경로.

    Returns:
        (rest 자세, rest_gripper, 작업 이름 -> 경유 자세 목록). 각도는 도,
        J1~J6 순서. rest_gripper 는 0(닫힘)~100(열림), 키가 없으면 None.

    Raises:
        OSError: 파일을 읽지 못할 때.
        ValueError: 자세가 6개 값이 아니거나 관절 한계를 벗어날 때,
            rest_gripper 가 0~100 정수가 아닐 때.
    """
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    # 자세 하나 검사: 값 6개, 관절마다 LIMITS_DEG 안. 통과하면 float 목록
    def pose(name: str, values: list) -> list[float]:
        if not isinstance(values, list) or len(values) != 6:
            raise ValueError(f'{name}: 관절값 6개가 필요합니다: {values}')
        out = [float(v) for v in values]
        for i, (v, (lo, hi)) in enumerate(
                zip(out, LIMITS_DEG, strict=True)):
            if not lo <= v <= hi:
                raise ValueError(
                    f'{name}: J{i + 1}={v} 가 한계 {lo}~{hi} 밖입니다')
        return out

    # rest 가 없으면 0도 자세. jobs 의 값이 비면(None, []) 빈 경유 목록
    rest = pose('rest', data.get('rest', [0, 0, 0, 0, 0, 0]))
    # [수정 2026-11-20] rest_gripper: 없으면 None(그리퍼를 건드리지 않음)
    grip = data.get('rest_gripper')
    if grip is not None:
        if isinstance(grip, bool) or not isinstance(grip, int) \
                or not GRIPPER_MIN <= grip <= GRIPPER_MAX:
            raise ValueError(
                f'rest_gripper: {GRIPPER_MIN}~{GRIPPER_MAX} 정수가 필요합니다:'
                f' {grip}')
    jobs = {}
    for job, path_deg in (data.get('jobs') or {}).items():
        jobs[job] = [pose(f'{job}[{i}]', p)
                     for i, p in enumerate(path_deg or [])]
    return rest, grip, jobs


# [수정 2026-11-26] 서빙 팔 자세 연동: home 키(0도 자세) 읽기. load_poses 의
# 반환 형식은 그대로 두려고 따로 읽음
def load_home(path: str) -> list[float]:
    """자세 파일의 home(0도 자세)를 읽고 관절 한계를 검사한다.

    Args:
        path: config/serving_arm.yaml 형식의 파일 경로.

    Returns:
        home 자세(도, J1~J6). 키가 없으면 모두 0.

    Raises:
        OSError: 파일을 읽지 못할 때.
        ValueError: 값이 6개가 아니거나 관절 한계를 벗어날 때.
    """
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    values = data.get('home', [0, 0, 0, 0, 0, 0])
    if not isinstance(values, list) or len(values) != 6:
        raise ValueError(f'home: 관절값 6개가 필요합니다: {values}')
    out = [float(v) for v in values]
    for i, (v, (lo, hi)) in enumerate(zip(out, LIMITS_DEG, strict=True)):
        if not lo <= v <= hi:
            raise ValueError(f'home: J{i + 1}={v} 가 한계 {lo}~{hi} 밖입니다')
    return out


class ServingArmDriver(Node):
    """서빙 팔 한 대를 pymycobot 으로 움직이는 ArmJob 액션 서버."""

    def __init__(self) -> None:
        super().__init__('serving_arm_driver')
        p = self.declare_parameter
        # 팔을 올린 AMR 이름: 액션·토픽 이름의 /<robot_id>/serving_arm 접두어
        self.rid = p('robot_id', 'pinky1').value
        # [수정 2026-11-20] 기본 60(20 → 10 → 70 → 60). 실물 측정에서 속도
        # 20~70 의 목표 초과·발열 차이가 없었고, 새 rest 를 70 으로 왕복할 때
        # 사용자가 육안으로 흔들림을 봐 60 으로 정함(사용자 결정). 80 이상은
        # 미측정. docs/2026-11-20_SERVING_ARM_REST_POSE.md 4절·7.1절
        self.speed = int(p('speed', 60).value)            # pymycobot 1~100
        # tolerance_deg: 모든 관절 오차가 이 값(도) 미만이면 그 자세에 닿음
        # move_timeout: 경유 자세 하나에 닿기까지의 제한 시간(초)
        self.tol = float(p('tolerance_deg', 3.0).value)
        # [수정 2026-11-20] 기본 20 → 30 초: 속도 10 에서 148도 이동이 약
        # 10초(안정 대기 포함 11.7초)라 큰 이동의 여유를 둠
        self.move_timeout = float(p('move_timeout', 30.0).value)
        # 자세 파일. 비우면 설치된 config/serving_arm.yaml
        poses_file = p('poses_file', '').value or os.path.join(
            get_package_share_directory('frybot_mobile'), 'config',
            'serving_arm.yaml')
        # [수정 2026-11-20] rest 로 갈 때의 그리퍼 값(None 이면 건드리지 않음)
        self.rest, self.rest_gripper, self.jobs = load_poses(poses_file)
        # [수정 2026-11-26] 서빙 팔 자세 연동: 0도 home 자세(HOME 작업, 작업
        # 시작 전)
        self.home = load_home(poses_file)
        # 팔 직렬 포트(udev 별칭으로 보임, 확인 필요)와 통신 속도(bps)
        port = p('port', '/dev/ttyJETCOBOT').value
        self.mc = MyCobot280(port, int(p('baud', 1000000).value))
        # 직렬 포트는 한 번에 한 명령만: 관절값 읽기와 이동 명령이 섞이지
        # 않게 함
        self.lock = threading.Lock()
        self.busy = threading.Lock()         # 작업은 한 번에 하나만 받음
        # [수정 2026-12-14] 작업 지시 54(T-122): 노드 종료 표시. 켜지면 작업이
        # 다음 명령을 보내지 않고 SHUTDOWN 으로 끝나며 새 작업은 거절
        self.stopping = threading.Event()
        # [수정 2026-12-05] 작업 지시 28 10.2 4번(B-1): 관제 생존 신호 감시.
        # mobile_controller 가 죽거나 네트워크가 끊겨도 팔이 섬. 한 번 받은 뒤
        # fms_timeout(s, 0 이하면 끊김은 안 봄) 넘게 끊기거나 정지 목록에
        # robot_id 가 있으면 멈추고 FMS_LOST·E_STOP 으로 끝냄
        # [수정 2026-12-17] 작업 지시 71(T-134): fms_required 면 신호를 한 번도
        # 못 받았을 때 시작하지 않음(매장 기동에서 켬)
        self.fms = FmsWatch(float(p('fms_timeout', 3.0).value), [self.rid],
                            p('fms_required', False).value)
        self.fms_warned = False   # 생존 신호 없이 작업한다는 경고를 냈는지
        self.q_deg = None                    # 마지막으로 읽은 관절값(도)
        self.q_t = 0.0                       # q_deg 를 읽은 시각(time.time())
        # 작업 실행(_job, 끝날 때까지 블로킹)과 관절값 타이머가 함께 돌도록
        # 재진입 콜백 그룹 + main 의 MultiThreadedExecutor 를 씀
        cb = ReentrantCallbackGroup()
        name = f'/{self.rid}/serving_arm'
        self.pub_js = self.create_publisher(
            JointState, f'{name}/joint_states', 10)
        # ArmJob 액션 서버. 취소 요청은 항상 받고 실제 정지는 _move 가 함
        ActionServer(self, ArmJob, f'{name}/arm_job',
                     execute_callback=self._job, goal_callback=self._goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        # 5 Hz 로 관절값 발행
        self.create_timer(0.2, self._publish, callback_group=cb)
        # [수정 2026-12-11] 작업 지시 47 D(T-110): 2 Hz 상태 보고. cur =
        # 수행 중인 (작업 이름, 임무 id), 없으면 None
        self.cur = None
        self.pub_status = self.create_publisher(
            ArmStatus, f'{name}/status', 10)
        self.create_timer(0.5, self._publish_status, callback_group=cb)
        # [수정 2026-12-05] 작업 지시 28 10.2 4번
        self.create_subscription(
            FleetHeartbeat, '/fms/heartbeat',
            lambda m: self.fms.beat(m.estop), 10, callback_group=cb)
        # 자세가 비어 있는 작업 이름(기동 로그용)
        empty = sorted(j for j, w in self.jobs.items() if not w)
        self.get_logger().info(
            f'{self.rid} serving arm on {port}, poses: {poses_file}'
            + (f', 자세 없는 작업: {empty}' if empty else ''))

    def _angles(self) -> list[float] | None:
        """팔에서 관절값(도)을 읽는다. 응답이 없으면 None."""
        with self.lock:
            a = self.mc.get_angles()
        if isinstance(a, list) and len(a) == 6:
            self.q_deg, self.q_t = [float(v) for v in a], time.time()
            return self.q_deg
        return None

    # [수정 2026-12-05] 작업 지시 28 10.2 3·4번: 수락 때 작업 잠금을 기다리지
    # 않고 잡음(검사와 획득을 한 번에, 전에는 locked() 검사 뒤 _job 에서 잡아
    # 거의 동시에 온 두 번째 목표가 대기 뒤 실행됨). 잠금은 _job 이 풂.
    # 관제 정지 중(정지 목록·끊김)이면 받지 않음
    def _goal(self, goal: ArmJob.Goal) -> GoalResponse:
        """다른 작업 중이거나 관제가 세운 동안이면 새 작업을 받지 않는다.

        Args:
            goal: 받은 목표.

        Returns:
            ACCEPT 면 작업 잠금(busy)을 잡은 상태.
        """
        # [수정 2026-12-14] 작업 지시 54(T-122): 종료 중이면 받지 않음
        if self.stopping.is_set():
            self.get_logger().warn(f'{goal.job} 거절: 구동부 종료 중')
            return GoalResponse.REJECT
        why = self.fms.reason()
        if why:
            self.get_logger().warn(f'{goal.job} 거절: {why}')
            return GoalResponse.REJECT
        if not self.busy.acquire(blocking=False):
            self.get_logger().warn(f'{goal.job} 거절: 다른 작업 수행 중')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _waypoints(self, job: str) -> list[list[float]]:
        """작업의 경유 자세 목록. 자세가 정해지지 않았으면 빈 목록.

        [수정 2026-11-26] REST 는 rest 하나, HOME 은 0도 home 자세 하나. 그
        밖의 작업은 home 에서 시작해(맨 앞이 home 이 아니면 덧붙임) rest 로
        끝남(마지막이 rest 가 아니면 덧붙임). 자세가 빈 작업은 빈
        목록(NO_POSE).
        """
        if job == REST_JOB:
            return [self.rest]
        if job == HOME_JOB:
            return [self.home]
        path = self.jobs.get(job, [])
        if path and path[0] != self.home:
            path = [self.home] + path
        if path and path[-1] != self.rest:
            path = path + [self.rest]
        return path

    def _job(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """작업 하나를 수행한다: 경유 자세를 차례로 지난다."""
        g = gh.request
        # [수정 2026-12-05] 작업 지시 28 10.2 3·4번: 잠금은 _goal 이 잡았고
        # 여기서 풂. 생존 신호를 한 번도 못 받았으면 막지 않고 경고 한 번
        # [수정 2026-12-17] 작업 지시 71(T-134): required 면 아래에서 막음
        if (not self.fms.required and not self.fms.ever
                and not self.fms_warned):
            self.fms_warned = True
            self.get_logger().warn(
                '관제 생존 신호(/fms/heartbeat)를 받은 적 없음: 관제 끊김·'
                '비상 정지를 보지 못한 채 작업함(팔 단독 시험)')
        # [수정 2026-12-11] 작업 지시 47 D(T-110): 상태 보고용 작업 표시
        self.cur = (g.job, g.task_id)
        try:
            # [수정 2026-12-17] 작업 지시 71(T-134): 첫 생존 신호 확인
            reason = self.fms.wait_first(
                lambda: gh.is_cancel_requested or self.stopping.is_set())
            if not reason:
                reason = self._run(gh, g.job)
        finally:
            self.cur = None
            if self.busy.locked():
                self.busy.release()
        # [수정 2026-12-14] 작업 지시 54(T-122): 취소 요청 없이 멈춘 것은
        # 노드 종료. 취소 요청이 없는 목표는 canceled 로 끝낼 수 없어
        # (RCLError, traceback) abort 와 SHUTDOWN 으로 돌려줌
        if reason == 'CANCELED' and not gh.is_cancel_requested:
            reason = SHUTDOWN_REASON
        if reason == 'OK':
            gh.succeed()
        elif reason == 'CANCELED':
            gh.canceled()
        else:
            gh.abort()
        # rclpy 로거는 같은 호출 자리에서 등급을 바꾸지 못해 둘로 나눔
        if reason == 'OK':
            self.get_logger().info(f'{g.job} ({g.task_id}): OK')
        else:
            self.get_logger().warn(f'{g.job} ({g.task_id}): {reason}')
        return ArmJob.Result(success=reason == 'OK', reason=reason)

    def _run(self, gh: ServerGoalHandle, job: str) -> str:
        """작업을 실행하고 결과 사유를 돌려준다.

        Args:
            gh: 액션 목표 핸들(취소 확인과 진행률 보고에 씀).
            job: ArmJob 의 job 이름.

        Returns:
            'OK', 'CANCELED', 'NO_POSE'(자세 미정), 'ARM_OFFLINE'(팔 무응답),
            'ARM_TIMEOUT'(제시간에 자세에 닿지 못함), [수정 2026-12-05] 작업
            지시 28: 'E_STOP'(정지 목록), 'FMS_LOST'(관제 끊김) 중 하나.
        """
        path = self._waypoints(job)
        if not path:
            return 'NO_POSE'
        if self._angles() is None:
            return 'ARM_OFFLINE'
        # 이동 전에 서보 전원을 켬
        with self.lock:
            self.mc.power_on()
        for i, target in enumerate(path):
            # [수정 2026-11-26] 서빙 팔 자세 연동: 이미 그 자세면 명령(그리퍼
            # 포함)을 보내지 않음. 실물은 send_angles 한 번에 약 1.6 s 걸려
            # 이미 rest 일 때 HOME 이 바로 끝나야 함
            if self._at(target):
                gh.publish_feedback(ArmJob.Feedback(
                    phase=job, progress=float((i + 1) / len(path))))
                continue
            # [수정 2026-11-20] rest 로 갈 때는 그리퍼를 먼저 맞추고 접음
            # (닫은 채 접기는 실물에서 확인). 키가 없으면 그리퍼는 그대로
            # [수정 2026-12-14] 작업 지시 54(T-122): 종료 중이면 보내지 않음
            if target == self.rest and self.rest_gripper is not None \
                    and not self._send(self.mc.set_gripper_value,
                                       self.rest_gripper, self.speed):
                self._halt()
                return 'CANCELED'
            reason = self._move(gh, target)
            if reason != 'OK':
                return reason
            gh.publish_feedback(ArmJob.Feedback(
                phase=job, progress=float((i + 1) / len(path))))
        return 'OK'

    # [수정 2026-11-26] 서빙 팔 자세 연동: 이미 그 자세인지(읽은 관절값 기준)
    def _at(self, target: list[float]) -> bool:
        """방금 읽은 관절값이 target 에서 모든 관절 tol 미만인지.

        Args:
            target: 자세(도, J1~J6).

        Returns:
            읽기에 실패하면 False(명령을 보내는 쪽으로).
        """
        a = self._angles()
        return bool(a) and max(abs(x - y) for x, y
                               in zip(a, target, strict=True)) < self.tol

    def _move(self, gh: ServerGoalHandle, target: list[float]) -> str:
        """자세 하나로 이동하고, 닿거나 취소·시간 초과가 될 때까지 기다린다."""
        # [수정 2026-12-14] 작업 지시 54(T-122): 종료 확인과 명령을 한 잠금
        # 안에서, 반복 중에도 종료 표시를 봄
        if not self._send(self.mc.send_angles, target, self.speed):
            self._halt()
            return 'CANCELED'
        t0 = time.time()
        while rclpy.ok():
            if gh.is_cancel_requested or self.stopping.is_set():
                self._halt()
                return 'CANCELED'
            # [수정 2026-12-05] 작업 지시 28 10.2 4번: 관제 끊김·정지 목록
            why = self.fms.reason()
            if why:
                self._halt()
                return why
            a = self._angles()
            if a and max(abs(x - y) for x, y
                         in zip(a, target, strict=True)) < self.tol:
                return 'OK'
            if time.time() - t0 > self.move_timeout:
                self._halt()
                return 'ARM_TIMEOUT'
            time.sleep(0.1)
        self._halt()
        return 'CANCELED'

    def _halt(self) -> None:
        """움직이던 팔을 그 자리에 세운다(모터 전원은 유지)."""
        with self.lock:
            self.mc.stop()

    # [수정 2026-12-14] 작업 지시 54(T-122): 신규. 종료 신호 처리
    # (begin_shutdown)는 표시를 켠 뒤 같은 잠금을 잡고 팔을 세우므로, 표시가
    # 켜진 뒤에는 자세·그리퍼 명령이 나가지 않음
    def _send(self, fn, *args) -> bool:
        """종료 중이 아니면 팔 명령 하나를 보낸다.

        Args:
            fn: pymycobot 명령(send_angles, set_gripper_value).
            *args: fn 의 인자.

        Returns:
            보냈으면 True, 종료 중이라 보내지 않았으면 False.
        """
        with self.lock:
            if self.stopping.is_set():
                return False
            fn(*args)
            return True

    # [수정 2026-12-14] 작업 지시 54(T-122): 신규. 신호를 받은 그 자리(main
    # 의 신호 처리기)에서 부름. 전에는 rclpy 기본 처리기에 맡겨, launch 에만
    # SIGINT 를 보내면 SIGTERM 까지 작업을 계속했음(cook_arm_driver 와 같음)
    def begin_shutdown(self, why: str) -> bool:
        """종료 표시를 켜고 팔을 그 자리에 세운다(종료 신호).

        Args:
            why: 신호 이름(로그용).

        Returns:
            처음 받은 신호면 True. 두 번째부터는 팔만 다시 세운다.
        """
        first = not self.stopping.is_set()
        if first:
            self._stop_t = time.monotonic()
        self.stopping.set()
        if first:
            self.get_logger().warn(
                f'{why}: 구동부 종료 시작, 팔 정지(작업 중이면 '
                f'{SHUTDOWN_REASON} 로 끝냄, 새 작업 거절)')
        self._halt_bounded()
        return first

    # [수정 2026-12-14] 작업 지시 54(T-122): 신규
    def _halt_bounded(self, wait: float = 1.0) -> bool:
        """직렬 잠금을 wait 초까지만 기다려 팔을 세운다.

        Args:
            wait: 잠금을 기다릴 최대 시간(s).

        Returns:
            정지 명령을 보냈으면 True.
        """
        if not self.lock.acquire(timeout=wait):
            return False
        try:
            self.mc.stop()
        finally:
            self.lock.release()
        return True

    # [수정 2026-12-14] 작업 지시 54(T-122): 신규
    def shutdown_ready(self) -> bool:
        """종료 신호 뒤 실행 중인 작업이 끝나 결과를 보냈을 만한지.

        Returns:
            작업 잠금이 0.3 s 넘게 비었거나 신호 뒤 SHUTDOWN_GRACE_SEC 가
            지났으면 True. 종료 신호 전이면 False.
        """
        if not self.stopping.is_set():
            return False
        now = time.monotonic()
        t_stop = getattr(self, '_stop_t', None)
        if t_stop is None:
            t_stop = self._stop_t = now
        if self.busy.locked():
            self._idle_t = None
        elif getattr(self, '_idle_t', None) is None:
            self._idle_t = now
        idle = getattr(self, '_idle_t', None)
        return (idle is not None and now - idle >= 0.3) \
            or now - t_stop >= SHUTDOWN_GRACE_SEC

    # [수정 2026-12-11] 작업 지시 47 D(T-110): 신규
    def _publish_status(self) -> None:
        """팔 상태를 /<robot_id>/serving_arm/status 로 낸다."""
        cur = self.cur
        st = ArmStatus(stamp=self.get_clock().now().to_msg(), arm_id=self.rid,
                       state='IDLE', job='', task_id='', error='')
        if cur is not None:
            st.state, st.job, st.task_id = 'ARM_OPERATING', cur[0], cur[1]
        elif self.q_deg is None or time.time() - self.q_t > 2.0:
            # 쉬는 중인데 관절값을 읽지 못함(전원·USB): 팔을 쓸 수 없음
            st.state, st.error = 'OFFLINE', 'COMMUNICATION_ERROR'
        self.pub_status.publish(st)

    def _publish(self) -> None:
        """읽은 관절값을 라디안으로 발행한다. 읽지 못했으면 내지 않는다."""
        if not self.busy.locked():           # 작업 중에는 _move 가 읽음
            self._angles()
        if self.q_deg is None or time.time() - self.q_t > 2.0:
            # 이동 중에는 관절값 읽기가 잠시 비는 일이 있어(2026-11-20 실물
            # 시험) 경고하지 않고 발행만 쉼
            if not self.busy.locked():
                self.get_logger().warn(
                    '팔이 응답하지 않습니다(전원·USB 확인)',
                    throttle_duration_sec=5.0)
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = JOINTS
        js.position = [math.radians(v) for v in self.q_deg]
        self.pub_js.publish(js)


# [수정 2026-12-14] 작업 지시 54(T-122): 신규. 종료 신호 뒤 EXIT_LIMIT_SEC
# 가 지나도 프로세스가 남으면 바로 끝냄(직렬 호출에 걸린 스레드 대비)
def _exit_after(sec: float) -> None:
    """정한 시간 뒤 프로세스를 바로 끝낸다(데몬 스레드에서 부름).

    Args:
        sec: 기다릴 시간(s).
    """
    time.sleep(sec)
    sys.stderr.write(f'serving_arm_driver: 종료 신호 뒤 {sec:g} s 안에 끝나지 '
                     '않아 바로 끝냄\n')
    sys.stderr.flush()
    os._exit(1)


def main() -> None:
    """serving_arm_driver 노드를 띄운다.

    [수정 2026-12-14] 작업 지시 54(T-122): 종료 신호(SIGINT·SIGTERM)는
    rclpy 기본 처리기 대신 여기서 받아 그 자리에서 종료 표시를 켜고 팔을
    세움. 실행 중인 작업이 SHUTDOWN 결과를 보낼 때까지(최대
    SHUTDOWN_GRACE_SEC) 실행기를 더 돌린 뒤 끝냄. 전에는 Ctrl+C 에
    KeyboardInterrupt 로 실행기만 빠져나가 작업이 취소 요청 없는 목표에
    canceled() 를 불러 traceback, launch 에만 SIGINT 를 보내면 SIGTERM
    까지 작업을 계속했음. launch 쪽은 serving_arm.launch.py 가 넘김
    """
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ServingArmDriver()
    # 액션 실행과 타이머를 함께 돌리는 다중 스레드 실행기
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    def on_signal(signum, _frame) -> None:
        if node.begin_shutdown(signal.Signals(signum).name):
            threading.Thread(target=_exit_after, args=(EXIT_LIMIT_SEC,),
                             daemon=True).start()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        while rclpy.ok() and not node.shutdown_ready():
            executor.spin_once(timeout_sec=0.1)
    finally:
        node.stopping.set()
        node._halt_bounded()
        executor.shutdown(timeout_sec=0, wait_for_threads=False)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
