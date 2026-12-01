"""조리 팔 실물 구동부: JetCobot 280 한 대를 pymycobot 으로 움직인다.

arm_controller(대역)와 같은 인터페이스로 떠서 대신 씁니다.
  액션  /<arm_id>/arm_job (ArmJob, Master Controller 가 보냄)
  토픽  /fleet/arm_status (ArmStatus, 2 Hz), /<arm_id>/joint_states (5 Hz)

  ros2 launch frybot_arm cook_arm.launch.py arm_id:=cook_arm_b
  ros2 run frybot_arm cook_arm_driver --ros-args -p arm_id:=cook_arm_a \
      -p backend:=fake

작업마다 config/cook_arm_poses.yaml 의 그 팔 구역(arms.<arm_id>)에 적힌
자세 목록을 send_angles 로 차례로 보냅니다(Master 가 실어 보낸 키프레임은
쓰지 않음). 지금 값은 자리 표시(J1 좌우 흔들기)입니다. 구역에 없는 작업은
NO_POSE, 제시간에 못 닿으면 ARM_TIMEOUT, 팔이 응답하지 않으면 ARM_OFFLINE,
취소가 오면 그 자리에 세우고 CANCELED.

backend:=fake 는 pymycobot 없이 명령을 기록하고 fake_move_sec 뒤에 닿은
것으로 칩니다(PC 확인용). 팔 Pi 에는 frybot_interfaces 와 frybot_arm 만
올리므로 이 파일은 numpy·기구학·URDF 를 쓰지 않습니다.
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 2단계(실물 구동부, 정정 5)

import json
import math
import os
import threading
import time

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

from frybot_arm.arm_motion import JOINTS
from frybot_arm.arm_motion import cook_status_state
from frybot_interfaces.action import ArmJob
from frybot_interfaces.msg import ArmStatus

# pymycobot MyCobot280 명령 한계(도). 출처:
# docs/2026-11-20_SERVING_ARM_REST_POSE.md 1절(pymycobot 3.9.2)
LIMITS_DEG = ((-168, 168), (-135, 135), (-150, 150), (-145, 145),
              (-165, 165), (-180, 180))
GRIPPER_MIN, GRIPPER_MAX = 0, 100


# [수정 2026-12-01] 작업 지시 24 C: 주석 정정: Returns 에서
# gripper_open·gripper_closed 를 뺌(돌려주지 않음)
def load_arm_config(path: str, arm_id: str) -> dict:
    """자세 파일에서 한 팔의 구역을 읽고 검사한다.

    Args:
        path: config/cook_arm_poses.yaml 형식 파일.
        arm_id: 팔 이름(arms 의 키).

    Returns:
        dict: role, gripper(bool), base,
        jobs(작업 → {'steps', 'repeat', 'hold'}), speed, tolerance_deg,
        move_timeout.

    Raises:
        OSError: 파일을 읽지 못할 때.
        ValueError: 팔 구역이 없거나 자세·그리퍼 값이 잘못됐을 때.
    """
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    arms = data.get('arms') or {}
    if arm_id not in arms:
        raise ValueError(f'{arm_id}: {path} 에 이 팔의 구역이 없습니다'
                         f' (있는 팔: {sorted(arms)})')
    a = arms[arm_id] or {}

    def pose(name, values):
        if not isinstance(values, list) or len(values) != 6:
            raise ValueError(f'{name}: 관절값 6개가 필요합니다: {values}')
        out = [float(v) for v in values]
        for i, (v, (lo, hi)) in enumerate(zip(out, LIMITS_DEG,
                                              strict=True)):
            if not lo <= v <= hi:
                raise ValueError(
                    f'{name}: J{i + 1}={v} 가 한계 {lo}~{hi} 밖입니다')
        return out

    grip_open = int(a.get('gripper_open', GRIPPER_MAX))
    grip_closed = int(a.get('gripper_closed', GRIPPER_MIN))

    def step(name, s):
        if isinstance(s, dict) and 'gripper' in s:
            v = s['gripper']
            v = {'open': grip_open, 'closed': grip_closed}.get(v, v)
            if isinstance(v, bool) or not isinstance(v, int) \
                    or not GRIPPER_MIN <= v <= GRIPPER_MAX:
                raise ValueError(f'{name}: 그리퍼 값이 잘못됐습니다: {v}')
            return ('gripper', v)
        return ('pose', pose(name, s))

    jobs = {}
    for job, val in (a.get('jobs') or {}).items():
        spec = val if isinstance(val, dict) else {'steps': val}
        steps = [step(f'{arm_id}.{job}[{i}]', s)
                 for i, s in enumerate(spec.get('steps') or [])]
        jobs[job] = {'steps': steps, 'repeat': bool(spec.get('repeat')),
                     'hold': bool(spec.get('hold'))}
    return {'role': str(a.get('role', arm_id)),
            'gripper': bool(a.get('gripper', False)),
            'base': pose(f'{arm_id}.base', a.get('base', [0] * 6)),
            'jobs': jobs, 'speed': int(data.get('speed', 40)),
            'tolerance_deg': float(data.get('tolerance_deg', 3.0)),
            'move_timeout': float(data.get('move_timeout', 15.0))}


class FakeBackend:
    """pymycobot 대신 명령을 기록하는 가짜 팔(PC 확인용).

    send_angles 뒤 move_sec 동안 관절값이 목표로 직선 이동합니다.
    """

    def __init__(self, start, move_sec: float = 0.5) -> None:
        """시작 자세와 이동 시간을 정한다.

        Args:
            start: 시작 관절값(도).
            move_sec: 한 번 이동에 걸리는 시간(초).
        """
        self.move_sec = move_sec
        self.log = []
        self._from = list(start)
        self._to = list(start)
        self._t0 = 0.0
        self._lock = threading.Lock()

    def _now(self, t=None):
        t = time.time() if t is None else t
        a = 1.0 if self.move_sec <= 0 else min(
            1.0, (t - self._t0) / self.move_sec)
        return [f + (g - f) * a for f, g in zip(self._from, self._to,
                                                 strict=True)]

    def power_on(self) -> None:
        """서보 전원 켜기(기록만)."""
        self.log.append(('power_on',))

    def get_angles(self) -> list[float]:
        """지금 관절값(도)."""
        with self._lock:
            return self._now()

    def send_angles(self, target, speed: int) -> None:
        """목표 자세로 이동 시작."""
        with self._lock:
            self._from, self._to = self._now(), list(target)
            self._t0 = time.time()
        self.log.append(('send_angles', list(target), speed))

    def stop(self) -> None:
        """그 자리에 정지."""
        with self._lock:
            q = self._now()
            self._from, self._to = q, q
        self.log.append(('stop',))

    def set_gripper_value(self, value: int, speed: int) -> None:
        """그리퍼 값(기록만)."""
        self.log.append(('gripper', value, speed))


class MyCobotBackend:
    """pymycobot MyCobot280 을 그대로 감싼 실물 백엔드."""

    def __init__(self, port: str, baud: int) -> None:
        """직렬 포트를 연다(pymycobot 은 여기서만 import).

        Args:
            port: 직렬 포트.
            baud: 통신 속도.
        """
        from pymycobot.mycobot280 import MyCobot280
        self.mc = MyCobot280(port, baud)

    def power_on(self) -> None:
        """서보 전원 켜기."""
        self.mc.power_on()

    def get_angles(self):
        """관절값(도). 응답이 없으면 None."""
        a = self.mc.get_angles()
        return [float(v) for v in a] if isinstance(a, list) \
            and len(a) == 6 else None

    def send_angles(self, target, speed: int) -> None:
        """목표 자세로 이동."""
        self.mc.send_angles(list(target), speed)

    def stop(self) -> None:
        """그 자리에 정지."""
        self.mc.stop()

    def set_gripper_value(self, value: int, speed: int) -> None:
        """그리퍼 값."""
        self.mc.set_gripper_value(value, speed)


class JobRunner:
    """작업 하나를 자세 목록대로 실행한다(ROS 없이 시험 가능)."""

    def __init__(self, backend, cfg: dict, lock=None) -> None:
        """백엔드와 팔 설정을 받는다.

        Args:
            backend: FakeBackend 또는 MyCobotBackend.
            cfg: load_arm_config() 결과.
            lock: 백엔드 호출을 묶는 잠금(관절값 읽기와 섞이지 않게).
        """
        self.b = backend
        self.cfg = cfg
        self.lock = lock or threading.Lock()

    def spec(self, job: str, phase: str = ''):
        """작업의 자세 목록. job@phase 를 먼저 찾고 없으면 job."""
        jobs = self.cfg['jobs']
        if phase and f'{job}@{phase}' in jobs:
            return jobs[f'{job}@{phase}']
        return jobs.get(job)

    def run(self, job: str, phase: str, duration: float, canceled,
            feedback=None) -> str:
        """작업을 실행하고 결과 사유를 돌려준다.

        Args:
            job: 작업 이름.
            phase: Master 가 보낸 구간 이름(params_json 의 phase).
            duration: 목표 시간(초). hold·repeat 작업에만 씀.
            canceled: 취소 요청 여부를 돌려주는 함수.
            feedback: (단계 이름, 진행률) 을 받는 함수.

        Returns:
            'OK', 'CANCELED', 'NO_POSE', 'ARM_OFFLINE', 'ARM_TIMEOUT'.
        """
        spec = self.spec(job, phase)
        fb = feedback or (lambda *_: None)
        if spec is None or (not spec['steps'] and not spec['hold']):
            return 'NO_POSE'
        with self.lock:
            q = self.b.get_angles()
        if q is None:
            return 'ARM_OFFLINE'
        if spec['hold']:
            t0 = time.time()
            while time.time() - t0 < duration:
                if canceled():
                    return 'CANCELED'
                fb('hold', min(1.0, (time.time() - t0) / max(duration,
                                                               1e-6)))
                time.sleep(0.05)
            return 'OK'
        with self.lock:
            self.b.power_on()
        steps = spec['steps']
        t0 = time.time()
        rounds = 0
        while True:
            for i, (kind, val) in enumerate(steps):
                if canceled():
                    self._halt()
                    return 'CANCELED'
                if kind == 'gripper':
                    if self.cfg['gripper']:
                        with self.lock:
                            self.b.set_gripper_value(val, self.cfg['speed'])
                else:
                    reason = self._move(val, canceled)
                    if reason != 'OK':
                        return reason
                fb(f'step{i + 1}', (i + 1) / len(steps))
            rounds += 1
            if not spec['repeat'] or time.time() - t0 >= duration:
                break
        if spec['repeat']:
            reason = self._move(self.cfg['base'], canceled)
            if reason != 'OK':
                return reason
        return 'OK'

    def _move(self, target, canceled) -> str:
        """자세 하나로 이동하고 닿기·취소·시간 초과를 기다린다."""
        with self.lock:
            self.b.send_angles(target, self.cfg['speed'])
        t0 = time.time()
        tol = self.cfg['tolerance_deg']
        while True:
            if canceled():
                self._halt()
                return 'CANCELED'
            with self.lock:
                a = self.b.get_angles()
            if a and max(abs(x - y) for x, y in zip(a, target,
                                                    strict=True)) < tol:
                return 'OK'
            if time.time() - t0 > self.cfg['move_timeout']:
                self._halt()
                return 'ARM_TIMEOUT'
            time.sleep(0.05)

    def _halt(self) -> None:
        """팔을 그 자리에 세운다."""
        with self.lock:
            self.b.stop()


class CookArmDriver(Node):
    """조리 팔 한 대의 실물 구동부(ArmJob 액션 서버)."""

    def __init__(self) -> None:
        super().__init__('cook_arm_driver')
        p = self.declare_parameter
        self.arm_id = p('arm_id', 'cook_arm_b').value
        path = p('poses_file', '').value or self._default_poses()
        self.cfg = load_arm_config(path, self.arm_id)
        # [수정 2026-12-01] 작업 지시 24 F4: speed 를 한 번만 선언. 전에는
        # 두 번 선언해 0 이 아닌 값을 주면 ParameterAlreadyDeclared 로 기동 실패
        speed = int(p('speed', 0).value)
        if speed:
            self.cfg['speed'] = speed
        backend = p('backend', 'pymycobot').value
        if backend == 'fake':
            self.backend = FakeBackend(self.cfg['base'],
                                       float(p('fake_move_sec', 0.5).value))
        else:
            self.backend = MyCobotBackend(p('port', '/dev/ttyJETCOBOT').value,
                                          int(p('baud', 1000000).value))
        self.lock = threading.Lock()
        self.runner = JobRunner(self.backend, self.cfg, self.lock)
        self.busy = threading.Lock()
        # [수정 2026-12-01] 작업 지시 24 F2: 노드를 끌 때(Ctrl+C·SIGTERM)
        # 실행 중인 작업도 멈추게 하는 표시
        self.stopping = threading.Event()
        self.job, self.task_id, self.error = 'IDLE', '', ''
        # [수정 2026-12-01] 작업 지시 24 arm A-7 삭제: self.q_deg(쓰기만 함)
        cb = ReentrantCallbackGroup()
        self.pub_js = self.create_publisher(
            JointState, f'/{self.arm_id}/joint_states', 10)
        self.pub_status = self.create_publisher(
            ArmStatus, '/fleet/arm_status', 20)
        ActionServer(self, ArmJob, f'/{self.arm_id}/arm_job',
                     execute_callback=self._job, goal_callback=self._goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        self.create_timer(0.2, self._publish, callback_group=cb)
        self.create_timer(0.5, self._status, callback_group=cb)
        jobs = ', '.join(sorted(self.cfg['jobs']))
        self.get_logger().info(
            f'{self.arm_id} ({self.cfg["role"]}) ready, backend {backend},'
            f' gripper {"on" if self.cfg["gripper"] else "off"},'
            f' jobs: {jobs}, poses: {path}')

    @staticmethod
    def _default_poses() -> str:
        """설치된 config/cook_arm_poses.yaml."""
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('frybot_arm'),
                            'config', 'cook_arm_poses.yaml')

    def _goal(self, goal: ArmJob.Goal) -> GoalResponse:
        """다른 작업을 하는 중이면 받지 않는다."""
        if self.busy.locked():
            self.get_logger().warning(f'{goal.job} 거절: 다른 작업 수행 중')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _job(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """작업 하나를 실행한다(자세 목록대로, 키프레임은 쓰지 않음)."""
        g = gh.request
        try:
            params = json.loads(g.params_json or '{}')
        except json.JSONDecodeError:
            params = {}
        phase = str(params.get('phase', ''))
        with self.busy:
            self.job = g.job
            self.task_id = params.get('cook_task_id', '') or g.task_id
            # [수정 2026-12-01] 작업 지시 24 F2: 취소뿐 아니라 노드 종료도
            # 멈춤 조건(전에는 Ctrl+C 뒤에도 다음 send_angles 가 나갈 수 있었음)
            reason = self.runner.run(
                g.job, phase, float(g.duration),
                lambda: self._stop_requested(gh),
                lambda name, pr: gh.publish_feedback(ArmJob.Feedback(
                    phase=f'{g.job}:{name}', progress=float(pr))))
            self.job = 'IDLE'
        self.error = 'ARM_OFFLINE' if reason == 'ARM_OFFLINE' else ''
        if reason == 'OK':
            gh.succeed()
        elif reason == 'CANCELED':
            gh.canceled()
        else:
            gh.abort()
        msg = f'{g.job}{"@" + phase if phase else ""}: {reason}'
        if reason == 'OK':
            self.get_logger().info(msg)
        else:
            self.get_logger().warning(msg)
        return ArmJob.Result(success=reason == 'OK', reason=reason)

    # [수정 2026-12-01] 작업 지시 24 F2: 신규
    def _stop_requested(self, gh) -> bool:
        """작업을 멈춰야 하는지(취소 요청, 노드 종료, ROS 종료).

        Args:
            gh: 실행 중인 목표 핸들.

        Returns:
            멈춰야 하면 True.
        """
        return (gh.is_cancel_requested or self.stopping.is_set()
                or not rclpy.ok())

    def _publish(self) -> None:
        """관절값을 라디안으로 발행한다(읽지 못하면 쉼)."""
        with self.lock:
            a = self.backend.get_angles()
        if a is None:
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = JOINTS
        js.position = [math.radians(v) for v in a]
        self.pub_js.publish(js)

    def _status(self) -> None:
        """/fleet/arm_status: arm_controller 와 같은 상태 이름."""
        busy = self.job != 'IDLE'
        # [수정 2026-12-01] 작업 지시 24 arm B-8: 상태 이름은
        # arm_motion.cook_status_state 로
        state = cook_status_state(self.job)
        self.pub_status.publish(ArmStatus(
            stamp=self.get_clock().now().to_msg(), arm_id=self.arm_id,
            state=state, job=self.job if busy else '',
            task_id=self.task_id if busy else '', error=self.error))


def main() -> None:
    """cook_arm_driver 노드를 띄운다."""
    rclpy.init()
    node = CookArmDriver()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        # 노드를 끄면(Ctrl+C) 움직이던 팔을 그 자리에 세움
        # [수정 2026-12-01] 작업 지시 24 F2: 실행 중인 작업 스레드에 멈춤을
        # 알리고(다음 자세를 보내지 않게) 끝날 때까지 최대 2 s 기다린 뒤 한
        # 번 더 세움
        node.stopping.set()
        with node.lock:
            node.backend.stop()
        t0 = time.time()
        while node.busy.locked() and time.time() - t0 < 2.0:
            time.sleep(0.05)
        with node.lock:
            node.backend.stop()


if __name__ == '__main__':
    main()
