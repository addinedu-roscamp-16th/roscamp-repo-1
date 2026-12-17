"""조리 팔 실물 구동부: JetCobot 280 한 대를 pymycobot 으로 움직인다.

arm_controller(대역)와 같은 인터페이스로 떠서 대신 씁니다.
  액션  /<arm_id>/arm_job (ArmJob, Master Controller 가 보냄)
  토픽  /fleet/arm_status (ArmStatus, 2 Hz), /<arm_id>/joint_states (5 Hz)

  ros2 launch frybot_arm cook_arm.launch.py arm_id:=cook_arm_b
  ros2 run frybot_arm cook_arm_driver --ros-args -p arm_id:=cook_arm_a \
      -p backend:=fake

작업마다 config/cook_arm_poses.yaml 의 그 팔 구역(arms.<arm_id>)에 적힌
자세 목록을 send_angles 로 차례로 보냅니다(Master 가 실어 보낸 키프레임은
쓰지 않음). 자리 표시 동작은 PLACE_HANDOFF 뿐이고 나머지는 팀 동작 JSON 의
구간입니다([수정 2026-12-11] 작업 지시 48 E(T-115): 5단계 볶음밥용 POUR·
FETCH_BOWL·STIR_FRY·STIR_ASSIST·WOK_HOLD 를 자세 파일에서 지움). 구역에
없는 작업은
NO_POSE, 제시간에 못 닿으면 ARM_TIMEOUT, 팔이 응답하지 않으면 ARM_OFFLINE,
취소가 오면 그 자리에 세우고 CANCELED.
[수정 2026-12-04] 팀 동작 JSON 의 시간 구간(motion·windows)을 적은 작업은
궤적 재생: 시작 자세로 천천히 간 뒤 팀 재생기(lead 방식)처럼 hz 번/초
'lead 초 앞 자세'를 send_angles 로 흘려 보내고 그리퍼 명령을 그 시각에
냅니다. 작업은 job@구간/메뉴 → job/메뉴 → job@구간 → job 순서로 찾습니다.

[수정 2026-12-05] 작업 지시 35 C: 작업 RECOVER(자세 파일에 없어도 받음)는
그리퍼를 연 뒤(있으면) base 자세로 속도 20 으로 돌아갑니다.

backend:=fake 는 pymycobot 없이 명령을 기록하고 fake_move_sec 뒤에 닿은
것으로 칩니다(PC 확인용). 팔 Pi 에는 frybot_interfaces 와 frybot_arm 만
올리므로 이 파일은 numpy·기구학·URDF 를 쓰지 않습니다.

[수정 2026-12-10] 젯코봇 도구 동작 자세 단위(params_json 의 play = "steps"):
Master 가 config/cell_motions.yaml 의 셀 작업(예: COOK_FRIED_RICE)을 자세마다
하위 작업 하나로 보냄. 키프레임 하나 = 자세 하나(label 'gripper:<값>' 이면
그리퍼, 'pose:first' 이면 STEP_FIRST_SPEED 로 천천히). send_angles 1번 →
닿거나 멈출 때까지 기다림 → STEP_DWELL 쉼(젯코봇 도구 자세 단위 재생과 같음).
설명: frybot_arm/tool_motion.py
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 2단계(실물 구동부, 정정 5)

# [수정 2026-12-11] 작업 지시 48 C(T-113): params_json 은 job_params 로 읽어
# import json 삭제
import math
import os
# [수정 2026-12-14] 작업 지시 54(T-122): 종료 신호를 직접 받음
import signal
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.action import GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
import yaml

from frybot_arm import job_params
from frybot_arm import team_motion
# [수정 2026-12-10] 젯코봇 도구 동작 자세 단위
from frybot_arm import tool_motion
from frybot_arm.arm_motion import JOINTS
from frybot_arm.arm_motion import cook_status_state
from frybot_arm.fms_watch import FmsWatch
from frybot_interfaces.action import ArmJob
from frybot_interfaces.msg import ArmStatus
from frybot_interfaces.msg import FleetHeartbeat

# pymycobot MyCobot280 명령 한계(도). 출처:
# docs/2026-11-20_SERVING_ARM_REST_POSE.md 1절(pymycobot 3.9.2)
LIMITS_DEG = ((-168, 168), (-135, 135), (-150, 150), (-145, 145),
              (-165, 165), (-180, 180))
GRIPPER_MIN, GRIPPER_MAX = 0, 100
# [수정 2026-12-04] 궤적 재생: 시작 자세로 갈 때의 속도(팀 재생기와 같음)와
# 피드백 간격(초)
TRAJ_START_SPEED = 20
_TRAJ_FB_SEC = 0.2
# [수정 2026-12-05] 작업 지시 35 C: 대기 자세 복귀 작업. 그리퍼가 있으면 연
# 뒤 base 자세로 저속(2026-12-05 수동 복귀와 같은 속도 20) 이동. 중간 자세
# 에서 base 로 가는 직선 이동의 두 팔·웍 간섭은 검증되지 않음(실기기 확인
# 필요). 이동 제한 시간은 move_timeout 과 RECOVER_TIMEOUT 중 큰 값
RECOVER_JOB = 'RECOVER'
RECOVER_SPEED = 20
RECOVER_TIMEOUT = 30.0
# [수정 2026-12-10] 젯코봇 도구 동작 자세 단위(젯코봇 도구 server.py 와 같은 값)
STEP_FIRST_SPEED = 20  # 팔마다 첫 자세로 갈 때 속도
STEP_DWELL = 0.5       # 자세에 닿은 뒤 쉬는 시간(초)
STEP_GRIP = 1.0        # 그리퍼 명령 뒤 기다리는 시간(초)
STEP_TOL_DEG = 10.0    # 멈췄을 때 이보다 많이 어긋나면 실패
# [수정 2026-12-11] 작업 지시 48 C(R05-09 b, T-113): 수락한 목표의 실행이
# 이 시간(초) 안에 시작되지 않으면 작업 잠금을 풂
EXEC_START_SEC = 5.0
STILL_DEG, STILL_N = 0.3, 6   # 관절이 이만큼 안 변하는 읽기가 N 번이면 멈춤
# [수정 2026-12-14] 작업 지시 54(T-122): 노드 종료(SIGINT·SIGTERM)로 멈춘 작업의
# 결과 사유. 취소 요청이 없던 목표라 canceled 가 아닌 abort 로 돌려줌
SHUTDOWN_REASON = 'SHUTDOWN'
# 종료 신호 뒤 실행 중인 작업이 멈추고 결과를 보낼 때까지 기다리는 최대 시간(s)
SHUTDOWN_GRACE_SEC = 2.0
# 종료 신호 뒤 이 시간(s) 안에 프로세스가 끝나지 않으면 바로 끝냄(launch 는
# SIGINT 5 s 뒤 SIGTERM, 그 10 s 뒤 SIGKILL)
EXIT_LIMIT_SEC = 4.0


# [수정 2026-12-04] 신규: 구동부와 Master 가 같은 순서로 작업을 찾음
def find_spec(jobs: dict, job: str, phase: str = '', menu: str = ''):
    """작업 값을 찾는다: job@phase/menu → job/menu → job@phase → job.

    Args:
        jobs: load_arm_config() 의 jobs.
        job: 작업 이름.
        phase: 구간 이름(params_json 의 phase).
        menu: 메뉴(params_json 의 menu).

    Returns:
        작업 값 dict 또는 None.
    """
    keys = []
    if phase and menu:
        keys.append(f'{job}@{phase}/{menu}')
    if menu:
        keys.append(f'{job}/{menu}')
    if phase:
        keys.append(f'{job}@{phase}')
    keys.append(job)
    for k in keys:
        if k in jobs:
            return jobs[k]
    return None


def load_arm_config(path: str, arm_id: str) -> dict:
    """자세 파일에서 한 팔의 구역을 읽고 검사한다.

    Args:
        path: config/cook_arm_poses.yaml 형식 파일.
        arm_id: 팔 이름(arms 의 키).

    Returns:
        dict: role, gripper(bool), base,
        jobs(작업 → {'steps', 'repeat', 'hold', 'traj'}), speed,
        tolerance_deg, move_timeout. traj 는 궤적 재생 작업의
        team_motion.Segment(아니면 None). [수정 2026-12-04] traj 추가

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

    # [수정 2026-12-04] 팀 동작 JSON: 최상위 motions(이름 → config 기준
    # 경로)와 팔의 motion_robot(팀 로봇 이름)으로 그 팔의 궤적을 고름
    tracks = {}

    def traj(name, spec):
        mname = spec['motion']
        rel = (data.get('motions') or {}).get(mname)
        if not rel:
            raise ValueError(f'{name}: motions 에 {mname!r} 이 없습니다')
        if mname not in tracks:
            mpath = rel if os.path.isabs(rel) else os.path.join(
                os.path.dirname(os.path.abspath(path)), rel)
            tracks[mname] = team_motion.load_tracks(mpath)
        robot = spec.get('robot') or a.get('motion_robot')
        if robot not in tracks[mname]:
            raise ValueError(f'{name}: {mname} 에 로봇 {robot!r} 이 없습니다'
                             f' (있는 로봇: {sorted(tracks[mname])})')
        seg = team_motion.cut(tracks[mname][robot], spec.get('windows')
                              or [], float(spec.get('join_tol_deg',
                                                    team_motion.JOIN_TOL_DEG)))
        for k in ('speed', 'lead', 'hz'):
            if k in spec:
                seg.hint[k] = spec[k]
        for i, q in enumerate(seg.angles):
            pose(f'{name}@{seg.times[i]:.2f}s', [round(v, 2) for v in q])
        for _, v in seg.grips:
            step(name, {'gripper': v})
        return seg

    jobs = {}
    for job, val in (a.get('jobs') or {}).items():
        spec = val if isinstance(val, dict) else {'steps': val}
        steps = [step(f'{arm_id}.{job}[{i}]', s)
                 for i, s in enumerate(spec.get('steps') or [])]
        jobs[job] = {'steps': steps, 'repeat': bool(spec.get('repeat')),
                     'hold': bool(spec.get('hold')),
                     'traj': (traj(f'{arm_id}.{job}', spec)
                              if spec.get('motion') else None)}
    return {'role': str(a.get('role', arm_id)),
            'gripper': bool(a.get('gripper', False)),
            # [수정 2026-12-05] 작업 지시 35 C: RECOVER 가 여는 값
            'gripper_open': grip_open,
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

    # [수정 2026-12-04] 궤적 재생용: 흘려 보내기·fresh mode(기록만)
    def stream_angles(self, target, speed: int) -> None:
        """궤적 재생 중 목표 자세(기다리지 않음)."""
        with self._lock:
            self._from, self._to = self._now(), list(target)
            self._t0 = time.time()
        self.log.append(('stream', list(target), speed))

    def get_fresh_mode(self) -> int:
        """지금 fresh mode(가짜: 마지막으로 정한 값, 처음 0)."""
        return getattr(self, '_fresh', 0)

    def set_fresh_mode(self, mode: int) -> None:
        """Fresh mode 를 정한다(기록만)."""
        self._fresh = mode
        self.log.append(('fresh_mode', mode))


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

    # [수정 2026-12-04] 궤적 재생용(팀 robot_link/agent.py send_fast 참고).
    # send_angles 는 닿을 때까지 돌아오지 않을 수 있어(jetcobot1 약 1.6초)
    # _async=True 로 보내고, 그 인자가 없는 판이면 그냥 보냄(실기기 확인 필요)
    def stream_angles(self, target, speed: int) -> None:
        """궤적 재생 중 목표 자세(기다리지 않음)."""
        if not getattr(self, '_no_async', False):
            try:
                self.mc.send_angles(list(target), speed, _async=True)
                return
            except TypeError as e:
                if '_async' not in str(e):
                    raise
                self._no_async = True
        self.mc.send_angles(list(target), speed)

    def get_fresh_mode(self):
        """지금 fresh mode(1: 새 명령으로 바로 바꿈, 0: 줄 세움)."""
        return self.mc.get_fresh_mode()

    def set_fresh_mode(self, mode: int) -> None:
        """Fresh mode 를 정한다."""
        self.mc.set_fresh_mode(mode)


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

    # [수정 2026-12-04] menu 추가(find_spec 순서로 찾음)
    def spec(self, job: str, phase: str = '', menu: str = ''):
        """작업 값. job@phase/menu → job/menu → job@phase → job."""
        return find_spec(self.cfg['jobs'], job, phase, menu)

    def run(self, job: str, phase: str, duration: float, canceled,
            feedback=None, menu: str = '') -> str:
        """작업을 실행하고 결과 사유를 돌려준다.

        Args:
            job: 작업 이름.
            phase: Master 가 보낸 구간 이름(params_json 의 phase).
            duration: 목표 시간(초). hold·repeat 작업에만 씀.
            canceled: 취소 요청 여부를 돌려주는 함수.
            feedback: (단계 이름, 진행률) 을 받는 함수.
            menu: 메뉴(params_json 의 menu). [수정 2026-12-04] 추가

        Returns:
            'OK', 'CANCELED', 'NO_POSE', 'ARM_OFFLINE', 'ARM_TIMEOUT'.
        """
        fb = feedback or (lambda *_: None)
        # [수정 2026-12-05] 작업 지시 35 C: 대기 자세 복귀(자세 파일과 무관)
        if job == RECOVER_JOB:
            return self._recover(canceled, fb)
        spec = self.spec(job, phase, menu)
        # [수정 2026-12-04] 궤적 재생 작업도 받음
        if spec is None or (not spec['steps'] and not spec['hold']
                            and spec.get('traj') is None):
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
        # [수정 2026-12-04] 팀 동작 구간 재생
        if spec.get('traj') is not None:
            return self._play(spec['traj'], canceled, fb)
        steps = spec['steps']
        t0 = time.time()
        rounds = 0
        while True:
            for i, (kind, val) in enumerate(steps):
                if canceled():
                    self._halt()
                    return 'CANCELED'
                if kind == 'gripper':
                    # [수정 2026-12-14] 작업 지시 54(T-122)
                    if self.cfg['gripper'] and not self._cmd(
                            canceled, self.b.set_gripper_value, val,
                            self.cfg['speed']):
                        self._halt()
                        return 'CANCELED'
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

    # [수정 2026-12-04] speed 인자 추가(궤적 시작 자세로 갈 때 천천히)
    def _move(self, target, canceled, speed: int | None = None) -> str:
        """자세 하나로 이동하고 닿기·취소·시간 초과를 기다린다."""
        # [수정 2026-12-14] 작업 지시 54(T-122): 확인과 명령을 한 잠금 안에서
        if not self._cmd(canceled, self.b.send_angles, target,
                         speed or self.cfg['speed']):
            self._halt()
            return 'CANCELED'
        return self._wait(target, canceled)

    # [수정 2026-12-05] 작업 지시 35 C: timeout 인자(RECOVER 가 더 길게 씀)
    def _wait(self, target, canceled, timeout: float | None = None) -> str:
        """[수정 2026-12-04] _move 에서 나눔: 닿기·취소·시간 초과 대기."""
        limit = self.cfg['move_timeout'] if timeout is None else timeout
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
            if time.time() - t0 > limit:
                self._halt()
                return 'ARM_TIMEOUT'
            time.sleep(0.05)

    # [수정 2026-12-05] 작업 지시 35 C: 신규
    def _recover(self, canceled, fb) -> str:
        """그리퍼를 열고(있으면) base 자세로 천천히 돌아간다.

        Args:
            canceled: 멈춤 요청 여부를 돌려주는 함수(취소·관제 정지).
            fb: (단계 이름, 진행률) 을 받는 함수.

        Returns:
            'OK', 'CANCELED', 'ARM_TIMEOUT', 'ARM_OFFLINE'.
        """
        with self.lock:
            q = self.b.get_angles()
        if q is None:
            return 'ARM_OFFLINE'
        if canceled():
            return 'CANCELED'
        with self.lock:
            self.b.power_on()
        if self.cfg['gripper']:
            fb('gripper_open', 0.1)
            with self.lock:
                self.b.set_gripper_value(self.cfg['gripper_open'],
                                         self.cfg['speed'])
        fb('to_base', 0.2)
        # [수정 2026-12-14] 작업 지시 54(T-122)
        if not self._cmd(canceled, self.b.send_angles, self.cfg['base'],
                         RECOVER_SPEED):
            self._halt()
            return 'CANCELED'
        reason = self._wait(self.cfg['base'], canceled,
                            max(self.cfg['move_timeout'], RECOVER_TIMEOUT))
        if reason == 'OK':
            fb('to_base', 1.0)
        return reason

    # [수정 2026-12-10] 신규: 젯코봇 도구 동작 자세 단위(play = "steps")
    def step(self, keyframes, speed: int, canceled, feedback=None) -> str:
        """자세 하나(또는 그리퍼 단계)를 실행하고 결과 사유를 돌려준다.

        Args:
            keyframes: [{'t', 'q': 도 6개, 'label'}] 하나. label 이
                'gripper:<값>' 이면 그리퍼, 'pose:first' 이면 느린 속도.
            speed: send_angles 속도(1~100).
            canceled: 취소 요청 여부를 돌려주는 함수.
            feedback: (단계 이름, 진행률) 을 받는 함수.

        Returns:
            'OK', 'CANCELED', 'NO_POSE', 'ARM_OFFLINE', 'ARM_TIMEOUT'.
        """
        fb = feedback or (lambda *_: None)
        if len(keyframes) != 1:
            return 'NO_POSE'
        k = keyframes[0]
        label = str(k.get('label', ''))
        if label.startswith(tool_motion.GRIP_LABEL):
            try:
                v = int(float(label[len(tool_motion.GRIP_LABEL):]))
            except ValueError:
                return 'NO_POSE'
            if not GRIPPER_MIN <= v <= GRIPPER_MAX:
                return 'NO_POSE'
            # [수정 2026-12-14] 작업 지시 54(T-122)
            if self.cfg['gripper'] and not self._cmd(
                    canceled, self.b.set_gripper_value, v,
                    self.cfg['speed']):
                self._halt()
                return 'CANCELED'
            if self._pause(STEP_GRIP, canceled):
                return 'CANCELED'
            fb('gripper', 1.0)
            return 'OK'
        try:
            q = [float(v) for v in k['q']]
        except (KeyError, TypeError, ValueError):
            return 'NO_POSE'
        if len(q) != 6 or not all(lo <= v <= hi
                                  for v, (lo, hi) in zip(q, LIMITS_DEG)):
            return 'NO_POSE'
        with self.lock:
            a = self.b.get_angles()
        if a is None:
            return 'ARM_OFFLINE'
        first = label == tool_motion.FIRST_LABEL
        if first:
            with self.lock:
                self.b.power_on()
        reason = self._settle(q, canceled,
                              min(speed, STEP_FIRST_SPEED) if first else speed)
        if reason != 'OK':
            return reason
        if self._pause(STEP_DWELL, canceled):
            return 'CANCELED'
        fb('pose', 1.0)
        return 'OK'

    def _pause(self, sec: float, canceled) -> bool:
        """sec 초 기다린다. 그 사이 취소가 오면 팔을 세우고 True."""
        t0 = time.time()
        while time.time() - t0 < sec:
            if canceled():
                self._halt()
                return True
            time.sleep(0.05)
        return False

    def _settle(self, target, canceled, speed: int) -> str:
        """send_angles 1번 뒤 닿거나 멈출 때까지 기다린다.

        닿음 = 모든 관절 오차가 tolerance_deg 미만. 그 전에 관절이 멈추면
        (STILL_N 번 읽는 동안 STILL_DEG 미만 변화) 오차가 STEP_TOL_DEG
        미만이면 OK, 넘으면 팔을 세우고 ARM_TIMEOUT.
        """
        # [수정 2026-12-14] 작업 지시 54(T-122): 확인과 명령을 한 잠금 안에서
        if not self._cmd(canceled, self.b.send_angles, target, speed):
            self._halt()
            return 'CANCELED'
        t0 = time.time()
        tol = self.cfg['tolerance_deg']
        prev, still = None, 0
        while True:
            if canceled():
                self._halt()
                return 'CANCELED'
            with self.lock:
                a = self.b.get_angles()
            if a:
                err = max(abs(x - y) for x, y in zip(a, target, strict=True))
                if err < tol:
                    return 'OK'
                if prev is not None and max(
                        abs(x - y) for x, y in zip(a, prev)) < STILL_DEG:
                    still += 1
                else:
                    still = 0
                prev = a
                if still >= STILL_N and time.time() - t0 > 0.5:
                    if err < STEP_TOL_DEG:
                        return 'OK'
                    self._halt()
                    return 'ARM_TIMEOUT'
            if time.time() - t0 > self.cfg['move_timeout']:
                self._halt()
                return 'ARM_TIMEOUT'
            time.sleep(0.05)

    def _halt(self) -> None:
        """팔을 그 자리에 세운다."""
        with self.lock:
            self.b.stop()

    # [수정 2026-12-14] 작업 지시 54(T-122): 신규. 종료 신호 처리
    # (CookArmDriver.begin_shutdown)는 멈춤 표시를 켠 뒤 같은 잠금을 잡고
    # 팔을 세우므로, 표시가 켜진 뒤에는 자세·그리퍼 명령이 나가지 않음.
    # 전에는 확인과 전송 사이에 표시가 켜지면 명령 하나가 더 나갈 수 있었음
    def _cmd(self, canceled, fn, *args) -> bool:
        """멈춤 요청이 없을 때만 백엔드 명령 하나를 보낸다.

        Args:
            canceled: 멈춤 요청 여부를 돌려주는 함수.
            fn: 백엔드 명령(send_angles, set_gripper_value 등).
            *args: fn 의 인자.

        Returns:
            보냈으면 True, 멈춤 요청이 있어 보내지 않았으면 False.
        """
        with self.lock:
            if canceled():
                return False
            fn(*args)
            return True

    # [수정 2026-12-04] 신규: 팀 동작 구간 재생(팀 재생기 lead 방식)
    def _play(self, seg, canceled, fb) -> str:
        """궤적 구간을 재생한다.

        1) 그리퍼 시작 값(grip0)을 맞추고, 2) 시작 자세가 tolerance 밖이면
        TRAJ_START_SPEED 로 가서 닿을 때까지 기다린 뒤, 3) fresh mode 1 에서
        hz 번/초 '(지금 + lead) 초의 자세'를 stream_angles 로 보내고 그리퍼
        명령은 그 시각(앞당기지 않음)에 내며, 4) 끝 자세에 닿기를 기다립니다.
        취소되면 그 자리에 세웁니다.

        Args:
            seg: team_motion.Segment.
            canceled: 취소 요청 여부를 돌려주는 함수.
            fb: (단계 이름, 진행률) 을 받는 함수.

        Returns:
            'OK', 'CANCELED', 'ARM_TIMEOUT', 'ARM_OFFLINE'.
        """
        hint = seg.hint
        speed = int(hint.get('speed', team_motion.DEFAULT_HINT['speed']))
        lead = float(hint.get('lead', team_motion.DEFAULT_HINT['lead']))
        period = 1.0 / float(hint.get('hz', team_motion.DEFAULT_HINT['hz']))
        grip = self.cfg['gripper']
        if grip and seg.grip0 is not None:
            with self.lock:
                self.b.set_gripper_value(seg.grip0, self.cfg['speed'])
        with self.lock:
            q = self.b.get_angles()
        if q is None:
            return 'ARM_OFFLINE'
        start = seg.angles[0]
        if max(abs(a - b) for a, b in zip(q, start, strict=True)) \
                >= self.cfg['tolerance_deg']:
            fb('to_start', 0.0)
            reason = self._move(start, canceled, TRAJ_START_SPEED)
            if reason != 'OK':
                return reason
        with self.lock:
            prev_mode = self.b.get_fresh_mode()
            if prev_mode != 1:
                self.b.set_fresh_mode(1)
        pend = list(seg.grips)
        dur = seg.duration
        try:
            t0 = time.time()
            nxt, last_fb = t0, -1.0
            while True:
                if canceled():
                    self._halt()
                    return 'CANCELED'
                t = time.time() - t0
                target = team_motion.angle_at(seg.times, seg.angles,
                                              t + lead)
                # [수정 2026-12-14] 작업 지시 54(T-122)
                if not self._cmd(canceled, self.b.stream_angles,
                                 [round(v, 2) for v in target], speed):
                    self._halt()
                    return 'CANCELED'
                while pend and pend[0][0] <= t:
                    _, gv = pend.pop(0)
                    if grip:
                        with self.lock:
                            self.b.set_gripper_value(gv, self.cfg['speed'])
                if t - last_fb >= _TRAJ_FB_SEC:
                    fb('traj', min(1.0, t / dur) if dur > 0 else 1.0)
                    last_fb = t
                if t >= dur:
                    break
                nxt += period
                time.sleep(max(0.0, nxt - time.time()))
        finally:
            if isinstance(prev_mode, int) and 0 <= prev_mode != 1:
                with self.lock:
                    self.b.set_fresh_mode(prev_mode)
        for _, gv in pend:
            if grip:
                with self.lock:
                    self.b.set_gripper_value(gv, self.cfg['speed'])
        reason = self._wait(seg.angles[-1], canceled)
        if reason == 'OK':
            fb('traj', 1.0)
        return reason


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
        # [수정 2026-12-11] 작업 지시 48 C(R05-09 b, T-113): 수락(_goal)했는데
        # 실행(_job)이 시작되지 않은 목표의 수락 시각(monotonic, None = 없음).
        # EXEC_START_SEC 넘게 시작되지 않으면 _status 가 잠금을 풂.
        # _claim 은 이 값과 잠금 주인을 바꿀 때 잡음
        self._claim = threading.Lock()
        self._accepted_at = None
        # [수정 2026-12-01] 작업 지시 24 F2: 노드를 끌 때(Ctrl+C·SIGTERM)
        # 실행 중인 작업도 멈추게 하는 표시
        self.stopping = threading.Event()
        self.job, self.task_id, self.error = 'IDLE', '', ''
        # [수정 2026-12-05] 작업 지시 28 10.2 2번: 관제 생존 신호 감시. 한 번
        # 받은 뒤 fms_timeout(s, 0 이하면 끊김은 안 봄) 넘게 끊기거나 정지
        # 목록에 자기 팔 이름이 있으면 작업을 멈추고 FMS_LOST·E_STOP 으로 끝냄
        # [수정 2026-12-17] 작업 지시 71(T-134): fms_required 면 신호를 한 번도
        # 못 받았을 때 시작하지 않음(매장 기동에서 켬)
        self.fms = FmsWatch(float(p('fms_timeout', 3.0).value),
                            [self.arm_id], p('fms_required', False).value)
        self.fms_warned = False   # 생존 신호 없이 작업한다는 경고를 냈는지
        cb = ReentrantCallbackGroup()
        # [수정 2026-12-05] 작업 지시 35 A(T-99): 타이머와 생존 신호 구독을
        # 각자 상호 배타 그룹으로. 전에는 모두 cb 하나라 관절값 읽기가 느리면
        # 잠금을 기다리는 _publish 가 실행기 스레드를 채워 생존 신호 콜백이
        # 3 s 넘게 돌지 못하고 FMS_LOST 로 멈췄음
        cb_timer = MutuallyExclusiveCallbackGroup()
        cb_fms = MutuallyExclusiveCallbackGroup()
        self._hb_last = None      # 마지막 생존 신호 수신 시각(monotonic)
        self._hb_gap_max = 0.0    # 작업 중 가장 긴 수신 간격(s)
        self.pub_js = self.create_publisher(
            JointState, f'/{self.arm_id}/joint_states', 10)
        self.pub_status = self.create_publisher(
            ArmStatus, '/fleet/arm_status', 20)
        ActionServer(self, ArmJob, f'/{self.arm_id}/arm_job',
                     execute_callback=self._job, goal_callback=self._goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        # [수정 2026-12-05] 작업 지시 35 A(T-99): cb → cb_timer, cb_fms
        self.create_timer(0.2, self._publish, callback_group=cb_timer)
        self.create_timer(0.5, self._status, callback_group=cb_timer)
        # [수정 2026-12-05] 작업 지시 28 10.2 2번
        self.create_subscription(
            FleetHeartbeat, '/fms/heartbeat', self._on_heartbeat, 10,
            callback_group=cb_fms)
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

    # [수정 2026-12-05] 작업 지시 28 10.2 2·3번: 수락 때 작업 잠금을 기다리지
    # 않고 잡음(검사와 획득을 한 번에, 전에는 locked() 검사 뒤 _job 에서 잡아
    # 거의 동시에 온 두 번째 목표가 대기 뒤 실행됨). 잠금은 _job 이 끝날 때
    # 풂. 관제 정지 중(정지 목록·끊김)이면 받지 않음
    def _goal(self, goal: ArmJob.Goal) -> GoalResponse:
        """다른 작업 중이거나 관제가 세운 동안이면 받지 않는다.

        Args:
            goal: 받은 목표.

        Returns:
            ACCEPT 면 작업 잠금(busy)을 잡은 상태.
        """
        # [수정 2026-12-14] 작업 지시 54(T-122): 종료 중이면 받지 않음.
        # 전에는 종료 신호 뒤에도 Master 가 보낸 다음 자세 목표를 받아 실행함
        if self.stopping.is_set():
            self.get_logger().warning(f'{goal.job} 거절: 구동부 종료 중')
            return GoalResponse.REJECT
        why = self.fms.reason()
        if why:
            self.get_logger().warning(f'{goal.job} 거절: {why}')
            return GoalResponse.REJECT
        if not self.busy.acquire(blocking=False):
            self.get_logger().warning(f'{goal.job} 거절: 다른 작업 수행 중')
            return GoalResponse.REJECT
        # [수정 2026-12-11] 작업 지시 48 C(T-113): 실행 시작을 기다림
        with self._claim:
            self._accepted_at = time.monotonic()
        return GoalResponse.ACCEPT

    # [수정 2026-12-11] 작업 지시 48 C(R05-09 b, T-113): 신규
    def _take_lock(self) -> bool:
        """실행을 시작하며 작업 잠금의 주인이 된다.

        보통은 _goal 이 잡아 둔 잠금을 넘겨받는다. 수락 뒤 EXEC_START_SEC
        넘게 실행이 시작되지 않아 _release_stale 이 잠금을 풀었으면 다시
        잡아 보고, 다른 작업이 잡았으면 False.

        Returns:
            잠금을 가졌으면 True.
        """
        with self._claim:
            if self._accepted_at is not None:
                self._accepted_at = None
                return True
            return self.busy.acquire(blocking=False)

    # [수정 2026-12-11] 작업 지시 48 C(R05-09 b, T-113): 신규
    def _release_stale(self, now: float) -> bool:
        """수락했는데 실행이 시작되지 않은 목표의 잠금을 푼다.

        rclpy 는 목표 응답 전송이 실패하면 실행 콜백을 부르지 않아, 수락
        때 잡은 잠금이 재기동 전까지 남았다(이후 목표 모두 거절).

        Args:
            now: time.monotonic() 값.

        Returns:
            잠금을 풀었으면 True.
        """
        with self._claim:
            if self._accepted_at is None \
                    or now - self._accepted_at <= EXEC_START_SEC:
                return False
            self._accepted_at = None
            self.busy.release()
        self.get_logger().warning(
            f'수락한 목표가 {EXEC_START_SEC:g} s 안에 실행되지 않아 작업 '
            '잠금을 풂')
        return True

    def _job(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """작업 하나를 실행한다(자세 목록대로, 키프레임은 쓰지 않음)."""
        g = gh.request
        # [수정 2026-12-11] 작업 지시 48 C(R05-09, T-113): 잠금 주인이 된 뒤
        # 형식을 읽음. 잠금을 못 가지면(다른 작업) REJECTED, params_json 이
        # JSON 객체가 아니면 BAD_PARAMS(작업 형식 오류)로 끝내고 잠금을 풂.
        # 전에는 json 오류만 잡아 목록·숫자면 try 밖 .get 에서 예외가 나
        # 잠금이 풀리지 않았음
        if not self._take_lock():
            self.get_logger().warning(f'{g.job} 거절: 다른 작업 수행 중')
            gh.abort()
            return ArmJob.Result(success=False, reason='REJECTED')
        try:
            params = job_params.load(g.params_json)
        except ValueError as e:
            self.busy.release()
            self.get_logger().warning(f'{g.job} 작업 형식 오류: {e}')
            gh.abort()
            return ArmJob.Result(success=False, reason='BAD_PARAMS')
        phase = str(params.get('phase', ''))
        # [수정 2026-12-04] 메뉴별 작업 값(예: PLATE/SEASONED)
        menu = str(params.get('menu', ''))
        # [수정 2026-12-05] 작업 지시 28 10.2 3번: 잠금은 _goal 이 잡았음.
        # 여기서는 끝날 때 풂(with self.busy 대신)
        # 2번: 생존 신호를 한 번도 받지 않았으면 막지 않고 경고 한 번
        # [수정 2026-12-17] 작업 지시 71(T-134): required 면 아래에서 막음
        if (not self.fms.required and not self.fms.ever
                and not self.fms_warned):
            self.fms_warned = True
            self.get_logger().warning(
                '관제 생존 신호(/fms/heartbeat)를 받은 적 없음: 관제 끊김·'
                '비상 정지를 보지 못한 채 작업함(팔 단독 시험)')
        why = []   # 관제 쪽 정지 사유(E_STOP, FMS_LOST)
        self._hb_gap_max = 0.0   # [수정 2026-12-05] 작업 지시 35 A(T-99)
        try:
            self.job = g.job
            self.task_id = params.get('cook_task_id', '') or g.task_id
            # [수정 2026-12-01] 작업 지시 24 F2: 취소뿐 아니라 노드 종료도
            # 멈춤 조건(전에는 Ctrl+C 뒤에도 다음 send_angles 가 나갈 수 있었음)
            def stop():
                return self._stop_requested(gh, why)

            def fb(name, pr):
                gh.publish_feedback(ArmJob.Feedback(
                    phase=f'{g.job}:{name}', progress=float(pr)))

            # [수정 2026-12-10] 젯코봇 도구 동작 자세 단위: 키프레임 하나 =
            # 자세 하나(자세 파일의 작업 값은 쓰지 않음)
            # [수정 2026-12-17] 작업 지시 71(T-134): 첫 생존 신호 확인
            lost = self.fms.wait_first(stop)
            if lost:
                reason = lost
            elif params.get('play') == tool_motion.PLAY_STEPS:
                reason = self.runner.step(
                    params.get('keyframes') or [],
                    int(params.get('speed') or self.cfg['speed']), stop, fb)
            else:
                reason = self.runner.run(g.job, phase, float(g.duration),
                                         stop, fb, menu)
            self.job = 'IDLE'
        finally:
            if self.busy.locked():
                self.busy.release()
        # [수정 2026-12-05] 작업 지시 28 10.2 2번: 관제 정지로 멈췄으면 그 사유
        if reason == 'CANCELED' and why and not gh.is_cancel_requested:
            reason = why[0]
        # [수정 2026-12-14] 작업 지시 54(T-122): 취소 요청 없이 멈춘 것은
        # 노드 종료(stopping·rclpy 종료). 취소 요청이 없는 목표는
        # canceled 로 끝낼 수 없어(RCLError: EXECUTING → CANCELED 전이
        # 불가, traceback) abort 와 SHUTDOWN 으로 돌려줌
        if reason == 'CANCELED' and not gh.is_cancel_requested:
            reason = SHUTDOWN_REASON
        self.error = 'ARM_OFFLINE' if reason == 'ARM_OFFLINE' else ''
        if reason == 'OK':
            gh.succeed()
        elif reason == 'CANCELED':
            gh.canceled()
        else:
            gh.abort()
        msg = f'{g.job}{"@" + phase if phase else ""}: {reason}'
        # [수정 2026-12-05] 작업 지시 35 A(T-99): 작업 중 최대 수신 간격
        if self.fms.ever:
            msg += f' (생존 신호 최대 간격 {self._hb_gap_max:.2f} s)'
        if reason == 'OK':
            self.get_logger().info(msg)
        else:
            self.get_logger().warning(msg)
        return ArmJob.Result(success=reason == 'OK', reason=reason)

    # [수정 2026-12-14] 작업 지시 54(T-122): 신규. 신호를 받은 그 자리(main 의
    # 신호 처리기)에서 부름. 전에는 rclpy 기본 처리기에 맡겨, SIGINT 가 이
    # 프로세스에 오지 않으면(launch 에만 보냄, 아래 main 설명) SIGTERM 까지
    # 자세를 계속 보냈음
    def begin_shutdown(self, why: str) -> bool:
        """멈춤 표시를 켜고 팔을 그 자리에 세운다(종료 신호).

        표시가 켜지면 실행 중인 작업은 다음 명령을 보내지 않고 SHUTDOWN 으로
        끝나며, 새 목표는 거절된다.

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
            self.get_logger().warning(
                f'{why}: 구동부 종료 시작, 팔 정지(작업 중이면 '
                f'{SHUTDOWN_REASON} 로 끝냄, 새 작업 거절)')
        self._halt_bounded()
        return first

    # [수정 2026-12-14] 작업 지시 54(T-122): 신규
    def _halt_bounded(self, wait: float = 1.0) -> bool:
        """백엔드 잠금을 wait 초까지만 기다려 팔을 세운다.

        Args:
            wait: 잠금을 기다릴 최대 시간(s). 작업 스레드의 직렬 호출이
                길어져도 종료가 멈추지 않게 함.

        Returns:
            정지 명령을 보냈으면 True.
        """
        if not self.lock.acquire(timeout=wait):
            return False
        try:
            self.backend.stop()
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

    # [수정 2026-12-01] 작업 지시 24 F2: 신규
    # [수정 2026-12-05] 작업 지시 28 10.2 2번: 관제 정지(why 에 사유 기록)
    def _stop_requested(self, gh, why: list | None = None) -> bool:
        """작업을 멈춰야 하는지(취소 요청, 노드 종료, ROS 종료, 관제 정지).

        Args:
            gh: 실행 중인 목표 핸들.
            why: 주면 관제 정지 사유(E_STOP, FMS_LOST)를 처음 한 번 붙임.

        Returns:
            멈춰야 하면 True.
        """
        if gh.is_cancel_requested or self.stopping.is_set() \
                or not rclpy.ok():
            return True
        fms = getattr(self, 'fms', None)
        r = fms.reason() if fms is not None else ''
        if r and why is not None and not why:
            why.append(r)
        return bool(r)

    # [수정 2026-12-05] 작업 지시 35 A(T-99): 신규. 수신 간격이 1 s 를 넘으면
    # 경고(원인 확인용 기록), 작업 중 최대 간격은 작업 끝 로그에 남김
    def _on_heartbeat(self, m: FleetHeartbeat) -> None:
        """관제 생존 신호를 반영하고 수신 간격을 잰다.

        Args:
            m: 받은 생존 신호.
        """
        now = time.monotonic()
        self.fms.beat(m.estop, now)
        if self._hb_last is not None:
            gap = now - self._hb_last
            self._hb_gap_max = max(self._hb_gap_max, gap)
            if gap > 1.0:
                self.get_logger().warning(
                    f'생존 신호 수신 간격 {gap:.2f} s (작업 {self.job})')
        self._hb_last = now

    # [수정 2026-12-05] 작업 지시 35 A(T-99): 잠금을 기다리지 않음(작업이
    # 백엔드를 쓰는 중이면 이번 회차는 건너뜀). 전에는 기다리며 실행기
    # 스레드를 붙잡았음
    def _publish(self) -> None:
        """관절값을 라디안으로 발행한다(읽지 못하거나 바쁘면 쉼)."""
        if not self.lock.acquire(blocking=False):
            return
        try:
            a = self.backend.get_angles()
        finally:
            self.lock.release()
        if a is None:
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = JOINTS
        js.position = [math.radians(v) for v in a]
        self.pub_js.publish(js)

    def _status(self) -> None:
        """/fleet/arm_status: arm_controller 와 같은 상태 이름."""
        # [수정 2026-12-11] 작업 지시 48 C(T-113): 실행되지 않은 수락 정리
        self._release_stale(time.monotonic())
        busy = self.job != 'IDLE'
        # [수정 2026-12-01] 작업 지시 24 arm B-8: 상태 이름은
        # arm_motion.cook_status_state 로
        state = cook_status_state(self.job)
        self.pub_status.publish(ArmStatus(
            stamp=self.get_clock().now().to_msg(), arm_id=self.arm_id,
            state=state, job=self.job if busy else '',
            task_id=self.task_id if busy else '', error=self.error))


# [수정 2026-12-14] 작업 지시 54(T-122): 신규. 종료 신호 뒤 EXIT_LIMIT_SEC 가
# 지나도 프로세스가 남으면 바로 끝냄(직렬 호출에 걸린 작업 스레드를 인터프리터
# 종료가 기다리면 launch 가 SIGKILL 할 때까지 남았음, 12-14 실기기 10 s)
def _exit_after(sec: float) -> None:
    """정한 시간 뒤 프로세스를 바로 끝낸다(데몬 스레드에서 부름).

    Args:
        sec: 기다릴 시간(s).
    """
    time.sleep(sec)
    sys.stderr.write(f'cook_arm_driver: 종료 신호 뒤 {sec:g} s 안에 끝나지 '
                     '않아 바로 끝냄\n')
    sys.stderr.flush()
    os._exit(1)


def main() -> None:
    """cook_arm_driver 노드를 띄운다.

    [수정 2026-12-14] 작업 지시 54(T-122): 종료 신호(SIGINT·SIGTERM)는
    rclpy 기본 처리기 대신 여기서 받아 그 자리에서 멈춤 표시를 켜고 팔을
    세움(begin_shutdown). 실행 중인 작업이 SHUTDOWN 결과를 보낼 때까지(최대
    SHUTDOWN_GRACE_SEC) 실행기를 더 돌린 뒤 끝냄.
    원인(12-14 실기기, PC 재현): ssh -tt 로 띄운 launch 에만
    `pkill -INT -f "ros2 launch ..."` 를 보내면, 터미널이 있는 launch 는
    Ctrl+C 가 자식에게도 갔다고 보고 SIGINT 를 넘기지 않음(launch 의
    send_sigint = not due_to_sigint or noninteractive). 구동부는 5 s 뒤
    SIGTERM 까지 신호를 받지 못해 자세를 계속 보냈고, SIGTERM 에서 rclpy 가
    컨텍스트를 닫자 작업이 취소 요청 없는 목표에 canceled() 를 불러
    traceback 이 났음. launch 쪽은 cook_arm.launch.py 가 SIGINT 를 넘김
    """
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CookArmDriver()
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
        # 노드를 끄면 움직이던 팔을 그 자리에 세움
        # [수정 2026-12-01] 작업 지시 24 F2: 멈춤 표시 뒤 정지
        # [수정 2026-12-14] 작업 지시 54(T-122): 작업이 끝나기를 기다리는 것은
        # 위 반복(shutdown_ready)으로 옮김. 잠금은 1 s 까지만 기다리고, 남은
        # 작업 스레드는 기다리지 않음
        node.stopping.set()
        node._halt_bounded()
        executor.shutdown(timeout_sec=0, wait_for_threads=False)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
