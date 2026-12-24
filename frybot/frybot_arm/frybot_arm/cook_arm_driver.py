"""조리 팔 실물 구동부: JetCobot 280 한 대를 pymycobot 으로 움직인다.

arm_controller(대역)와 같은 인터페이스로 떠서 대신 씁니다.
  액션  /<arm_id>/arm_job (ArmJob, Master Controller 가 보냄)
  토픽  /fleet/arm_status (ArmStatus, 2 Hz), /<arm_id>/joint_states (5 Hz)

  [수정 2026-12-21] 자세 파일의 팔 구역에 serving 이 있으면(aa1f) 서빙 팔도 겸함:
  액션  /<robot>/serving_arm/arm_job (AMR 제어기가 보냄, I/F 28)
  토픽  /<robot>/serving_arm/status (2 Hz), /<robot>/serving_arm/joint_states
  서빙 작업(LOAD 등)은 serving.jobs 의 이름 동작을 차례로 실행(_serving_job)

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
가상 오른팔은 관제의 치킨 주문을 chicken_order_sim의 임시 구간으로 재생합니다.

[수정 2026-12-10] 젯코봇 도구 동작 자세 단위(params_json 의 play = "steps"):
Master 가 config/cell_motions.yaml 의 셀 작업(예: COOK_FRIED_RICE)을 자세마다
하위 작업 하나로 보냄. 키프레임 하나 = 자세 하나(label 'gripper:<값>' 이면
그리퍼, 'pose:first' 이면 STEP_FIRST_SPEED 로 천천히). send_angles 1번 →
닿거나 멈출 때까지 기다림 → STEP_DWELL 쉼(젯코봇 도구 자세 단위 재생과 같음).
설명: frybot_arm/tool_motion.py

[수정 2026-12-14] 이름 동작(MOTION_*, named_motions:=true): 로봇에 저장된
동작 함수(aa85_motions.py, aab4_motions.py)를 joint_motion.execute 가 이
파일의 JobRunner(_settle: 자세 단위 재생과 같은 판정)로 실행합니다. 실물
send_angles 는 응답을 기다리지 않게(_async=True) 보냅니다: 이 장비는
send_angles·stop·release·focus 에 응답하지 않아 기다리면 0.5초씩 3번 같은
명령을 다시 보내고 -1 을 돌려줍니다(검토: CLAUDE_ARM_REVIEW.md 3장).
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 2단계(실물 구동부, 정정 5)

# [수정 2026-12-11] 작업 지시 48 C(T-113): params_json 은 job_params 로 읽어
# import json 삭제
from contextlib import nullcontext
import json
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
from std_msgs.msg import String
import yaml

from frybot_arm import job_params
from frybot_arm.core import joint_motion
from frybot_arm.kinematics import cartesian_job
# [수정 2026-12-21] 가상 시험(frybot_arm/sim/)은 git 에 올리지 않음(사용자 지시). 없으면
# 가짜 백엔드 치킨 구간만 끔. 실물 구동부는 이 모듈을 쓰지 않음
try:
    from frybot_arm.sim import chicken_order_sim
except ImportError:
    chicken_order_sim = None
from frybot_arm import team_motion
from frybot_arm.core import ros_compat, wok_sync
from frybot_arm.core.held_state import HeldState, state_path
# [수정 2026-12-10] 젯코봇 도구 동작 자세 단위
from frybot_arm import tool_motion
from frybot_arm.arm_motion import JOINTS
from frybot_arm.arm_motion import cook_status_state
from frybot_arm.fms_watch import FIRST_WAIT
from frybot_arm.fms_watch import FMS_LOST
from frybot_arm.fms_watch import FmsWatch
from frybot_arm.core.sdk_transport import GripperUnconfirmed, sdk_call, short_call
from frybot_interfaces.action import ArmJob
from frybot_interfaces.msg import ArmStatus
from frybot_interfaces.msg import FleetHeartbeat

LIMITS_DEG = joint_motion.LIMITS_DEG
GRIPPER_MIN, GRIPPER_MAX = 0, 100
GRIP_READBACK_SEC = 4.0
GRIP_SAMPLE_SEC = 0.2


# [수정 2026-12-04] 궤적 재생: 시작 자세로 갈 때의 속도(팀 재생기와 같음)와
# 피드백 간격(초)
TRAJ_START_SPEED = 20
_TRAJ_FB_SEC = 0.2
# [수정 2026-12-05] 작업 지시 35 C: 대기 자세 복귀 작업. 그리퍼가 있으면 연
# 뒤 base 자세로 저속(2026-12-05 수동 복귀와 같은 속도 20) 이동. 중간 자세
# 에서 base 로 가는 직선 이동의 두 팔·웍 간섭은 검증되지 않음(실기기 확인
# 필요). 이동 제한 시간은 move_timeout 과 RECOVER_TIMEOUT 중 큰 값
RECOVER_JOB = 'RECOVER'
RECOVER_PLAN_JOB = 'RECOVER_PLAN'   # [추가 2026-12-23] 복귀 계획 읽기(움직이지 않음)
# 계획을 읽을 때 팔이 멈추기를 기다리는 최대 시간(초). 마스터가 답을 기다리는 5초(ready_timeout_sec)에서
# 응답 없는 SDK 읽기 한 번(0.5초 x 3)을 빼고 그 안. 이동 제한(15초)까지 기다리면 마스터가 먼저 포기함
PLAN_STILL_SEC = 3.0
RECOVER_SPEED = 20
RECOVER_TIMEOUT = 30.0
# [수정 2026-12-10] 젯코봇 도구 동작 자세 단위(젯코봇 도구 server.py 와 같은 값)
STEP_FIRST_SPEED = 20  # 팔마다 첫 자세로 갈 때 속도
STEP_DWELL = 0.5       # 자세에 닿은 뒤 쉬는 시간(초)
STEP_GRIP = 1.0        # 그리퍼 명령 뒤 기다리는 시간(초)
# [수정 2026-12-11] 작업 지시 48 C(R05-09 b, T-113): 수락한 목표의 실행이
# 이 시간(초) 안에 시작되지 않으면 작업 잠금을 풂
EXEC_START_SEC = 5.0
STILL_DEG, STILL_N = 0.3, 6   # 관절이 이만큼 안 변하는 읽기가 N 번이면 멈춤
# [수정 2026-12-14] 보낸 뒤 이 시간(초) 전에는 '멈춤'으로 보지 않음(팔이 움직이기
# 시작하는 지연). 젯코봇 도구 wait_done 과 같은 값(0.4 s + 0.2 s × 3)
STILL_MIN_SEC = 1.0
# 팔별 성질: 자세 파일의 팔 구역에서 켬(없으면 끔). [수정 2026-12-23] 전에는 팔 이름 목록이었음
# resend_no_start: 출발 안 한 이동을 1번만 다시 보냄. aab4 시험(experiments/aab4/nostart_20261219): 비동기
#   send_angles 30번 중 1번은 팔이 4초 동안 전혀 안 움직였음. PC 가 보낸 바이트는 성공한 같은 명령과
#   똑같았고, 다시 보내자 0.3초에 출발 → USB 또는 팔 제어보드가 명령 하나를 가끔 놓침
# stall_resend: 궤적 재생 끝(_wait)에서 멈춰 버린 축을 같은 목표로 1번 다시 보냄. aa85 튀김 C0005(12-21 10:35)
#   plate_obs: J1 만 4.48° 모자란 채 30 s 서서 ARM_TIMEOUT(조회 정상, 접촉 없음). 목표 너머로 밀지 않음
# stop_confirm: 정지 명령의 응답도, 정지 직후의 관절 정지 확인도 안 되면 준비 확인 때까지 다음 동작을 막음
# play_hold: 궤적 재생이 읽기에 막히면 앞 자세로 건너뛰지 않고 이어 감
# skip_arrived: 이름 동작에서 이미 도착한 moveJ 를 보내지 않음(joint_motion.execute)
# cartesian_jobs: 직교 좌표 이동 작업(MOTION_MOVE_XY·Z)을 받음
ARM_FLAGS = ('resend_no_start', 'stall_resend', 'stop_confirm', 'play_hold', 'skip_arrived',
             'cartesian_jobs')
STALL_SEC = 1.0
NO_START_DEG = joint_motion.NO_START_DEG   # [수정 2026-12-21] aa1f 이송과 같은 값(core.joint_motion)
# [수정 2026-12-14] 이 프로세스가 마지막으로 보낸 서보 명령(CookArmDriver.servo_cmd)
SERVO_UNKNOWN = 'UNKNOWN'
SERVO_RELEASE_SENT = 'RELEASE_SENT'
SERVO_FOCUS_SENT = 'FOCUS_SENT'
# [수정 2026-12-14] 관절값 캐시가 이보다 새로우면 joint_states 는 캐시로 발행
JS_CACHE_SEC = 0.3
# [수정 2026-12-14 2차] 이동 중 오류 코드는 이 간격(초)마다 읽음. 관절값·오류
# 코드를 연달아 READ_FAIL_MAX 번 못 읽으면 STATE_UNCONFIRMED 로 멈춤(한 번의
# 무응답은 SDK 재시도 지연일 수 있어 바로 실패로 보지 않음, 정상으로도 보지 않음)
# [수정 2026-12-23] 결정 11: 이동 중 관절값은 팀 원래 방식대로 이동 제한 시간까지 계속 다시 읽음
# (0.5초 읽기 제한과 그 예외 삭제). READ_FAIL_MAX 는 오류 코드와, 이동 전 관절 조회에만 씀
PLAY_RESUME_CHECK_SEC = 1.0   # 재생이 이보다 오래 막혔으면 자세를 확인한 뒤 이어 감(초)
ERROR_POLL_SEC = 0.5
READ_FAIL_MAX = 2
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
    grip_tol = a.get('gripper_readback_tolerance')
    if grip_tol is not None and (arm_id != 'cook_arm_a' or not a.get('gripper')
                                 or type(grip_tol) is not int or not 0 <= grip_tol <= 4):
        raise ValueError('gripper_readback_tolerance: aa85 전용, 정수 0~4')
    speed = data.get('speed', 40)
    if type(speed) is not int or not 1 <= speed <= 100:
        raise ValueError('speed 범위 1~100')
    for key, default in [('move_timeout', 15.), ('tolerance_deg', 3.)]:
        value = data.get(key, default)
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'{key}: 유한한 양수 필요')

    def pose(name, values):
        if (not isinstance(values, list) or len(values) != 6
                or any(type(v) not in (float, int) for v in values)):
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
        for key in ('speed', 'lead', 'hz'):
            value = seg.hint.get(key, team_motion.DEFAULT_HINT[key])
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} {key}: 잘못된 값')
            if key == 'speed' and (not 1 <= value <= 100 or int(value) != value):
                raise ValueError(f'{name} speed 범위 1~100')
            if key == 'hz' and value <= 0:
                raise ValueError(f'{name} hz 양수 필요')
        for i, q in enumerate(seg.angles):
            pose(f'{name}@{seg.times[i]:.2f}s', [round(v, 2) for v in q])
        for _, v in seg.grips:
            step(name, {'gripper': v})
        return seg

    serving = _serving_config(arm_id, a.get('serving'))
    # [수정 2026-12-23] 팔별 성질(ARM_FLAGS). 전의 팔 이름 목록 대신 모든 팔을 같은 방식으로 읽음
    flags = {}
    for key in ARM_FLAGS:
        flags[key] = a.get(key, False)
        if type(flags[key]) is not bool:
            raise ValueError(f'{arm_id}.{key}: true/false 필요')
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
            'gripper_readback_tolerance': grip_tol,
            # [수정 2026-12-05] 작업 지시 35 C: RECOVER 가 여는 값
            'gripper_open': grip_open,
            'base': pose(f'{arm_id}.base', a.get('base', [0] * 6)),
            'jobs': jobs, 'speed': int(data.get('speed', 40)),
            'tolerance_deg': float(data.get('tolerance_deg', 3.0)),
            'move_timeout': float(data.get('move_timeout', 15.0)),
            'serving': serving,   # [수정 2026-12-21] 서빙 팔 겸용(None = 안 씀)
            **flags}


# [수정 2026-12-21] 신규: 서빙 팔 겸용(aa1f). 예전 serving_arm_driver 의 액션 이름 그대로
SERVING_NS = '/{robot}/serving_arm'
# 쉬는 중 관절값 발행이 이 시간(s) 넘게 끊기면 서빙 상태 OFFLINE(serving_arm_driver 와 같은 2 s)
SERVING_JS_STALE_SEC = 2.0


class _ServingStep:
    """서빙 작업 안의 동작 하나를 _job 에 넘기는 목표 핸들 대역.

    취소 요청·피드백은 서빙 목표(parent)의 것을 쓰고, 끝내는 호출(succeed 등)은
    서빙 작업이 모든 동작을 마친 뒤 한 번만 하므로 여기서는 무시한다.
    """

    def __init__(self, parent, request) -> None:
        self.parent, self.request = parent, request

    @property
    def is_cancel_requested(self) -> bool:
        return self.parent.is_cancel_requested

    def publish_feedback(self, fb) -> None:
        self.parent.publish_feedback(fb)

    def succeed(self) -> None:
        pass

    def canceled(self) -> None:
        pass

    def abort(self) -> None:
        pass


# [수정 2026-12-23] 작업 지시 99: 서빙 묶기의 쟁반 칸 고르기(신규)
def serving_steps(jobs: dict, job: str, params: dict) -> list | None:
    """서빙 작업 하나의 이름 동작 목록을 쟁반 칸에 맞춰 고른다.

    관제가 params_json 에 tray_slot(1부터)을 실으면, 2 이상은 serving.jobs 의
    '작업/slotN' 목록을 쓴다. 그 칸의 동작이 없으면 첫 칸 동작으로 대신하지
    않는다(접시 위에 접시를 놓게 됨). 움직이지 않는 작업(UNLOAD 등 빈
    목록)은 칸과 관계없이 그대로 성공.

    Args:
        jobs: serving.jobs(작업 이름 → 이름 동작 목록).
        job: 받은 서빙 작업 이름(jobs 에 있음).
        params: params_json 을 읽은 dict.

    Returns:
        실행할 이름 동작 목록. 그 칸의 동작이 없거나 tray_slot 이 1 이상
        정수가 아니면 None(NO_POSE 로 거절).
    """
    raw = params.get('tray_slot', 1)
    base = jobs[job]
    if type(raw) is not int or raw < 1:
        return None
    if raw == 1:
        return list(base)
    key = f'{job}/slot{raw}'
    if key in jobs:
        return list(jobs[key])
    return [] if not base else None


def _serving_config(arm_id: str, spec) -> dict | None:
    """팔 구역의 serving(서빙 팔 겸용) 값을 읽고 검사한다.

    Args:
        arm_id: 팔 이름(오류 문구용).
        spec: 팔 구역의 serving 값. 없으면 None.

    Returns:
        {'robot': 짝 AMR 이름, 'jobs': 서빙 작업 → 이름 동작 목록}. 없으면 None.

    Raises:
        ValueError: robot 이 비었거나 작업 목록이 이름 동작(MOTION_*) 목록이 아닐 때.
    """
    if spec is None:
        return None
    if not isinstance(spec, dict):
        raise ValueError(f'{arm_id}.serving: robot·jobs 가 있는 표가 필요합니다')
    robot = spec.get('robot')
    if (type(robot) is not str or not robot
            or not all(c.isalnum() or c == '_' for c in robot)):
        raise ValueError(f'{arm_id}.serving.robot: 영문·숫자·_ 이름이 필요합니다: {robot!r}')
    jobs = spec.get('jobs')
    if not isinstance(jobs, dict) or not jobs:
        raise ValueError(f'{arm_id}.serving.jobs: 작업이 하나 이상 필요합니다')
    out = {}
    for job, steps in jobs.items():
        if (type(job) is not str or not isinstance(steps, list)
                or any(type(s) is not str or not s.startswith(joint_motion.PREFIX)
                       for s in steps)):
            raise ValueError(f'{arm_id}.serving.jobs.{job}: 이름 동작(MOTION_*) 목록이 필요합니다')
        out[job] = list(steps)
    return {'robot': robot, 'jobs': out}


class FakeBackend:
    """pymycobot 대신 명령을 기록하는 가짜 팔(PC 확인용).

    send_angles 뒤 move_sec 동안 관절값이 목표로 직선 이동합니다.
    """

    def __init__(self, start, move_sec: float = 0.5, *, simulate_motion=False) -> None:
        """시작 자세와 이동 시간을 정한다.

        Args:
            start: 시작 관절값(도).
            move_sec: 한 번 이동에 걸리는 시간(초).
        """
        self.move_sec = move_sec
        self.simulate_motion = simulate_motion
        self._duration = move_sec
        self.log = []
        self._from = list(start)
        self._to = list(start)
        self._t0 = 0.0
        self._lock = threading.Lock()

    def _now(self, t=None):
        t = time.time() if t is None else t
        a = 1.0 if self._duration <= 0 else min(
            1.0, max(0.0, (t - self._t0) / self._duration))
        return [f + (g - f) * a for f, g in zip(self._from, self._to,
                                                 strict=True)]

    # [수정 2026-12-14] 이름 동작용 조회·서보 명령. release/focus 는 실물처럼
    # -1(응답 없음)을 돌려줌(반환값에 기대지 않는지 시험). error_code 는 시험이
    # 바꿔 넣는 오류 코드(get_error_information)
    error_code = 0

    def is_power_on(self):
        """전원(가짜: 1)."""
        return 1

    def is_all_servo_enable(self):
        """관절 통신 연결(가짜: 1)."""
        return 1

    def release_all_servos(self):
        """토크 해제(기록만, 실물처럼 -1)."""
        self.log.append(('release_all_servos',))
        return -1

    def focus_all_servos(self):
        """토크 켜기(기록만, 실물처럼 -1)."""
        self.log.append(('focus_all_servos',))
        return -1

    def is_moving(self):
        """이동 중이면 1."""
        with self._lock:
            return int(self._now() != self._to
                       and time.time() - self._t0 < self._duration)

    def get_error_information(self):
        """오류 코드(error_code)."""
        return self.error_code

    def clear_error_information(self):
        """오류 지우기(기록만, error_code 를 0 으로)."""
        self.log.append(('clear_error_information',))
        self.error_code = 0
        return -1

    def get_servo_status(self):
        """서보 상태(가짜: 모두 0)."""
        return [0] * 6

    def get_servo_voltages(self):
        """서보 전압(가짜)."""
        return [12.0] * 6

    def get_servo_temps(self):
        """서보 온도(가짜)."""
        return [30] * 6

    # [수정 2026-12-14 2차] 진단용(MOTION_READ_STATE)
    def read_next_error(self):
        """관절별 통신 이상(가짜: 모두 0)."""
        return [0] * 6

    def is_free_mode(self):
        """자유(손으로 끌기) 모드(가짜: 0)."""
        return 0

    def power_on(self) -> None:
        """서보 전원 켜기(기록만)."""
        self.log.append(('power_on',))

    def get_angles(self) -> list[float]:
        """지금 관절값(도)."""
        with self._lock:
            return self._now()

    def send_angles(self, target, speed: int, _async=False) -> None:
        """목표 자세로 이동 시작."""
        with self._lock:
            self._from, self._to = self._now(), list(target)
            if self.simulate_motion:
                # 표시용 근사 속도. 부호 경계에서도 원래 목표까지 그대로 보간한다.
                delta = max(abs(f - g) for f, g in zip(self._from, self._to, strict=True))
                self._duration = max(0.15, delta / (20.0 + 1.8 * speed))
            else:
                self._duration = self.move_sec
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
        self.grip_value = value

    def get_gripper_value(self):
        return getattr(self, 'grip_value', -1)

    def is_gripper_moving(self):
        return 0

    # [수정 2026-12-04] 궤적 재생용: 흘려 보내기·fresh mode(기록만)
    def stream_angles(self, target, speed: int) -> None:
        """궤적 재생 중 목표 자세(기다리지 않음)."""
        with self._lock:
            self._from, self._to = self._now(), list(target)
            self._duration = 0.05 if self.simulate_motion else self.move_sec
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
        import inspect
        import pymycobot
        from pymycobot.mycobot280 import MyCobot280
        self.version = getattr(pymycobot, '__version__', '?')
        # 장치를 열기 전에 비동기 단일 전송을 지원하는지 확인한다.
        if '_async' not in inspect.signature(MyCobot280.send_angles).parameters:
            raise RuntimeError(f'pymycobot {self.version}: send_angles(_async=True) 미지원')
        self.mc = MyCobot280(port, baud)
        # [수정 2026-12-14] 젯코봇 도구와 같게 SDK 잠금을 켬(기본값도 True)
        self.mc.thread_lock = True

    def power_on(self) -> None:
        """서보 전원 켜기."""
        self.mc.power_on()

    def get_angles(self):
        """관절값(도). 응답이 없으면 None."""
        a = self.mc.get_angles()
        self.angle_reply = a
        return [float(v) for v in a] if isinstance(a, list) \
            and len(a) == 6 and all(type(v) in (int, float) and math.isfinite(v)
                                    for v in a) else None

    # [수정 2026-12-14] 응답을 기다리지 않게 보냄(젯코봇 도구 agent.py 와 같음).
    # 동기로 보내면 이 장비는 응답이 없어 0.5초×3번 같은 명령을 다시 보내고
    # -1 을 돌려주며 그동안 잠금을 쥐고 있음
    def send_angles(self, target, speed: int) -> None:
        """목표 자세로 이동(응답을 기다리지 않음)."""
        self.stream_angles(target, speed)

    def stop(self):
        """그 자리에 정지."""
        return self.mc.stop()

    def set_gripper_value(self, value: int, speed: int) -> None:
        """SDK의 응답 실패를 그리퍼 동작 완료로 간주하지 않는다."""
        self.grip_value = None
        reply = self.mc.set_gripper_value(value, speed)
        if reply is None or reply == -1:
            raise GripperUnconfirmed(f'GRIPPER_UNCONFIRMED sdk={reply!r}')
        self.grip_value = value  # 표시용 명령값, 실제 위치와 구분

    def get_gripper_value(self):
        return self.mc.get_gripper_value()

    def is_gripper_moving(self):
        return self.mc.is_gripper_moving()

    def stream_angles(self, target, speed: int) -> None:
        """비동기로 한 번만 전송한다. 예외 후 동기 재전송은 금지한다."""
        self.mc.send_angles(list(target), speed, _async=True)

    def get_fresh_mode(self):
        """지금 fresh mode(1: 새 명령으로 바로 바꿈, 0: 줄 세움)."""
        return self.mc.get_fresh_mode()

    def set_fresh_mode(self, mode: int) -> None:
        """Fresh mode 를 정한다."""
        self.mc.set_fresh_mode(mode)

    # [수정 2026-12-14] 이름 동작·진단용. SDK 값을 그대로 돌려줌(-1 = 응답 없음).
    # 이 장비는 release/focus/stop 에 응답하지 않아 늘 -1(명령은 실행됨)
    def is_power_on(self):
        """전원(1 켜짐, 0 꺼짐, -1 응답 없음)."""
        return self.mc.is_power_on()

    def is_all_servo_enable(self):
        """관절 통신 연결(1 연결). 토크 상태가 아님."""
        return self.mc.is_all_servo_enable()

    def is_moving(self):
        """이동 중(1), 정지(0)."""
        return self.mc.is_moving()

    def get_error_information(self):
        """오류 코드(0 없음, 1~6 관절 한계, 16~19 충돌 보호)."""
        return self.mc.get_error_information()

    def clear_error_information(self):
        """오류 지우기(반환값은 참고용)."""
        return self.mc.clear_error_information()

    def release_all_servos(self):
        """토크 해제 명령(반환값은 참고용)."""
        return self.mc.release_all_servos()

    def focus_all_servos(self):
        """토크 켜기 명령(반환값은 참고용)."""
        return self.mc.focus_all_servos()

    def get_servo_status(self):
        """서보 상태 6개(0 정상)."""
        return self.mc.get_servo_status()

    def get_servo_voltages(self):
        """서보 전압 6개(V)."""
        return self.mc.get_servo_voltages()

    def get_servo_temps(self):
        """서보 온도 6개(°C)."""
        return self.mc.get_servo_temps()

    # [수정 2026-12-14 2차] 진단용. 관절별 0 정상, 1 통신 끊김, 2 통신 불안정,
    # 3 서보 이상(pymycobot MyCobot280.read_next_error 문서)
    def read_next_error(self):
        """관절별 통신·서보 이상 6개."""
        return self.mc.read_next_error()

    def is_free_mode(self):
        """자유 모드(1)면 손으로 끌 수 있는 상태."""
        return self.mc.is_free_mode()


    # [추가 2026-12-24] 재생 중 조회. 확인한 SDK(4.0.7)에서만 씀
    def short_reads(self) -> bool:
        """짧은 조회(short_read)를 쓸 수 있는지."""
        return self.version == '4.0.7' and hasattr(self.mc, '_serial_port')

    def short_read(self, name: str, limit: float):
        """조회(get_angles 등)를 한 번만 보내고 limit 초까지만 기다린다. 놓치면 None."""
        return short_call(self, getattr(MyCobotBackend, name).__get__(self), limit)


class TeamArrival:
    """팀 agent.wait_done의 0.4초 대기와 0.2초 관찰을 기존 읽기로 수행한다."""

    def __init__(self):
        self.next_sample = 0.4
        self.previous = None
        self.still = 0

    def observe(self, elapsed, angles, error):
        if elapsed < self.next_sample:
            return None
        self.next_sample = elapsed + 0.2
        if self.previous is not None and max(
                abs(x - y) for x, y in zip(angles, self.previous, strict=True)) < STILL_DEG:
            self.still += 1
        else:
            self.still = 0
        self.previous = list(angles)
        if error < 2.0:
            return 'reached'
        if self.still >= 3:
            return 'settled'
        return None


# [추가 2026-12-23] 속도를 맞춘 재생(follow). 20 Hz 로 짧은 거리를 늘 속도 50(약 75도/초)으로 보내면 조금 가고
# 서기를 되풀이함. aa1f 이송(aa1f_transfer.play, 12-19 실물)과 같은 방식: 명령 속도를 그때의 관절 속도에 맞춤
FOLLOW_SDK_PER_DPS = 20.0 / 30.0   # SDK 속도 / (도/초). aa1f 실물 재생의 비율
FOLLOW_MARGIN = 1.15               # 뒤처지지 않게 조금 빠르게
FOLLOW_SPEED = (10, 50)            # 너무 느리면 목표 앞에서 섬(12-23 aa1f 속도 4 에서 4.1도 앞)
FOLLOW_MIN_STEP_DEG = 1.5          # 서보 무시 폭 0.75도(aa1f 실측)의 2배
FOLLOW_LEAD = (0.3, 0.6)           # 앞서 보내는 시간(초)의 범위
FOLLOW_HOLD_SEC = 0.15             # 읽기에 막혀 이보다 늦으면 건너뛰지 않고 이어 감

# [추가 2026-12-24] 재생 중 조회(오류·관절)는 재생 스레드가 다음 전송 직전 빈틈에 한 번씩 짧게 함
PLAY_READ_SEC = 0.06               # 응답을 기다리는 시간. 정상 응답은 0.009~0.024초(12-21 aa85 실측)
PLAY_READ_LEAD = 0.025             # 다음 전송보다 이만큼 먼저 물음(전송 바로 뒤의 조회가 응답을 놓치기 쉬움)
PLAY_READ_MISS = 3                 # 오류 조회를 이만큼 잇달아 놓치면 예전처럼 SDK 재시도로 읽고 판정
PLAY_JS_STALE_SEC = 1.0            # 재생 중 관절값이 이보다 오래되면 발행 쪽이 예전처럼 직접 읽음


def follow_lead(angles, dur, lead) -> float:
    """느린 관절도 무시 폭보다 앞선 목표를 받도록 앞서 보낼 시간(초)을 정한다.

    Args:
        angles: 궤적의 관절값 목록.
        dur: 궤적 시간(초).
        lead: 기본으로 앞서 보내는 시간(초).

    Returns:
        FOLLOW_LEAD 범위이며 궤적의 1/3 을 넘지 않는 시간.
    """
    move = [abs(a - b) for a, b in zip(angles[0], angles[-1], strict=True)]
    move = [d for d in move if d >= FOLLOW_MIN_STEP_DEG]
    want = FOLLOW_MIN_STEP_DEG * dur / min(move) if move else FOLLOW_LEAD[0]
    return max(lead, min(max(want, FOLLOW_LEAD[0]), FOLLOW_LEAD[1], dur / 3))


def follow_speed(seg, t) -> int:
    """궤적 시각 t 근처에서 가장 빠른 관절의 속도에 맞춘 SDK 속도."""
    a, b = max(0.0, min(t, seg.duration) - 0.1), min(seg.duration, t)
    if b <= a:
        return FOLLOW_SPEED[0]
    p, q = (team_motion.angle_at(seg.times, seg.angles, x) for x in (a, b))
    dps = max(abs(x - y) for x, y in zip(p, q, strict=True)) / (b - a)
    return int(min(max(round(dps * FOLLOW_SDK_PER_DPS * FOLLOW_MARGIN), FOLLOW_SPEED[0]), FOLLOW_SPEED[1]))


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
        # [추가 2026-12-23] 들고 있는 물건 기록. 노드는 파일에 남는 것으로 바꿈
        self.held = HeldState()
        self.cfg = cfg
        # [수정 2026-12-23] 팔별 성질은 설정(ARM_FLAGS)에서. stop_pending 은 정지 미확인 상태
        self.stop_confirm = cfg.get('stop_confirm', False)
        self.stop_pending = False
        self.closing = lambda: False   # 구동부 종료 중이면 True(노드가 바꿈). 정지 확인을 오래 하지 않음
        # [수정 2026-12-22] 궤적 재생이 이 시간(초)보다 늦어지면 그만큼 궤적 시계를
        # 멈춤(_play). 0 이면 쓰지 않음(예전 동작). aab4 웍질·붓기·복귀는 동작이 스스로 켬
        self.play_hold = FOLLOW_HOLD_SEC if cfg.get('play_hold') else 0.0
        # [수정 2026-12-21] True 면 _wait 이 멈춰 버린 끝 자세를 1번 다시 보냄
        self.stall_resend = cfg.get('stall_resend', False)
        self.lock = lock or threading.Lock()
        # [수정 2026-12-19] True 면 _settle 이 출발 안 한 이동을 1번만 다시 보냄
        self.resend_no_start = cfg.get('resend_no_start', False)
        # [수정 2026-12-14] 마지막으로 읽은 관절값과 시각(monotonic). 작업 중
        # joint_states 를 이 값으로 발행(시리얼을 두 번 읽지 않음)
        self.last_angles = None
        self.last_t = 0.0
        self.play_reads = False   # [추가 2026-12-24] True 면 재생 스레드가 관절값을 읽는 중(발행은 캐시만)
        self.trace = None

    def record_stage(self, stage, **fields):
        """정지 처리를 지연시키지 않도록 작업이 끝난 뒤 묶어서 출력한다."""
        row = dict(stage=stage, **fields)
        if self.trace is not None:
            self.trace.append(row)
        return row

    # [수정 2026-12-14] 신규: 관절값 읽기(잠금 + 캐시)
    def read_angles(self, blocking: bool = True, *, sample=None, deadline=math.inf):
        """관절값(도)을 읽고 캐시에 남긴다.

        Args:
            blocking: False 면 잠금이 바쁠 때 기다리지 않고 None.
            sample: 진단용 SDK 반환값을 잠금 안에서 복사할 곳.
                [수정 2026-12-21] lock_wait_sec(잠금 대기)·sdk_sec(get_angles 시간)도 남긴다.
                sdk_sec 가 0.5초(pymycobot 응답 대기)의 배수 근처면 SDK 안에서 다시 보낸 것.
            deadline: 이 시각이 지나면 새로 읽지 않고, 지나서 돌아온 값도 쓰지 않는다.

        Returns:
            관절값 6개 또는 None(응답 없음·잠금 바쁨).
        """
        t_call = time.monotonic()
        if not blocking:
            acquired = self.lock.acquire(blocking=False)
        elif math.isfinite(deadline):
            acquired = self.lock.acquire(timeout=max(0., deadline - time.monotonic()))
        else:
            acquired = self.lock.acquire()
        if sample is not None:
            sample['lock_wait_sec'] = round(time.monotonic() - t_call, 4)
        if not acquired:
            if sample is not None:
                sample['lock_timeout'] = True
            return None
        try:
            if time.monotonic() >= deadline:
                return None
            t_sdk = time.monotonic()
            a = self.b.get_angles()
            if sample is not None:
                sample['sdk'] = getattr(self.b, 'angle_reply', a)
                sample['sdk_sec'] = round(time.monotonic() - t_sdk, 4)
            if time.monotonic() >= deadline:
                return None
            if a is not None:
                if not isinstance(a, (list, tuple)) or len(a) != 6 or not all(
                        type(v) in (int, float) and math.isfinite(v) for v in a):
                    return None
                self.last_angles, self.last_t = list(a), time.monotonic()
            return a
        finally:
            self.lock.release()

    # [수정 2026-12-23] 결정 11: 0.5초 읽기 제한 삭제. 이동 중에는 팀 원래 방식(제한 시간까지 다시 읽음)
    def motion_angles(self, row, phase, canceled, deadline=math.inf):
        """관절값을 읽는다. 못 읽으면 다시 읽고, 캐시와 이동 재전송은 쓰지 않는다.

        deadline 이 있으면(이동 중) 그때까지 계속 다시 읽는다. 그사이 취소와 0 이 아닌
        오류 코드가 오면 바로 끝낸다. 없으면(이동 전) READ_FAIL_MAX 번까지만 읽는다.
        SDK 읽기 한 번은 응답이 없어도 스스로 끝나므로(3번 재시도) 끝없이 막히지 않는다.

        Args:
            row: 기록 행(dict). 실패 표본과 마지막 값이 들어간다.
            phase: 표본 이름(before_send, moving 등).
            canceled: 멈춰야 하면 True 를 돌려주는 함수.
            deadline: 자세 제한 시각(time.monotonic). 넘으면 ARM_TIMEOUT.

        Returns:
            (관절값 또는 None, 사유 문자열). 사유가 '' 이면 정상.
        """
        moving = math.isfinite(deadline)
        attempt = 0
        while True:
            attempt += 1
            if canceled():
                return None, 'CANCELED'
            if time.monotonic() >= deadline:
                row['read_timeout'] = phase
                return None, 'ARM_TIMEOUT'
            sample = dict(phase=phase, attempt=attempt)
            t = time.monotonic()
            try:
                a = self.read_angles(sample=sample, deadline=deadline)
            except Exception as exc:
                sample.update(exception=type(exc).__name__, seconds=round(time.monotonic() - t, 4))
                row.setdefault('angle_failures', []).append(sample)
                if not isinstance(exc, OSError):
                    raise
                return None, 'ARM_OFFLINE'
            sample['seconds'] = row['last_read_sec'] = round(time.monotonic() - t, 4)
            if canceled():
                return None, 'CANCELED'
            if a is not None:
                try:
                    joint_motion.check_read(a)
                except ValueError as exc:
                    row.setdefault('angle_failures', []).append(sample)
                    return None, str(exc)
                row['last_angles_deg'] = list(a)
                if attempt > 1:
                    row['recovered_reads'] = row.get('recovered_reads', 0) + 1
                return a, ''
            row.setdefault('angle_failures', []).append(sample)
            if not moving:
                raw = sample.get('sdk')
                if raw is not None and not (type(raw) is int and raw == -1):
                    return None, ('ARM_OFFLINE' if phase == 'ready'
                                  else 'STATE_UNCONFIRMED invalid angles')
                if attempt >= READ_FAIL_MAX:
                    return None, 'ARM_OFFLINE'
            elif time.monotonic() >= deadline:
                continue
            code = sample['error'] = joint_motion.read_error(self)
            fault = joint_motion.error_reason(code)
            # 이동 중 오류 코드까지 못 읽은 것은 관절값처럼 다시 읽음. 0 이 아닌 코드는 바로 멈춤
            if fault and (not moving or (type(code) is int and code > 0)):
                return None, fault
            time.sleep(min(.05, max(0., deadline - time.monotonic())))

    def js_angles(self):
        """[수정 2026-12-21] joint_states 발행용 관절값.

        캐시(JS_CACHE_SEC 안)가 있으면 그 값. 없으면 잠금이 비었을 때만 읽는다.
        [수정 2026-12-24] 재생 중에는 재생 스레드가 읽어 둔 값만 쓴다(직접 읽으면 자세 명령이
        밀림). PLAY_JS_STALE_SEC 넘게 새 값이 없으면 2초 감시에 걸리지 않게 직접 읽는다.

        Returns:
            관절값 6개 또는 None(이번 발행은 건너뜀).
        """
        a = self.recent_angles()
        if a is None and self.play_reads and time.monotonic() - self.last_t <= PLAY_JS_STALE_SEC:
            return None
        return a if a is not None else self.read_angles(blocking=False)

    def recent_angles(self, max_age: float = JS_CACHE_SEC):
        """max_age 초 안에 읽은 관절값(없으면 None)."""
        if self.last_angles is not None \
                and time.monotonic() - self.last_t <= max_age:
            return list(self.last_angles)
        return None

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
        if canceled():
            return 'CANCELED'
        if not math.isfinite(duration) or duration < 0:
            return 'BAD_PARAMS'
        fault = joint_motion.check_ready(self)
        if fault:
            return fault
        if job == RECOVER_JOB:
            # [수정 2026-12-23] 물건을 든 채 그리퍼를 열지 않음
            need = joint_motion.recover_plan(self.held.get())['need_person']
            return f'{joint_motion.NEED_PERSON} {need}' if need else self._recover(canceled, fb)
        spec = self.spec(job, phase, menu)
        # [수정 2026-12-04] 궤적 재생 작업도 받음
        if spec is None or (not spec['steps'] and not spec['hold']
                            and spec.get('traj') is None):
            return 'NO_POSE'
        q, fault = self.motion_angles(self.record_stage('entry'), 'job', canceled)
        if fault:
            return fault
        if spec['hold']:
            t0 = time.monotonic()
            while time.monotonic() - t0 < duration:
                if canceled():
                    return 'CANCELED'
                fb('hold', min(1.0, (time.monotonic() - t0) / max(duration,
                                                               1e-6)))
                time.sleep(0.05)
            return 'OK'
        # 전원·그리퍼보다 먼저 진입과 전체 경로를 확인한다.
        if spec.get('traj') is not None:
            angles = spec['traj'].angles
            problem = (joint_motion.j6_problem(q[5], angles[0][5])
                       or joint_motion.j6_path_error(
                           ((i, a[5]) for i, a in enumerate(angles, 1)), continuous=True))
        else:
            path = [(f'step{i}', v[5]) for i, (k, v) in enumerate(spec['steps'], 1)
                    if k == 'pose']
            if spec['repeat']:
                # 두 회분으로 마지막 자세에서 첫 자세로의 복귀까지 검사한다.
                path = path * 2 + [('base', self.cfg['base'][5])]
            problem = joint_motion.j6_path_error([('current', q[5]), *path])
        if problem:
            return problem
        with self.lock:
            if canceled():
                return 'CANCELED'
            self.b.power_on()
        # [수정 2026-12-04] 팀 동작 구간 재생
        if spec.get('traj') is not None:
            return self._play(spec['traj'], canceled, fb)
        steps = spec['steps']
        t0 = time.monotonic()
        rounds = 0
        while True:
            for i, (kind, val) in enumerate(steps):
                if canceled():
                    self._halt()
                    return 'CANCELED'
                if kind == 'gripper':
                    if self.cfg['gripper']:
                        reason = self.grip_step(val, STEP_GRIP, canceled)
                        if reason != 'OK':
                            return reason
                else:
                    reason = self._move(val, canceled)
                    if reason != 'OK':
                        return reason
                fb(f'step{i + 1}', (i + 1) / len(steps))
            rounds += 1
            if not spec['repeat'] or time.monotonic() - t0 >= duration:
                break
        if spec['repeat']:
            reason = self._move(self.cfg['base'], canceled)
            if reason != 'OK':
                return reason
        return 'OK'

    # [수정 2026-12-04] speed 인자 추가(궤적 시작 자세로 갈 때 천천히)
    def _move(self, target, canceled, speed: int | None = None) -> str:
        """자세 하나로 이동하고 닿기·취소·시간 초과를 기다린다."""
        row = self.record_stage('move', target_deg=target, sent=False)
        q, fault = self.motion_angles(row, 'before_send', canceled)
        if fault:
            return fault
        with self.lock:
            problem = joint_motion.j6_problem(q[5], target[5])
            if problem or canceled():
                return problem or 'CANCELED'
            fault = joint_motion.error_reason(self.b.get_error_information())
            if fault or canceled():
                return fault or 'CANCELED'
            row['sent'] = None
            self.b.send_angles(target, speed or self.cfg['speed'])
            row['sent'] = True
        return self._wait(target, canceled)

    # [수정 2026-12-05] 작업 지시 35 C: timeout 인자(RECOVER 가 더 길게 씀)
    def _wait(self, target, canceled, timeout: float | None = None) -> str:
        """[수정 2026-12-04] _move 에서 나눔: 닿기·취소·시간 초과 대기."""
        limit = self.cfg['move_timeout'] if timeout is None else timeout
        t0 = time.monotonic()
        row = self.record_stage('arrival', target_deg=target)
        tol = self.cfg['tolerance_deg']
        prev, still_since = None, None   # [수정 2026-12-21] 멈춤 재전송(stall_resend)
        while True:
            if canceled():
                self._halt()
                return 'CANCELED'
            a, fault = self.motion_angles(row, 'arrival', canceled, t0 + limit)
            if not fault:
                fault = joint_motion.error_reason(joint_motion.read_error(self))
            if fault or canceled() or time.monotonic() >= t0 + limit:
                self._halt()
                return fault or ('CANCELED' if canceled() else 'ARM_TIMEOUT')
            if max(abs(x - y) for x, y in zip(a, target,
                                                    strict=True)) < tol:
                return 'OK'
            # [수정 2026-12-21] 목표 밖에서 STILL_DEG 안으로 멈춘 채 STALL_SEC 지나면 같은 끝 자세를
            # 1번 다시 보냄(오류 0 확인 뒤). 그래도 못 가면 지금처럼 제한 시간에 ARM_TIMEOUT
            if self.stall_resend and 'stall_resent_at' not in row:
                now = time.monotonic()
                if prev is not None and max(abs(x - y) for x, y in zip(a, prev)) < STILL_DEG:
                    still_since = still_since or now
                    if now - still_since >= STALL_SEC:
                        with self.lock:
                            code = self.b.get_error_information()
                            row['stall_error'] = code
                            if type(code) is int and code == 0 and not canceled():
                                # [수정 2026-12-24] 같은 목표만 다시 보내면 안 움직임(12-24 튀김 2번).
                                # 지금 자세를 먼저 보내 목표가 바뀌게 한 뒤 끝 자세를 보냄
                                here = joint_motion.into_limits(a)
                                if here is not None:
                                    self.b.send_angles(here, self.cfg['speed'])
                                    time.sleep(0.1)
                                self.b.send_angles(list(target), self.cfg['speed'])
                                row['stall_resent_at'] = round(now - t0, 3)
                                row['stall_short_deg'] = [round(y - x, 2) for x, y in zip(a, target)]
                else:
                    still_since = None
                prev = a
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
        q, fault = self.motion_angles(self.record_stage('entry'), 'recover', canceled)
        if fault:
            return fault
        problem = joint_motion.j6_problem(q[5], self.cfg['base'][5])
        if problem:
            return problem
        if canceled():
            return 'CANCELED'
        if not self._cmd(canceled, self.b.power_on):
            return 'CANCELED'
        if self.cfg['gripper']:
            fb('gripper_open', 0.1)
            why = self.grip_step(self.cfg['gripper_open'], STEP_GRIP, canceled)
            if why != 'OK':
                return why
        fb('to_base', 0.2)
        reason = self._settle(self.cfg['base'], canceled, RECOVER_SPEED, recover=True)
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
        if type(speed) is not int or not 1 <= speed <= 100:
            return 'BAD_PARAMS'
        if (not isinstance(keyframes, list) or len(keyframes) != 1
                or not isinstance(keyframes[0], dict)):
            return 'NO_POSE'
        # [수정 2026-12-14] TOOL_STEP도 전원 명령·그리퍼·이동 전에 검사한다.
        if canceled():
            return 'CANCELED'
        why = joint_motion.check_ready(self)
        if why:
            return why
        k = keyframes[0]
        label = str(k.get('label', ''))
        if label.startswith(tool_motion.GRIP_LABEL):
            try:
                v = int(label[len(tool_motion.GRIP_LABEL):])
            except ValueError:
                return 'NO_POSE'
            if not GRIPPER_MIN <= v <= GRIPPER_MAX:
                return 'NO_POSE'
            if self.cfg['gripper']:
                why = self.grip_step(v, STEP_GRIP, canceled)
                if why != 'OK':
                    return why
            fb('gripper', 1.0)
            return 'OK'
        try:
            joint_motion.check_angles(k['q'])
            q = [float(v) for v in k['q']]
        except (KeyError, TypeError, ValueError):
            return 'NO_POSE'
        if len(q) != 6 or not all(lo <= v <= hi
                                  for v, (lo, hi) in zip(q, LIMITS_DEG)):
            return 'NO_POSE'
        a, fault = self.motion_angles(self.record_stage('entry'), 'step', canceled)
        if fault:
            return fault
        problem = joint_motion.j6_problem(a[5], q[5])
        if problem:
            return problem
        first = label == tool_motion.FIRST_LABEL
        if first:
            # check_ready가 이미 전원·서보 연결을 확인했다. 첫 자세 직전에는
            # 전원 상태만 재확인하고 전원이 꺼졌다면 켜지 않고 거절한다.
            started = time.monotonic()
            with self.lock:
                if canceled():
                    return 'CANCELED'
                power = self.b.is_power_on()
            self.record_stage('first_power_check', power=power,
                              seconds=round(time.monotonic() - started, 4))
            if type(power) is not int or power != 1:
                return f'POWER_UNCONFIRMED power={power!r}'
        reason = self._settle(q, canceled, min(speed, STEP_FIRST_SPEED) if first else speed)
        if reason != 'OK':
            return reason
        if self._pause(STEP_DWELL, canceled):
            return 'CANCELED'
        code = joint_motion.read_error(self)
        self.record_stage('after_move', error=code)
        why = joint_motion.error_reason(code)
        if why:
            self._halt()
            return why
        fb('pose', 1.0)
        return 'OK'

    def _pause(self, sec: float, canceled) -> bool:
        """sec 초 기다린다. 그 사이 취소가 오면 팔을 세우고 True."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            if canceled():
                self._halt()
                return True
            time.sleep(0.05)
        return False

    # [수정 2026-12-14] SDK 호출 직전 취소·오류를 다시 검사한다.
    def grip_step(self, value, seconds, canceled):
        """그리퍼 전송 직후와 대기 종료 시 오류를 확인한다."""
        row = self.record_stage('gripper', value=value, sent=False)
        tol = self.cfg.get('gripper_readback_tolerance')
        if tol is not None:
            _, fault = self.motion_angles(row, 'before_gripper', canceled)
            if fault:
                return fault
        waiting = time.monotonic()
        with self.lock:
            acquired = time.monotonic()
            row['lock_wait_sec'] = round(acquired - waiting, 4)
            row['before'] = self.b.get_error_information()
            fault = joint_motion.error_reason(row['before'])
            if fault or canceled():
                return fault or 'CANCELED'
            row['sent'] = None
            started = time.monotonic()
            try:
                with sdk_call(self.b, row, gripper=True) if tol is not None else nullcontext():
                    self.b.set_gripper_value(value, self.cfg['speed'])
                row['sent'] = True
            except GripperUnconfirmed as exc:
                if tol is None:
                    raise
                row['set_error'] = str(exc)
            finally:
                row['set_sec'] = round(time.monotonic() - started, 3)
                row['lock_held_sec'] = round(time.monotonic() - acquired, 4)
        if canceled():
            self._halt()
            return 'CANCELED'
        row['immediate'] = joint_motion.read_error(self)
        fault = joint_motion.error_reason(row['immediate'])
        # [수정 2026-12-17] 판정 규칙(test/results/2026-12-17/confluence-arm-if.md).
        # 제조사 문서상 그리퍼 설정은 응답이 없는 명령이라 SDK 반환값(1·-1)과
        # 수신 분류는 성공 근거가 아님. 전에는 정상 응답(1)이면 위치를 읽지
        # 않고 OK 여서 위치가 반대여도 통과했고, 응답이 없을 때는 silent 만
        # 위치 확인으로 넘어가 실물 열기(수신 20바이트)는 늘 실패했음.
        # - 열기(100): 응답과 관계없이 위치 재확인(_confirm_gripper). 쓰기
        #   실패만 바로 실패. 물체를 놓았는지는 판정하지 않음.
        # - 닫기·중간 위치: [수정 2026-12-22] 닫힘 확인을 없앰(사용자 결정). 전에는 실물에서 늘
        #   미확인으로 팔을 정지시켰고, 그 정지의 응답도 확인되지 않아 다음 동작이 모두 막혔음
        #   (aa85 18:45·18:50 STOP_UNCONFIRMED). 이제 쓰기 실패·서보 오류·취소만 실패이고,
        #   seconds 뒤 읽은 위치는 기록만 함(close_reading). 잡았는지는 부르는 쪽이 판단.
        # 어느 경우에도 같은 설정 명령을 다시 보내지 않는다.
        real = tol is not None and type(self.b) is not FakeBackend
        rx = row.get('serial', {}).get('rx', 'silent')
        confirm = tol is not None and value == GRIPPER_MAX and (row['sent'] is None or real)
        closing = tol is not None and value != GRIPPER_MAX and (row['sent'] is None or real)
        if not fault and row['sent'] is None and rx in ('write_failed', 'not_written'):
            fault = row['set_error']
        if not fault and confirm:
            # 설정 명령은 다시 보내지 않는다. 관절 토픽에는 새 실측값만 제공한다.
            _, fault = self.motion_angles(row, 'after_gripper', canceled)
        if not fault:
            if self._pause(seconds, canceled):
                return 'CANCELED'
            row['after'] = joint_motion.read_error(self)
            fault = joint_motion.error_reason(row['after'])
        if not fault and confirm:
            fault = self._confirm_gripper(value, tol, row, canceled)
            if fault == 'CANCELED':
                return fault
            if not fault:
                row['release'] = 'not_verified'
        if fault:
            self._halt()
            return fault
        if closing:
            sample = row['after_close'] = joint_motion.gripper_state(self, canceled)
            row['close_reading'] = ('unknown' if not sample['valid'] else 'reached'
                                    if sample['value'] - value <= tol else 'short')
        return 'OK'

    def _confirm_gripper(self, target, tol, row, canceled):
        """aa85 열기 뒤 위치와 정지를 확인한다. 물체 파지·해제는 판정하지 않는다.

        [수정 2026-12-17] 설정 응답이 없을 때만이 아니라 실물에서는 열기마다 부름.
        """
        samples = row['readback'] = []
        deadline = time.monotonic() + GRIP_READBACK_SEC
        stable = 0
        # 0→1이면 정지 횟수를 다시 센다. 오류·무효 표본·기한 초과는 복구하지 않는다.
        for i in range(6):
            if i and self._pause(GRIP_SAMPLE_SEC, canceled):
                return 'CANCELED'  # _pause가 이미 정지함
            if canceled():
                self._halt()
                return 'CANCELED'
            if time.monotonic() >= deadline:
                return 'GRIPPER_UNCONFIRMED readback timeout'
            sample = joint_motion.gripper_state(self, canceled)
            samples.append(sample)
            if canceled():
                self._halt()
                return 'CANCELED'
            code = sample['error'] = joint_motion.read_error(self)
            fault = joint_motion.error_reason(code)
            if fault:
                return fault
            if canceled():
                self._halt()
                return 'CANCELED'
            if time.monotonic() >= deadline:
                return 'GRIPPER_UNCONFIRMED readback timeout'
            if not sample['valid']:
                return f'GRIPPER_UNCONFIRMED target={target} sample={sample}'
            if abs(sample['value'] - target) > tol:
                return f'GRIPPER_UNCONFIRMED target={target} actual={sample["value"]}'
            stable = stable + 1 if sample['moving'] == 0 else 0
            if stable == 2:
                if abs(samples[-2]['value'] - sample['value']) > 1:
                    return 'GRIPPER_UNCONFIRMED position unstable'
                row['confirmed_by'] = 'readback'
                return ''
        # [수정 2026-12-21] aa85 C0002(09:35) PLACE_TURNER 열기: 값 100,99,99,99,100,100 으로
        # 목표에 닿았는데 moving 이 0,1,0,1,1,1 로 흔들려 '연속 2번 정지'를 못 채움. 여기까지
        # 온 것은 6개 표본이 모두 목표 tol 안(위에서 확인)이라는 뜻이므로, 마지막 3개 값이
        # 1 안에서 안 변했으면 열림 확인으로 봄(moving 흔들림은 기록만)
        last = [x['value'] for x in samples[-3:]]
        if len(samples) == 6 and max(last) - min(last) <= 1:
            row['confirmed_by'] = 'value_stable'
            row['moving_flicker'] = [x['moving'] for x in samples]
            return ''
        return 'GRIPPER_UNCONFIRMED not stopped'

    # [수정 2026-12-14 2차] 도착·정지를 관절값으로만 판정(젯코봇 도구
    # wait_done 과 같음). 전에는 이동 중 is_moving 이 0 이어야 '멈춤'으로 보고
    # 한 번이라도 0·1 이 아니면(응답 없음 -1) STATE_UNCONFIRMED 로 멈췄음.
    # is_moving 은 실물 이동 중 응답이 확인되지 않았고 도구는 쓰지 않음.
    # 오류 코드는 ERROR_POLL_SEC 마다 읽고, 0 이 아닌 값이면 바로 멈춤
    # [수정 2026-12-23] 결정 11: 첫 조회 지연·0.5초 읽기 제한 삭제
    def _settle(self, target, canceled, speed: int, *, recover=False) -> str:
        """send_angles 1번 뒤 닿거나 멈출 때까지 관절값으로 지켜본다.

        Args:
            target: 목표 관절값(도).
            canceled: 멈춰야 하면 True 를 돌려주는 함수.
            speed: send_angles 속도.
            recover: 복귀는 기존 제한 시간과 매 표본 오류 검사를 유지한다.

        Returns:
            'OK', 'CANCELED', 'ARM_OFFLINE', 'ARM_TIMEOUT', 'J6_BOUNDARY',
            'STATE_UNCONFIRMED', 오류 코드 사유(COLLISION_PROTECTION 등).
        """
        tol = self.cfg['tolerance_deg']
        limit = self.cfg['move_timeout']
        if recover:
            limit = max(limit, RECOVER_TIMEOUT)
        row = self.record_stage('moveJ', target_deg=target,
                                speed=speed, sent=False, team=None, tolerance_deg=tol)
        start, fault = self.motion_angles(row, 'before_send', canceled)
        row['start_deg'] = start
        if fault:
            return fault
        try:
            joint_motion.check_angles(target)
        except ValueError as e:   # 예외로 작업을 끝내지 않고 사유로
            return str(e)
        problem = joint_motion.j6_problem(start[5], target[5])
        if problem:
            return problem
        with self.lock:
            row['before'] = self.b.get_error_information()
            fault = joint_motion.error_reason(row['before'])
            if fault or canceled():
                return fault or 'CANCELED'
            row['sent'] = None  # 전송 중 예외가 나면 실제 전송 여부를 모름
            self.b.send_angles(target, speed)
            row['sent'] = True
        t0 = time.monotonic()
        team = TeamArrival()
        prev, still = None, 0
        e_miss = 0
        next_err = t0 + ERROR_POLL_SEC
        while True:
            if canceled():
                self._halt()
                return 'CANCELED'
            prior = row.get('recovered_reads', 0)
            a, fault = self.motion_angles(row, 'moving', canceled, t0 + limit)
            if fault:
                self._halt()
                return fault
            if row.get('recovered_reads', 0) != prior:
                prev, still, team = None, 0, TeamArrival()
            now = time.monotonic()
            if recover or now >= next_err:
                next_err = now + ERROR_POLL_SEC
                code = joint_motion.read_error(self)
                now = time.monotonic()
                row.update(during=code, poll_s=round(now - t0, 3))
                fault = joint_motion.error_reason(code)
                if fault and (recover or (type(code) is int and code > 0)):
                    self._halt()
                    return fault
                e_miss = 0 if type(code) is int and code == 0 else e_miss + 1
            if canceled():
                self._halt()
                return 'CANCELED'
            if e_miss >= READ_FAIL_MAX:
                self._halt()
                return 'STATE_UNCONFIRMED'
            elapsed = time.monotonic() - t0
            if elapsed >= limit:
                self._halt()
                return 'ARM_TIMEOUT'
            if e_miss:
                prev, still, team = None, 0, TeamArrival()
                time.sleep(0.05)
                continue
            if prev is not None and max(
                    abs(x - y) for x, y in zip(a, prev, strict=True)) < STILL_DEG:
                still += 1
            else:
                still = 0
            prev = a
            err = max(abs(x - y) for x, y in zip(a, target, strict=True))
            verdict = team.observe(elapsed, a, err)
            row.update(actual_deg=a, max_error_deg=round(err, 4), elapsed_s=round(elapsed, 3))
            if verdict:
                row['team'] = verdict
            if still >= STILL_N:
                # 셀 작업과 개별 동작 모두 각 축이 설정 오차 안에서 멈춰야 한다.
                if err < tol:
                    row.setdefault('old_ready_s', round(elapsed, 3))
                    if verdict:
                        return 'OK'
                elif elapsed >= STILL_MIN_SEC:
                    # [수정 2026-12-19] 팔이 출발 자세에서 전혀 안 움직였으면(명령을 놓침) 오류 0 을
                    # 확인하고 같은 명령을 1번만 다시 보낸 뒤 처음부터 다시 지켜본다. 두 번째도
                    # 안 움직이면 지금처럼 ARM_TIMEOUT. 조금이라도 움직였으면 다시 보내지 않는다.
                    if (self.resend_no_start and 'resent_at' not in row and max(
                            abs(x - y) for x, y in zip(a, start, strict=True)) < NO_START_DEG):
                        with self.lock:
                            code = self.b.get_error_information()
                            row['resend_error'] = code
                            if type(code) is int and code == 0 and not canceled():
                                self.b.send_angles(target, speed)
                                row['resent_at'] = round(elapsed, 3)
                        if 'resent_at' in row:
                            t0 = time.monotonic()
                            team = TeamArrival()
                            prev, still = None, 0
                            next_err = t0 + ERROR_POLL_SEC
                            time.sleep(0.05)
                            continue
                    self._halt()
                    return 'ARM_TIMEOUT'
            time.sleep(0.05)

    # [수정 2026-12-23] aa85 Pi 의 멈춤 확인에서 옮김
    def verify_stationary(self, canceled) -> str:
        """팔이 실제로 멈춰 있는지 읽기만으로 확인한다. 정지 명령의 응답으로 보지 않는다.

        Args:
            canceled: 멈춤 요청 여부를 돌려주는 함수.

        Returns:
            멈춰 있으면 '', 아니면 'ARM_MOVING', 'STATE_UNCONFIRMED', 'CANCELED'.
        """
        first = None
        for index in range(STILL_N + 1):
            if canceled():
                return 'CANCELED'
            with self.lock:
                moving = self.b.is_moving()
                if type(moving) is not int or moving != 0:
                    return 'ARM_MOVING' if moving == 1 else 'STATE_UNCONFIRMED'
                q = self.b.get_angles()
            if not isinstance(q, list) or len(q) != 6 or not all(
                    type(v) in (float, int) and math.isfinite(v) for v in q):
                return 'STATE_UNCONFIRMED'
            if first is None:
                first = list(q)
            if max(abs(a - b) for a, b in zip(first, q, strict=True)) >= STILL_DEG:
                return 'ARM_MOVING'
            self.last_angles, self.last_t = list(q), time.monotonic()
            if index < STILL_N:
                time.sleep(STILL_MIN_SEC / STILL_N)
        return 'CANCELED' if canceled() else ''

    def _halt(self) -> None:
        """팔을 그 자리에 세운다.

        [수정 2026-12-23] 결정 9: stop_confirm 팔은 정지 응답이 맞거나, 정지 직후 관절이
        멈춰 있는 것(verify_stationary)이 확인되면 통과. 둘 다 아니면 다음 동작을 막는다.
        """
        started = time.monotonic()
        stop = {}
        # [수정 2026-12-23] 멈춤 확인: 단계 기록이 아직 비어 있어도 정지 결과를 남김
        if self.stop_confirm and self.trace is not None and not self.trace:
            self.trace.append({'stage': 'halt'})
        if self.trace:
            self.trace[-1].setdefault('stops', []).append(stop)
        with self.lock:
            try:
                stop['lock_wait_sec'] = round(time.monotonic() - started, 4)
                with sdk_call(self.b, stop):
                    stop['sdk'] = self.b.stop()
                acked = (stop['sdk'] not in (-1, None)
                         and stop.get('serial', {}).get('rx') == 'matched')
            except Exception as exc:
                self.stop_pending = self.stop_pending or self.stop_confirm
                stop['exception'] = type(exc).__name__
                raise
            finally:
                stop['seconds'] = round(time.monotonic() - started, 4)
        if not self.stop_confirm or not isinstance(self.b, MyCobotBackend):
            return
        if not acked:
            stop['ack'] = 'UNCONFIRMED'
            # 확인이 끝나기 전에 예외가 나도 막힌 채로 남음
            self.stop_pending = True
            try:
                failure = self.verify_stationary(self.closing)
            except Exception as exc:   # noqa: BLE001  읽기 예외는 미확인. 원래 실패 사유를 바꾸지 않음
                failure = f'STATE_UNCONFIRMED {type(exc).__name__}'
            stop['stationary'] = failure
            stop['seconds'] = round(time.monotonic() - started, 4)
            if failure:
                return
        self.stop_pending = False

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
    def _resume_check(self, target) -> str:
        """오래 막힌 뒤 궤적을 이어 가도 되는지 자세와 재생 모드로 확인한다.

        Args:
            target: 막히기 직전에 보낸 자세(도).

        Returns:
            '' 이면 이어 가도 됨, 아니면 실패 사유.
        """
        with self.lock:
            q = self.b.get_angles()
            mode = self.b.get_fresh_mode()
        if q is None:
            return 'ARM_OFFLINE'
        try:
            joint_motion.check_read(q)
        except ValueError as exc:
            return str(exc)
        off = max(abs(a - b) for a, b in zip(q, target, strict=True))
        self.record_stage('play_resume', off_deg=round(off, 2), fresh_mode=mode)
        if type(mode) is not int or mode != 1:
            return f'STATE_UNCONFIRMED fresh_mode={mode!r}'
        # 세운 채 버티는 처짐(1~2도)은 지나가게 도착 허용값의 두 배
        if off >= 2 * self.cfg['tolerance_deg']:
            return f'RESUME_MISMATCH {off:.2f}deg'
        return ''

    # [추가 2026-12-24] 신규
    def _play_poll(self, st) -> str:
        """재생 중 때가 된 조회 하나(오류 우선, 다음은 관절)를 짧게 한다.

        놓치면 자세 명령을 계속 보내며 다음 차례에 다시 묻는다. 오류 조회를
        PLAY_READ_MISS 번 잇달아 놓치면 read_error(SDK 재시도)로 읽어 예전과 같이 판정한다.

        Args:
            st: 조회 상태(error_at, angles_at: 다음 시각, miss: 잇단 놓침,
                error_miss, angle_miss, full: 기록용 횟수, max_sec: 가장 긴 조회).

        Returns:
            '' 이면 정상, 아니면 멈출 사유.
        """
        began = time.monotonic()
        if began >= st['error_at']:
            with self.lock:
                code = self.b.short_read('get_error_information', PLAY_READ_SEC)
            st['max_sec'] = max(st['max_sec'], time.monotonic() - began)
            if type(code) is not int or code < 0:
                st['miss'] += 1
                st['error_miss'] += 1
                if st['miss'] < PLAY_READ_MISS:
                    return ''
                st['full'] += 1
                code = joint_motion.read_error(self)
            st['miss'], st['error_at'] = 0, time.monotonic() + ERROR_POLL_SEC
            return joint_motion.error_reason(code)
        if began >= st['angles_at']:
            with self.lock:
                q = self.b.short_read('get_angles', PLAY_READ_SEC)
            now = time.monotonic()
            st['max_sec'] = max(st['max_sec'], now - began)
            if q is None:
                st['angle_miss'] += 1
            else:
                self.last_angles, self.last_t = list(q), now
                st['angles_at'] = now + JS_CACHE_SEC
        return ''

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
        # [수정 2026-12-23] follow: 명령 속도를 그때의 관절 속도에 맞춤(aa85 공중 이동). 없으면 예전과 같음
        follow = hint.get('follow')
        if follow:
            lead = follow_lead(seg.angles, seg.duration, lead)
        # [수정 2026-12-23] hold: 속도를 높인 직선(aa85 주걱 넣기)도 막히면 건너뛰지 않고 이어 감
        hold = self.play_hold or (FOLLOW_HOLD_SEC if follow or hint.get('hold') else 0.0)
        sent = None
        grip = self.cfg['gripper']
        if grip and seg.grip0 is not None:
            if not self._cmd(canceled, self.b.set_gripper_value, seg.grip0, self.cfg['speed']):
                return 'CANCELED'
        with self.lock:
            q = self.b.get_angles()
        if q is None:
            return 'ARM_OFFLINE'
        try:
            joint_motion.check_read(q)
        except ValueError as exc:
            return str(exc)
        start = seg.angles[0]
        if max(abs(a - b) for a, b in zip(q, start, strict=True)) \
                >= self.cfg['tolerance_deg']:
            fb('to_start', 0.0)
            reason = self._move(start, canceled, TRAJ_START_SPEED)
            if reason != 'OK':
                return reason
        with self.lock:
            if canceled():
                return 'CANCELED'
            prev_mode = self.b.get_fresh_mode()
            if type(prev_mode) is not int or prev_mode not in (0, 1):
                return 'STATE_UNCONFIRMED'
            if canceled():
                return 'CANCELED'
            if prev_mode != 1:
                self.b.set_fresh_mode(1)
        pend = list(seg.grips)
        dur = seg.duration
        try:
            t0 = next_check = time.monotonic()
            nxt, last_fb = t0, -1.0
            # [수정 2026-12-24] 조회를 재생 스레드의 짧은 조회로(_play_poll). 못 쓰는 백엔드는 예전 방식
            quick = getattr(self.b, 'short_reads', lambda: False)()
            poll = dict(error_at=t0, angles_at=t0, miss=0, error_miss=0, angle_miss=0,
                        full=0, max_sec=0.0)
            if quick:
                if time.monotonic() - self.last_t > JS_CACHE_SEC:
                    self.last_angles, self.last_t = list(q), t0   # 위에서 막 읽은 시작 자세
                self.play_reads = True
                fault = self._play_poll(poll)   # 첫 자세를 보내기 전 오류 확인(예전과 같음)
                if fault:
                    self._halt()
                    return fault
                t0 = nxt = time.monotonic()
            send_max = 0.0              # 자세 명령 하나를 보내는 데 걸린 최대 시간(잠금 대기 포함)
            late_max, late_n = 0.0, 0   # [추가 2026-12-23] 전송이 늦은 최대 시간(초)과 횟수를 기록
            target = start      # 마지막에 보낸 자세
            while True:
                if canceled():
                    self._halt()
                    return 'CANCELED'
                if not quick and time.monotonic() >= next_check:
                    fault = joint_motion.error_reason(joint_motion.read_error(self))
                    if fault:
                        self._halt()
                        return fault
                    next_check = time.monotonic() + ERROR_POLL_SEC
                # [수정 2026-12-22] 읽기·잠금에 막혀 늦은 만큼 궤적을 멈췄다 이어 감.
                # 전에는 늦은 시간만큼 앞선 자세로 건너뛰었음(웍질 0.5 s 에 최대 12도)
                late = time.monotonic() - nxt
                late_max, late_n = max(late_max, late), late_n + (late > FOLLOW_HOLD_SEC)
                if hold and late > hold:
                    if late > PLAY_RESUME_CHECK_SEC:
                        fault = self._resume_check(target)
                        if fault:
                            self._halt()
                            return fault
                        late = time.monotonic() - nxt
                    t0 += late
                    nxt += late
                t = time.monotonic() - t0
                target = team_motion.angle_at(seg.times, seg.angles,
                                              t + lead)
                # [수정 2026-12-23] follow: 무시 폭보다 작은 명령은 모았다 보냄(마지막 자세는 꼭 보냄)
                last = t + lead >= dur
                if follow and sent is not None and (sent == target or not last and max(
                        abs(a - b) for a, b in zip(target, sent, strict=True)) < FOLLOW_MIN_STEP_DEG):
                    send = False
                else:
                    send, sent = True, target
                if follow:
                    speed = follow_speed(seg, t + lead)
                # [수정 2026-12-14] 작업 지시 54(T-122)
                began = time.monotonic()
                if send and not self._cmd(canceled, self.b.stream_angles,
                                          [round(v, 2) for v in target], speed):
                    self._halt()
                    return 'CANCELED'
                send_max = max(send_max, time.monotonic() - began)
                while pend and pend[0][0] <= t:
                    _, gv = pend.pop(0)
                    if grip and not self._cmd(canceled, self.b.set_gripper_value,
                                              gv, self.cfg['speed']):
                        self._halt()
                        return 'CANCELED'
                if t - last_fb >= _TRAJ_FB_SEC:
                    fb('traj', min(1.0, t / dur) if dur > 0 else 1.0)
                    last_fb = t
                if t >= dur:
                    break
                nxt += period
                if quick and nxt - PLAY_READ_LEAD >= min(poll['error_at'], poll['angles_at']):
                    time.sleep(max(0.0, nxt - PLAY_READ_LEAD - time.monotonic()))
                    fault = '' if canceled() else self._play_poll(poll)
                    if fault:
                        self._halt()
                        return fault
                time.sleep(max(0.0, nxt - time.monotonic()))
        finally:
            self.play_reads = False
            if isinstance(prev_mode, int) and 0 <= prev_mode != 1:
                with self.lock:
                    self.b.set_fresh_mode(prev_mode)
        for _, gv in pend:
            if grip and not self._cmd(canceled, self.b.set_gripper_value,
                                      gv, self.cfg['speed']):
                self._halt()
                return 'CANCELED'
        if late_n:
            self.record_stage('play_late', max_sec=round(late_max, 3), count=late_n,
                              send_max_sec=round(send_max, 3))
        if poll['error_miss'] or poll['angle_miss']:   # [추가 2026-12-24] 어느 조회가 응답을 놓쳤는지
            self.record_stage('play_read', error_miss=poll['error_miss'], angle_miss=poll['angle_miss'],
                              full=poll['full'], max_sec=round(poll['max_sec'], 3))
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
        # [수정 2026-12-14] 이름 동작(MOTION_*). motion_jobs: ROS job 이름 →
        # 동작 이름(joint_motion.jobs_for) 또는 직접 작업(DIRECT_JOBS)
        self.named_motions = p('named_motions', False).value
        self.motion_jobs = {}
        # 이 프로세스가 마지막으로 보낸 서보 명령(SERVO_*). 토크 상태를 SDK 로
        # 확인할 수 없으므로 '보낸 명령'만 기록. RELEASE 뒤에는 FOCUS 를 보내기
        # 전까지 이동 작업을 받지 않음(손으로 받치고 있을 수 있음)
        self.servo_cmd = SERVO_UNKNOWN
        if self.named_motions:
            self.motion_jobs = {joint_motion.PREFIX + k.upper(): k
                                for k in joint_motion.jobs_for(self.arm_id)}
            self.motion_jobs.update({joint_motion.PREFIX + k.upper(): k
                                     for k in joint_motion.DIRECT_JOBS})
            # [수정 2026-12-17] 궤적 재생 동작(aab4 웍질, joint_motion.tracks_for)
            self.motion_jobs.update({joint_motion.PREFIX + k.upper(): k
                                     for k in joint_motion.tracks_for(self.arm_id)})
            if self.cfg['cartesian_jobs']:   # [수정 2026-12-23] 팔 이름 대신 설정
                self.motion_jobs.update({k: k for k in cartesian_job.JOBS})
        if not 1 <= self.cfg['speed'] <= 100:
            raise ValueError('speed 범위 1~100')
        if backend not in ('fake', 'pymycobot'):
            raise ValueError(f'알 수 없는 backend: {backend}')
        self._simulate_motion = p('simulate_motion', False).value
        if self._simulate_motion and backend != 'fake':
            raise ValueError('simulate_motion requires backend=fake')
        if backend == 'fake':
            self.backend = FakeBackend(self.cfg['base'],
                                       float(p('fake_move_sec', 0.5).value),
                                       simulate_motion=self._simulate_motion)
        else:
            port = p('port', '/dev/ttyJETCOBOT').value
            joint_motion.verify_device(self.arm_id, port)
            self.backend = MyCobotBackend(port, int(p('baud', 1000000).value))
            self.get_logger().info(
                f'pymycobot {self.backend.version} ({sys.executable})')
        self.lock = threading.Lock()
        self.runner = JobRunner(self.backend, self.cfg, self.lock)
        # [추가 2026-12-23] 팔별 상태 폴더의 held.json(재시작해도 남음)와 팔 모듈의 복귀
        device = {v: k for k, v in joint_motion.DEVICE_IDS.items()}.get(self.arm_id, self.arm_id)
        path_held = state_path(device)
        if backend == 'fake':   # 가짜 팔의 기록이 실물 기록과 섞이지 않게
            path_held = path_held.with_name('held_fake.json')
        self.runner.held = HeldState(path_held)
        self.guard = joint_motion.guard_for(self.arm_id)
        self.recover_module = (joint_motion.recover_module(self.arm_id)
                               if self.named_motions else None)
        # 공정 경계가 확인되기 전까지 가상 오른팔의 관제 주문에만 적용한다.
        self._chicken_sim = None
        if (chicken_order_sim is not None and type(self.backend) is FakeBackend
                and self.arm_id == chicken_order_sim.ARM):
            self._chicken_sim = chicken_order_sim.ChickenOrder(
                os.path.join(os.path.dirname(path), 'cell_motions.yaml'))
        self.busy = threading.Lock()
        # [수정 2026-12-11] 작업 지시 48 C(R05-09 b, T-113): 수락(_goal)했는데
        # 실행(_job)이 시작되지 않은 목표의 수락 시각(monotonic, None = 없음).
        # EXEC_START_SEC 넘게 시작되지 않으면 _status 가 잠금을 풂.
        # _claim 은 이 값과 잠금 주인을 바꿀 때 잡음
        self._claim = threading.Lock()
        self._accepted_at = None
        self._accepted_goal = None
        # [수정 2026-12-01] 작업 지시 24 F2: 노드를 끌 때(Ctrl+C·SIGTERM)
        # 실행 중인 작업도 멈추게 하는 표시
        self.stopping = threading.Event()
        self.runner.closing = self.stopping.is_set   # [수정 2026-12-23]
        self.job, self.task_id, self.error = 'IDLE', '', ''
        # [수정 2026-12-05] 작업 지시 28 10.2 2번: 관제 생존 신호 감시. 한 번
        # 받은 뒤 fms_timeout(s, 0 이하면 끊김은 안 봄) 넘게 끊기거나 정지
        # 목록에 자기 팔 이름이 있으면 작업을 멈추고 FMS_LOST·E_STOP 으로 끝냄
        # [수정 2026-12-17] 작업 지시 71(T-134): fms_required 면 신호를 한 번도
        # 못 받았을 때 시작하지 않음(매장 기동에서 켬)
        # ([수정 2026-12-21] GitHub Pjt_1_20261219 fb8dc9c 에서 합침)
        # [수정 2026-12-24] 서빙 팔 겸용이면 짝 AMR 이름도 봄(serving_arm_driver 와 같음):
        # AMR 제어기가 죽어 취소를 못 보내도 그 AMR 의 비상 정지에 팔이 섬
        names = [self.arm_id] + ([self.cfg['serving']['robot']] if self.cfg['serving'] else [])
        self.fms = FmsWatch(float(p('fms_timeout', 3.0).value),
                            names, p('fms_required', False).value)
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
        if self.arm_id in wok_sync.ARM_IDS:
            self.wok_clock = wok_sync.Clock()
            self.create_subscription(String, wok_sync.TOPIC, self.wok_clock.receive, 1)
        ActionServer(self, ArmJob, f'/{self.arm_id}/arm_job',
                     execute_callback=self._job, goal_callback=self._goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        # [수정 2026-12-05] 작업 지시 35 A(T-99): cb → cb_timer, cb_fms
        self.create_timer(1/30 if self._simulate_motion else 0.2,
                          self._publish, callback_group=cb_timer)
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
        # [수정 2026-12-14] 이름 동작 목록도 알림
        if self.motion_jobs:
            self.get_logger().info(
                'named motions: ' + ', '.join(sorted(self.motion_jobs)))
        # [수정 2026-12-21] 서빙 팔 겸용(설정 serving, aa1f): AMR 이 보내는 서빙 작업도 받음
        self.serving = self.cfg['serving']
        self.serving_cur = None   # 수행 중인 (서빙 작업 이름, 임무 id), 없으면 None
        if self.serving:
            self._serving_start(cb, cb_timer)

    # [수정 2026-12-21] 신규: 서빙 팔 겸용
    def _serving_start(self, cb, cb_timer) -> None:
        """서빙 팔 액션·상태·관절 토픽을 연다(예전 serving_arm_driver 와 같은 이름).

        I/F 24·28 그대로: 관제 → /<robot>/arm_job(AMR 제어기) →
        /<robot>/serving_arm/arm_job(여기). 상태는 0.5 s 마다
        /<robot>/serving_arm/status 로 낸다(AMR 제어기가 받지 못하면 팔 OFFLINE).

        Args:
            cb: 액션 서버 콜백 그룹.
            cb_timer: 타이머 콜백 그룹.

        Raises:
            ValueError: 이름 동작이 꺼졌거나 이 팔이 모르는 동작이 목록에 있을 때.
        """
        unknown = sorted({s for steps in self.serving['jobs'].values()
                          for s in steps} - set(self.motion_jobs))
        if unknown:
            raise ValueError(f'serving: 이 팔이 모르는 동작 {unknown}'
                             ' (named_motions:=true 필요)')
        name = SERVING_NS.format(robot=self.serving['robot'])
        self.pub_serving_js = self.create_publisher(
            JointState, f'{name}/joint_states', 10)
        self.pub_serving_status = self.create_publisher(
            ArmStatus, f'{name}/status', 10)
        ActionServer(self, ArmJob, f'{name}/arm_job',
                     execute_callback=self._serving_job,
                     goal_callback=self._serving_goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        self.create_timer(0.5, self._serving_status, callback_group=cb_timer)
        self.get_logger().info(
            f'serving arm for {self.serving["robot"]}: {name}/arm_job, jobs: '
            + ', '.join(f'{k}={"+".join(v) or "움직이지 않음"}'
                        for k, v in self.serving['jobs'].items()))

    def _serving_goal(self, goal: ArmJob.Goal) -> GoalResponse:
        """서빙 작업을 받을지 정한다(_goal 과 같은 잠금·관제 정지 규칙).

        Args:
            goal: AMR 제어기가 넘긴 목표(arm_id = 짝 AMR 이름).

        Returns:
            ACCEPT 면 작업 잠금(busy)을 잡은 상태.
        """
        job = goal.job
        if self.stopping.is_set():
            self.get_logger().warning(f'서빙 {job} 거절: 구동부 종료 중')
            return GoalResponse.REJECT
        if (goal.arm_id != self.serving['robot']
                or not math.isfinite(goal.duration) or goal.duration < 0):
            self.get_logger().warning(f'서빙 {job} 거절: arm_id {goal.arm_id!r}·duration 확인')
            return GoalResponse.REJECT
        if job not in self.serving['jobs']:
            self.get_logger().warning(f'서빙 {job} 거절: 설정 serving.jobs 에 없는 작업')
            return GoalResponse.REJECT
        why = self.fms.reason()
        if why:
            self.get_logger().warning(f'서빙 {job} 거절: {why}')
            return GoalResponse.REJECT
        if not self.busy.acquire(blocking=False):
            self.get_logger().warning(f'서빙 {job} 거절: 다른 작업 수행 중({self.job})')
            return GoalResponse.REJECT
        with self._claim:
            self._accepted_goal = goal
            self._accepted_at = time.monotonic()
        return GoalResponse.ACCEPT

    def _serving_job(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """서빙 작업 하나를 이름 동작 목록대로 차례로 실행한다.

        동작마다 _job 을 그대로 부른다(안전 검사·정지·기록이 조리 작업과 같음).
        동작 사이에 잠금을 놓지 않으려고 다음 동작의 수락 표시를 미리 넘긴다.
        한 동작이 실패하면 남은 동작을 하지 않고 그 사유로 끝낸다.

        Args:
            gh: 서빙 목표 핸들.

        Returns:
            결과(성공 여부, 사유: 마지막 동작의 사유, 실패면 '동작: 사유').
        """
        g = gh.request
        # 수락한 본인만 잠금을 가져감(만료된 수락은 실행하지 않음, _job 과 같음)
        if not self._take_lock(g):
            gh.abort()
            return ArmJob.Result(success=False, reason='REJECTED')
        # [수정 2026-12-23] 작업 지시 99: 쟁반 칸(tray_slot)에 맞는 동작.
        # 그 칸의 동작이 설정에 없으면 움직이지 않고 NO_POSE
        steps = serving_steps(self.serving['jobs'], g.job,
                              job_params.load_or_empty(g.params_json))
        if steps is None:
            self.busy.release()
            gh.abort()
            self.get_logger().warning(
                f'서빙 {g.job} ({g.task_id}): NO_POSE (쟁반 칸 '
                f'{job_params.load_or_empty(g.params_json).get("tray_slot")}'
                ' 동작이 설정 serving.jobs 에 없음)')
            return ArmJob.Result(success=False, reason='NO_POSE')
        if not steps:
            # 움직이지 않는 작업(UNLOAD): 바로 성공
            self.busy.release()
            gh.succeed()
            self.get_logger().info(f'서빙 {g.job} ({g.task_id}): OK (움직이지 않음)')
            return ArmJob.Result(success=True, reason='OK')
        # [추가 2026-12-24] 통신이 끊겼던 뒤면 준비 확인부터(읽기만). 정상이면 끊김이 풀려 이어 감.
        # 전에는 사람이 MOTION_CHECK_READY 를 보내기 전까지 AMR 의 접기도 거절했음
        if self.error == 'ARM_OFFLINE':
            steps = [joint_motion.READY_JOB, *steps]
        self.serving_cur = (g.job, g.task_id)
        reason, ok = self._serving_wait_fms(gh), True
        if reason:
            self.busy.release()
            steps, ok = [], False
        try:
            for i, motion in enumerate(steps):
                sub = _ServingStep(gh, ArmJob.Goal(
                    task_id=g.task_id, arm_id=self.arm_id, job=motion,
                    duration=0.0, params_json='{}'))
                # 첫 동작은 위 _take_lock 이 잡은 잠금을 씀. 그 뒤는 앞 동작의
                # _job 이 놓은 잠금을 바로 다시 잡음(그사이 다른 작업이 잡았으면 멈춤)
                if i and not self.busy.acquire(blocking=False):
                    reason, ok = f'{motion}: REJECTED', False
                    break
                with self._claim:
                    self._accepted_goal = sub.request
                    self._accepted_at = time.monotonic()
                res = self._job(sub)
                reason, ok = res.reason, res.success
                if not ok:
                    reason = f'{motion}: {res.reason}'
                    break
        finally:
            self.serving_cur = None
        if ok:
            gh.succeed()
        elif gh.is_cancel_requested and reason.endswith('CANCELED'):
            reason = 'CANCELED'
            gh.canceled()
        else:
            gh.abort()
        # rclpy 로거는 같은 호출 자리에서 등급을 바꾸지 못해 둘로 나눔
        # (한 자리에서 info·warning 을 번갈아 부르면 ValueError, 12-21 가상 시험)
        if ok:
            self.get_logger().info(f'서빙 {g.job} ({g.task_id}): {reason}')
        else:
            self.get_logger().warning(f'서빙 {g.job} ({g.task_id}): {reason}')
        return ArmJob.Result(success=ok, reason=reason)

    # [추가 2026-12-24]
    def _serving_wait_fms(self, gh) -> str:
        """AMR 이 보낸 작업은 관제 신호를 한 번은 받은 뒤에 시작(매장 기동의 fms_required 와 같음).

        이름 동작을 직접 보내는 팔 단독 점검은 fms_required 설정을 그대로 따른다.

        Args:
            gh: 서빙 목표 핸들.

        Returns:
            시작하면 안 되면 사유(CANCELED, SHUTDOWN, FMS_LOST), 아니면 ''.
        """
        end = time.monotonic() + FIRST_WAIT
        while not self.fms.ever:
            if gh.is_cancel_requested:
                return 'CANCELED'
            if self.stopping.is_set():
                return SHUTDOWN_REASON
            if time.monotonic() >= end:
                return FMS_LOST
            time.sleep(0.02)
        return ''

    def _serving_status(self) -> None:
        """/<robot>/serving_arm/status: 예전 serving_arm_driver 와 같은 상태 이름."""
        cur, now = self.serving_cur, time.monotonic()
        st = ArmStatus(stamp=self.get_clock().now().to_msg(),
                       arm_id=self.serving['robot'], state='IDLE', job='',
                       task_id='', error='')
        if cur is not None:
            st.state, st.job, st.task_id = 'ARM_OPERATING', cur[0], cur[1]
        elif self.job != 'IDLE':
            # 서빙이 아닌 작업(도구·점검 등) 중: 서빙 작업은 거절됨
            st.state, st.job = 'ARM_OPERATING', self.job
        # [수정 2026-12-24] 관절값이 다시 읽히면 IDLE 로 돌아옴(serving_arm_driver 와 같음). 전에는 지난
        # 통신 실패(self.error)가 남아 계속 OFFLINE 이라 AMR 이 접기를 보내지도 못했음
        elif (self.runner.stop_pending
              or now - getattr(self, '_js_last', -1e9) > SERVING_JS_STALE_SEC):
            # 쉬는 중인데 관절값을 읽지 못함(전원·USB): 팔을 쓸 수 없음
            st.state, st.error = 'OFFLINE', 'COMMUNICATION_ERROR'
        else:
            st.error = '' if self.error == 'ARM_OFFLINE' else self.error
        self.pub_serving_status.publish(st)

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
        # [수정 2026-12-14] 이름 동작: 팔 이름·동작 이름 확인, XY·Z 는 변위와 실행 조건도 확인
        if not math.isfinite(goal.duration) or goal.duration < 0:
            return GoalResponse.REJECT
        if goal.arm_id != self.arm_id:
            return GoalResponse.REJECT
        # 독립 팔에 조리 셀의 TOOL_STEP 등 임의 관절 명령이 들어오지 않도록 한다.
        if (self.arm_id == joint_motion.TRANSFER_ARM
                and goal.job != joint_motion.READY_JOB and goal.job not in self.motion_jobs
                # [수정 2026-12-23] 복귀 방법을 내놓은 팔은 복귀 작업도 받음
                and not (self.recover_module and goal.job in (RECOVER_JOB, RECOVER_PLAN_JOB))):
            return GoalResponse.REJECT
        if goal.job != joint_motion.READY_JOB and goal.job.startswith(joint_motion.PREFIX):
            if goal.job not in self.motion_jobs:
                self.get_logger().warning(f'{goal.job} 거절: 모르는 동작·팔')
                return GoalResponse.REJECT
            try:
                params = job_params.load(goal.params_json)
                if goal.job in cartesian_job.JOBS:
                    cartesian_job.parse(goal.job, params)
                else:
                    self._motion_speed(params)
                    if 'expected_start_deg' in params:
                        joint_motion.check_angles(params['expected_start_deg'])
            except ValueError as e:
                self.get_logger().warning(f'{goal.job} 거절: {e}')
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
            self._accepted_goal = goal
            self._accepted_at = time.monotonic()
        return GoalResponse.ACCEPT

    # [수정 2026-12-11] 작업 지시 48 C(R05-09 b, T-113): 신규
    def _take_lock(self, goal) -> bool:
        """수락한 요청 본인만 잠금을 가져간다. 만료된 작업을 뒤늦게 실행하지 않는다."""
        with self._claim:
            if self._accepted_goal is not goal:
                return False
            self._accepted_goal = None
            stamp, self._accepted_at = self._accepted_at, None
            if time.monotonic() - stamp > EXEC_START_SEC:
                self.busy.release()
                return False
            return True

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
            self._accepted_at = self._accepted_goal = None
            self.busy.release()
        self.get_logger().warning(
            f'수락한 목표가 {EXEC_START_SEC:g} s 안에 실행되지 않아 작업 '
            '잠금을 풂')
        return True

    # [수정 2026-12-14] 신규: 이름 동작 속도
    def _motion_speed(self, params: dict) -> int:
        """params_json 의 speed(1~100), 없으면 구동부 speed.

        Raises:
            ValueError: speed 가 1~100 정수가 아닐 때.
        """
        v = params.get('speed', self.cfg['speed'])
        if isinstance(v, bool) or not isinstance(v, int) or not 1 <= v <= 100:
            raise ValueError(f'speed 는 1~100 정수: {v!r}')
        return v

    # [수정 2026-12-14] 직접 작업: 진단·서보·오류 지우기. 팔을 움직이지 않음.
    # 왼팔은 cook_arm_a 두 곳을 cook_arm_b 로 바꿔 씀
    # ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_READ_STATE}" --feedback
    # (팔을 손으로 받친 상태에서만) 토크 해제. 결과의 torque=unverified: 손으로 확인
    # ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_SERVO_RELEASE}" --feedback
    # 토크 켜기. 힘이 들어간 것을 손으로 느낀 뒤 놓을 것
    # ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_SERVO_FOCUS}" --feedback
    # 오류 코드(충돌 보호 16~19 등) 지우기 → 다시 읽어 0 인지 확인
    # ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_CLEAR_ERROR}" --feedback
    def _direct(self, name: str, stop, feedback) -> str:
        """직접 작업 하나를 실행한다.

        Args:
            name: DIRECT_JOBS 중 하나.
            stop: 멈춰야 하면 True 를 돌려주는 함수.
            feedback: (단계 이름, 진행률) 을 받는 함수.

        Returns:
            'OK ...'(성공) 또는 실패 사유.
        """
        if stop():
            return 'CANCELED'
        feedback(name, 0.0)
        if stop():
            return 'CANCELED'
        try:
            if name == 'read_state':
                state = joint_motion.read_state(self.runner)
                state['last_servo_command'] = self.servo_cmd
                reason = 'OK ' + json.dumps(state, ensure_ascii=False)
            elif name == 'servo_release':
                reason = joint_motion.servo_release(self.runner)
                if reason.startswith('OK'):
                    self.servo_cmd = SERVO_RELEASE_SENT
            elif name == 'servo_focus':
                reason = joint_motion.servo_focus(self.runner)
                self.servo_cmd = SERVO_FOCUS_SENT
            elif name == 'clear_error':
                reason = joint_motion.clear_error(self.runner, stop)
            else:
                reason = 'UNKNOWN_JOB'
        except Exception as exc:   # noqa: BLE001  SDK·시리얼 예외는 사유로
            reason = f'{name}: {type(exc).__name__}: {exc}'
        feedback(name, 1.0)
        return reason

    def _ready(self, stop) -> str:
        """셀 작업 전용 읽기 검사. 응답 실패 시에도 전원·정지·해제 명령을 보내지 않는다."""
        if self.error == 'ARM_OFFLINE':
            # 관절 토픽 재개만으로는 복구되지 않는다. 독립적인 두 관측 모두 정상이어야 한다.
            first, why = self._ready_sample(stop)
            if why:
                return why
            time.sleep(joint_motion.STILL_CHECK_SEC)
            second, why = self._ready_sample(stop)
            if why:
                return why
            if max(abs(a-b) for a, b in zip(first, second, strict=True)) >= STILL_DEG:
                return 'ARM_MOVING'
            return 'CANCELED' if stop() else joint_motion.READY_OK
        _, why = self._ready_sample(stop)
        return why or joint_motion.READY_OK

    def _ready_sample(self, stop):
        if stop():
            return None, 'CANCELED'
        try:
            why = joint_motion.check_ready(self.runner)
            if why:
                return None, why
            row = self.runner.record_stage('ready_angles')
            q, why = self.runner.motion_angles(row, 'ready', stop)
            if why:
                return None, why
            if self.error == 'ARM_OFFLINE' and row.get('angle_failures'):
                return None, 'ARM_OFFLINE'
            with self.lock:
                status = self.backend.get_servo_status()
                free = self.backend.is_free_mode()
            row.update(servo_status=status, free_mode=free)
            if (status != [0] * 6 or not all(type(v) is int for v in status)
                    or type(free) is not int or free != 0):
                return None, f'STATE_UNCONFIRMED servo={status!r} free={free!r}'
            return q, 'CANCELED' if stop() else ''
        except Exception as exc:
            return None, f'STATE_UNCONFIRMED {type(exc).__name__}: {exc}'

    def _wok_arrival(self, target, stop):
        """마지막 스트림 명령 뒤 재전송 없이 6회 연속 정지와 도착을 확인한다."""
        deadline = time.monotonic() + self.cfg['move_timeout']
        previous, still = None, 0
        while time.monotonic() < deadline:
            if stop():
                return 'CANCELED'
            fault = joint_motion.error_reason(joint_motion.read_error(self.runner))
            if fault:
                return fault
            q = self.runner.read_angles()
            if q is None:
                return 'ARM_OFFLINE'
            joint_motion.check_angles(q)
            if (previous is not None
                    and max(abs(x-y) for x, y in zip(q, previous)) < STILL_DEG
                    and max(abs(x-y) for x, y in zip(q, target)) < min(
                        3., self.cfg['tolerance_deg'])):
                still += 1
                if still >= STILL_N:
                    return 'OK'
            else:
                still = 0
            previous = q
            time.sleep(.05)
        return 'ARM_TIMEOUT'

    def _wok(self, params, stop, fb):
        job = params.get('cell_job')
        token = params.get('session')
        preview = job == wok_sync.PREVIEW
        if preview and type(self.backend) is not FakeBackend:
            return 'SIM_ONLY'
        if (job not in wok_sync.JOBS or params.get('digest') != wok_sync.DIGEST
                or not isinstance(token, str) or len(token) != 32
                or any(c not in '0123456789abcdef' for c in token)):
            return 'BAD_PARAMS'
        rows = wok_sync.tracks(preview)[self.arm_id]
        why = self._ready(stop)
        if why != joint_motion.READY_OK:
            return why
        q = self.runner.read_angles()
        if q is None:
            return 'ARM_OFFLINE'
        joint_motion.check_angles(q)
        problem = joint_motion.j6_problem(q[5], rows[0][5])
        if problem:
            return problem
        delta = [abs(x-y) for x, y in zip(q, rows[0])]
        if max(delta) >= min(3., self.cfg['tolerance_deg']):
            return f'ENTRY_MISMATCH J{delta.index(max(delta))+1} delta={max(delta):.2f}'
        with self.lock:
            previous = self.backend.get_fresh_mode()
        if type(previous) is not int or previous not in (0, 1):
            return 'STATE_UNCONFIRMED'
        try:
            if previous != 1:
                with self.lock:
                    if stop():
                        return 'CANCELED'
                    self.backend.set_fresh_mode(1)
                    if self.backend.get_fresh_mode() != 1:
                        return 'STATE_UNCONFIRMED'
            why = self.wok_clock.play(self.runner, rows, token, self._motion_speed(params),
                                      stop, fb, self.arm_id, preview)
            if why == 'OK':
                why = self._wok_arrival(rows[-1], stop)
            if why != 'OK':
                self.runner._halt()
            return why
        finally:
            if previous != 1:
                with self.lock:
                    self.backend.set_fresh_mode(previous)
                    if self.backend.get_fresh_mode() != previous:
                        raise RuntimeError('FRESH_MODE_RESTORE_FAILED')

    def _named(self, job: str, stop, feedback, params: dict) -> str:
        """이름 동작 하나를 실행한다(joint_motion.execute + JobRunner)."""
        try:
            return joint_motion.execute(
                self.runner, self.arm_id, self.motion_jobs[job], stop,
                feedback, self._motion_speed(params), params.get('expected_start_deg'))
        except Exception as exc:   # noqa: BLE001  예외여도 팔은 세움
            self.runner._halt()
            return f'{type(exc).__name__}: {exc}'

    # [추가 2026-12-23] 팔을 움직이는 모든 작업이 지나는 한 곳
    def _guard(self, job: str, stop) -> str:
        """지금 자세에서 하면 안 되는 작업을 팔 모듈의 guard 로 거절한다(움직이지 않음).

        Args:
            job: 받은 작업 이름. 이름 동작이면 guard 에는 짧은 이름(예: 'home')을 넘긴다.
            stop: 멈춰야 하면 True 를 돌려주는 함수.

        Returns:
            '' 이면 해도 됨, 아니면 거절 사유(관절값을 못 읽은 사유 포함).
        """
        if self.guard is None:
            return ''
        start, why = self.runner.motion_angles(self.runner.record_stage('guard'), 'guard', stop)
        return why or self.guard(self.runner, self.motion_jobs.get(job, job), start)

    # [추가 2026-12-23]
    def _release_record(self, state: dict) -> dict:
        """관절값만으로 정리된 것이 확인되면 남은 기록을 지운다(움직이지 않음).

        팔 모듈이 release_at_rest(state) 를 내놓은 팔만. 물건을 쥐지 않아 쉬는 자세면
        되돌릴 것이 없는 팔(aab4)이 옛 단계·깨진 기록 때문에 계속 막히지 않게 한다.

        Args:
            state: 멈춘 것을 확인한 관절값(angles)이 든 기록. angles 가 없으면 지우지 않음.

        Returns:
            지웠으면 새 기록, 아니면 받은 그대로. 지우지 못하면 기록은 'unknown' 이 됨.
        """
        release = getattr(self.recover_module, 'release_at_rest', None)
        if release is None or 'angles' not in state or not release(state):
            return state
        try:
            self.runner.held.clear()
        except OSError:
            pass   # 기록이 'unknown' 이 되어 사람을 기다림
        self.runner.record_stage('held_released', before={k: state[k] for k in ('holding', 'stage')})
        return {**self.runner.held.get(), 'angles': state['angles']}

    # [추가 2026-12-23]
    def _recover_plan_job(self, stop) -> str:
        """RECOVER_PLAN: 멈춘 것을 확인한 관절값으로 복귀 계획을 답한다(움직이지 않음).

        PLAN_STILL_SEC 안에 멈춤이 확인되지 않으면 관절값 없이 계획을 세우고
        at_rest·auto 를 false 로 답한다.

        Args:
            stop: 멈춰야 하면 True 를 돌려주는 함수.

        Returns:
            'PLAN ' + JSON 또는 'CANCELED'.
        """
        end = time.monotonic() + PLAN_STILL_SEC
        why = 'STATE_UNCONFIRMED'
        while why and time.monotonic() < end:
            why = self.runner.verify_stationary(lambda: stop() or time.monotonic() >= end)
            if stop():
                return 'CANCELED'
            if why:
                time.sleep(0.05)
        self.runner.record_stage('plan_still', reason=why)
        state = self.runner.held.get()
        if not why:
            state['angles'] = list(self.runner.last_angles)
        state = self._release_record(state)
        todo = joint_motion.recover_plan(state, self.recover_module)
        todo['at_rest'] = joint_motion.at_rest(state, self.cfg, self.recover_module)
        todo['auto'] = todo['auto'] and not why
        return 'PLAN ' + json.dumps(todo, ensure_ascii=False)

    # [추가 2026-12-23] 팔 모듈의 복귀
    def _recover_job(self, params: dict, stop, fb) -> str:
        """RECOVER: 준비 확인 뒤 팔 모듈의 복귀(없으면 전의 방식)를 실행한다.

        Args:
            params: params_json. part(없으면 남은 것 모두), speed(없으면 RECOVER_SPEED).
            stop: 멈춰야 하면 True 를 돌려주는 함수.
            fb: (단계 이름, 진행률) 을 받는 함수.

        Returns:
            'OK' 또는 실패 사유.
        """
        part = params.get('part')
        if part is not None and not isinstance(part, str):
            return 'BAD_PARAMS'
        if self.recover_module is None:
            if part not in (None, 'base'):
                return f"BAD_PART {part!r} parts=['base']"
            return self.runner.run(RECOVER_JOB, '', 0.0, stop, fb)
        # 멈추는 중에 읽은 자세로 복귀 방법을 고르지 않게, 멈춘 것을 먼저 확인
        why = self.runner.verify_stationary(stop)
        if why:
            return why
        # 사람이 해야 하는 상태면 준비 확인보다 먼저 그 이유를 알림
        state = self._release_record(joint_motion.recover_state(self.runner))
        need = joint_motion.recover_plan(state, self.recover_module)['need_person']
        if need:
            return f'{joint_motion.NEED_PERSON} {need}'
        why = joint_motion.check_ready(self.runner)
        if why:
            return why
        try:
            speed = self._motion_speed({'speed': RECOVER_SPEED, **params})
        except ValueError:
            return 'BAD_PARAMS'
        return joint_motion.recover(self.runner, self.arm_id, self.recover_module, part,
                                    stop, fb, speed)

    def _job(self, gh: ServerGoalHandle) -> ArmJob.Result:
        """작업 하나를 실행한다(자세 목록대로, 키프레임은 쓰지 않음)."""
        g = gh.request
        # [수정 2026-12-11] 작업 지시 48 C(R05-09, T-113): 잠금 주인이 된 뒤
        # 형식을 읽음. 잠금을 못 가지면(다른 작업) REJECTED, params_json 이
        # JSON 객체가 아니면 BAD_PARAMS(작업 형식 오류)로 끝내고 잠금을 풂.
        # 전에는 json 오류만 잡아 목록·숫자면 try 밖 .get 에서 예외가 나
        # 잠금이 풀리지 않았음
        if not self._take_lock(g):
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
            trace = []
            self.runner.trace = trace
            js_stats = dict(skipped=0, published=0, max_gap_sec=0.)
            self._js_stats = js_stats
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
            # [수정 2026-12-14] 이름 동작·직접 작업. 서보 해제를 보낸 뒤에는
            # 토크 켜기(MOTION_SERVO_FOCUS)를 보내기 전까지 이동 작업을 받지 않음
            direct = self.motion_jobs.get(g.job)
            # [수정 2026-12-14 2차] 어느 갈래든 예외는 팔을 세우고 사유로 끝냄.
            # 전에는 TOOL_STEP·자세 작업의 예외가 실행 콜백 밖으로 나가 job 이
            # IDLE 로 돌아오지 않았음
            try:
                # [수정 2026-12-17] 작업 지시 71(T-134): 첫 생존 신호 확인
                # ([수정 2026-12-21] GitHub 에서 합침. GitHub 과 같이 모든 작업
                # 앞에서 확인)
                lost = self.fms.wait_first(stop)
                # [추가 2026-12-23] 들고 있는 것의 기록에 주문 번호. 읽기·복귀 작업은 바꾸지 않음
                moves = direct not in joint_motion.DIRECT_JOBS and g.job not in (
                    joint_motion.READY_JOB, RECOVER_JOB, RECOVER_PLAN_JOB, wok_sync.CHECK)
                if not lost and moves:
                    self.runner.held.set(task_id=self.task_id)
                if lost:
                    reason = lost
                elif g.job == RECOVER_PLAN_JOB:   # [추가 2026-12-23] 읽기만
                    reason = self._recover_plan_job(stop)
                elif (self.runner.stop_pending and g.job != joint_motion.READY_JOB
                      and direct != 'read_state'):   # [수정 2026-12-23] 멈춤 확인
                    reason = 'ARM_OFFLINE STOP_UNCONFIRMED'
                elif direct in joint_motion.DIRECT_JOBS:
                    reason = self._direct(direct, stop, fb)
                elif self.servo_cmd == SERVO_RELEASE_SENT:
                    reason = ('SERVO_RELEASED: 팔을 받친 채 MOTION_SERVO_FOCUS'
                              ' 를 먼저 보내세요')
                elif g.job == joint_motion.READY_JOB:
                    reason = self._ready(stop)
                    # [수정 2026-12-23] 멈춤 확인: 관절이 가만히 있는 것을 읽어야 막음을 풂
                    if self.runner.stop_pending and reason == joint_motion.READY_OK:
                        failure = self.runner.verify_stationary(stop)
                        if failure:
                            reason = failure
                        else:
                            self.runner.stop_pending = False
                            self.runner.record_stage('stationary_verified', stop_ack='UNCONFIRMED')
                elif self.error == 'ARM_OFFLINE':
                    reason = 'ARM_OFFLINE'
                elif (moves or g.job == RECOVER_JOB and self.recover_module is None) and (
                        blocked := self._guard(g.job, stop)):   # [추가 2026-12-23]
                    reason = blocked
                elif g.job == RECOVER_JOB:   # [수정 2026-12-23]
                    reason = self._recover_job(params, stop, fb)
                elif (self._chicken_sim is not None
                      and g.job in chicken_order_sim.STAGES.get(menu, {})):
                    reason = self._chicken_sim.run(self, g, params, stop, fb)
                elif g.job == wok_sync.CHECK:
                    reason = (self._ready(stop) if type(self.backend) is FakeBackend
                              else 'SIM_ONLY')
                elif g.job == wok_sync.CHILD:
                    reason = self._wok(params, stop, fb)
                elif params.get('play') == wok_sync.PREVIEW:
                    reason = (self.runner.step(params.get('keyframes') or [],
                                               params.get('speed'), stop, fb)
                              if type(self.backend) is FakeBackend else 'SIM_ONLY')
                elif direct in cartesian_job.JOBS:
                    reason = cartesian_job.run(self.runner, direct, params, stop, fb)
                elif g.job in self.motion_jobs:
                    reason = self._named(g.job, stop, fb, params)
                elif params.get('play') == tool_motion.PLAY_STEPS:
                    reason = self.runner.step(
                        params.get('keyframes') or [],
                        params.get('speed', self.cfg['speed']), stop,
                        fb)
                else:
                    reason = self.runner.run(g.job, phase, float(g.duration),
                                             stop, fb, menu)
            except Exception as exc:   # noqa: BLE001
                reason = f'{type(exc).__name__}: {exc}'
                try:
                    self.runner._halt()
                except Exception as e2:   # noqa: BLE001  시리얼 자체가 문제
                    reason += f' | STOP_FAILED {type(e2).__name__}'
            if reason.startswith('OK') and self._stop_requested(gh, why):
                reason = 'CANCELED'
            if reason == 'CANCELED' and not gh.is_cancel_requested:
                # 관제 사유를 보존한다. 취소 요청이 없는 종료는 abort로 알린다.
                reason = why[0] if why else SHUTDOWN_REASON
            # busy 해제 전에 상태를 확정한다. 일반 조회·취소가 통신 실패를 지우지 않는다.
            if self.runner.stop_pending:   # [수정 2026-12-23] 멈춤 확인
                self.error = 'ARM_OFFLINE'
                self.get_logger().error('STOP_UNCONFIRMED: motion blocked pending READY and stationary readback')
                if reason.startswith('OK'):
                    reason = 'ARM_OFFLINE STOP_UNCONFIRMED'
            elif reason.split(' ', 1)[0] == 'ARM_OFFLINE':
                self.error = 'ARM_OFFLINE'
            elif self.error == 'ARM_OFFLINE':
                if g.job == joint_motion.READY_JOB and reason == joint_motion.READY_OK:
                    self.error = ''
                    self.runner.record_stage('link_restored', previous='ARM_OFFLINE')
            else:
                self.error = 'GRIPPER_ERROR' if 'GRIPPER_UNCONFIRMED' in reason else ''
        finally:
            self.job = 'IDLE'
            self._js_stats = None
            # 마지막 간격은 후속 발행이 없어도 작업 종료 시점까지의 공백을 기록한다.
            last = getattr(self, '_js_last', None)
            if last is not None:
                js_stats['age_at_end_sec'] = round(time.monotonic() - last, 4)
            self.runner.trace = None
            if self.busy.locked():
                self.busy.release()
        # [수정 2026-12-14] 직접 작업은 'OK ...'(뒤에 값) 도 성공
        success = reason in ('OK', joint_motion.READY_OK) or (
            g.job == RECOVER_PLAN_JOB and reason.startswith('PLAN ')) or (direct in joint_motion.DIRECT_JOBS + cartesian_job.JOBS
                                     and reason.startswith('OK '))
        if success:
            gh.succeed()
        elif reason == 'CANCELED' and gh.is_cancel_requested:
            gh.canceled()
        else:
            gh.abort()
        if trace:
            self.get_logger().info('ARM_COMPARE ' + json.dumps(dict(
                arm=self.arm_id, backend=type(self.backend).__name__, task=g.task_id,
                job=g.job, phase=phase, reason=reason,
                joint_states=js_stats, stages=trace), default=str))
        msg = f'{g.job}{"@" + phase if phase else ""}: {reason}'
        # [수정 2026-12-05] 작업 지시 35 A(T-99): 작업 중 최대 수신 간격
        if self.fms.ever:
            msg += f' (생존 신호 최대 간격 {self._hb_gap_max:.2f} s)'
        if success:
            self.get_logger().info(msg)
        else:
            self.get_logger().warning(msg)
        return ArmJob.Result(success=success, reason=reason)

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
            result = self.backend.stop()
            # [수정 2026-12-23] 멈춤 확인: 종료 때 정지 응답이 없으면 알림
            if (self.runner.stop_confirm and isinstance(self.backend, MyCobotBackend)
                    and result in (-1, None)):
                self.get_logger().error('STOP_UNCONFIRMED during shutdown')
                return False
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
    # [수정 2026-12-14] 작업이 관절값을 읽고 있으면(JS_CACHE_SEC 안) 그 값을
    # 발행. 전에는 이름 동작이 잠금을 동작 내내 쥐어 이동 중 발행이 멈췄음
    def _publish(self) -> None:
        """관절값을 라디안으로 발행한다(읽지 못하거나 바쁘면 쉼)."""
        stats = getattr(self, '_js_stats', None)
        if getattr(self, '_simulate_motion', False):
            a = self.backend.get_angles()
        else:
            a = self.runner.js_angles()
        if a is None:
            if stats is not None:
                stats['skipped'] += 1
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = JOINTS
        js.position = [math.radians(v) for v in a]
        self.pub_js.publish(js)
        # [수정 2026-12-21] 서빙 팔 겸용: 예전 serving_arm_driver 의 관절 토픽에도 냄
        if getattr(self, 'serving', None):
            self.pub_serving_js.publish(js)
        now = time.monotonic()
        if stats is not None:
            stats['published'] += 1
            gap = now - getattr(self, '_js_last', now)
            stats['max_gap_sec'] = max(stats['max_gap_sec'], round(gap, 4))
        self._js_last = now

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
        # 마지막 spin_once가 예약한 콜백이 실행기 가드 해제와 겹치지 않도록
        # 새 입력을 끊고 한 주기만 비운다. SDK 작업의 무기한 종료 대기는 금지.
        executor.remove_node(node)
        if rclpy.ok():
            executor.spin_once(timeout_sec=0.05)
        # [수정 2026-12-17] 구버전 rclpy(aa85)는 wait_for_threads 인자가 없음
        ros_compat.shutdown_executor(executor)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
