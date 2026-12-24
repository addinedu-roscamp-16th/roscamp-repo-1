"""aa1f 접시 옮기기(transfer_plate)의 단계: 카메라로 잡고 놓기 + 부드러운 재생.

[신규 2026-12-18] experiments/aa1f/cycle.py 의 SEQ_END=TRAY 순서(2026-12-17 t12 사용자
확인 "홈에 제대로 앉았어", t14 AMR 을 옮긴 뒤에도 성공)를 팀 구동부 JobRunner 위에서
돌도록 옮김. 전체 순서는 aa1f_motions.transfer_plate(robot) 에 원본처럼 한 줄씩 적혀 있고
(robot = 이 모듈의 Transfer: moveJ, gripper_open, find_groove, grasp_by_camera, check_held,
place_by_camera, home), ROS 작업 MOTION_TRANSFER_PLATE(구동부 named_motions:=true)로
실행된다. 원본 고정값 13단계(접시옮기기1215)에서 자세 23 잡기와 자세 16 놓기만
카메라로 바꾼 것이다.

순서(기본 자세 TRAY_OBS 에서 시작해 TRAY_OBS 로 끝남):
  1. 빈손으로 홈을 봄: 거치대와 같은 '카메라-대상' 관계의 자세(PLACE_OBS)로 가서
     파란 홈 중심·크기·각도를 재고, 어긋나면 그만큼 옮겨 다시 봄(최대 4번).
     홈 크기(34 mm)로 거리를 구해 놓을 자세를 IK 로 계산.
  2. 경유 자세 POSE_24 → POSE_11 → 열기 → POSE_OBS(원본 자세 15·1·2 를 합침).
  3. 관측 자세에서 배경 맞춤(카메라 붙은 각도 변화 보정) → 접시 위치·높이 측정 →
     잡기 24 mm 위 → 천천히 내려감 → 근접 사진으로 비교, 4 mm 넘게 어긋나면 다시
     올라갔다 내려옴(최대 3번) → 24 로 닫음(29 이상이면 쥠).
  4. 30 mm 들기 → POSE_11 → POSE_24 (들고 가는 이동은 CARRY 배수).
  5. 이번 잡기의 손안 위치·접시 각도로 놓을 자세를 고침 → 위에서 40/27/13 mm 를
     거쳐 천천히 내려 열기 → 위로 → PLACE_OBS 에서 결과 사진(기록만) → TRAY_OBS.
멈춤([수정 2026-12-23] 결정 1): 빈손이면 한 번 더 해 보고(again) 안 되면 0 자세로 가서
이유를 돌려준다(stopped). 접시를 들었으면 놓는 것으로 이어 가고(deliver), 쟁반이 그대로인지
모르면 놓을 자리 2 cm 위에서 든 채 기다린다(hover, HOLDING_PLATE). 취소·관절 오류·읽기 실패는
그 자리에 선다. 들고 있는지는 runner.held 에 남아 다음 실어라가 이어 받는다. 관절값 경계는 joint_motion.check_angles 와
J6 180도 규칙(j6_problem)으로 검사한다.

이동 두 가지(실험과 같음):
  - one-shot(부드러운 재생): 최소저크 s(u)=10u^3-15u^4+6u^5 경로를 10 Hz 로 0.3초
    앞 자세를 보냄(1.5도 넘게 바뀔 때만, aa1f 는 1도 미만 명령을 무시). 각
    명령의 SDK 속도는 경로 속도에 비례(최소 4, 최고 speed). 고정 자세와 큰 이동.
  - 짧은 이동: 18도 이하 조각으로 나눠 send_angles 후 멈출 때까지 기다림.
    접시 위로 내려가기·다시 맞추기·놓기처럼 짧고 정확해야 하는 곳.
그리퍼: aa1f 펌웨어는 설정 명령에 응답하지 않아서 응답을 기다리지 않고 보낸 뒤
값이 멈출 때까지 읽는다(0.5초까지 안 움직이면 한 번 다시 보냄).

카메라·보정값: 공용 arm_vision 모듈, aa1f 보정값은 arm_data/jetcobot_aa1f/calib.json
(카메라 송신기 스냅샷 주소 포함, 환경 변수 FRYBOT_CAMERA_JETCOBOT_AA1F=호스트:포트 가
우선). 사진과 기록은 FRYBOT_AA1F_STATE(기본
~/.local/state/frybot/aa1f)의 transfer_plate.jsonl, last/ 에 남는다(last/ 는 매번 덮어씀).
"""
import json
import random
import os
from pathlib import Path
import time

import numpy as np

from frybot_arm.arms.aa1f import aa1f_motions as M
from frybot_arm.vision import arm_vision
from frybot_arm.core import joint_motion
from frybot_arm.core.held_state import HeldState
from frybot_arm.kinematics.team_kinematics import ArmModel

HERE = Path(__file__).resolve().parent
ARM_ID = joint_motion.TRANSFER_ARM          # 'jetcobot_aa1f'
REF = arm_vision.calib(ARM_ID)                 # aa1f 전용 보정값(다른 팔과 따로)
STATE = Path(os.environ.get('FRYBOT_AA1F_STATE', str(Path.home() / '.local/state/frybot/aa1f')))
CAMERA = arm_vision.camera(ARM_ID, REF)

ARM = ArmModel(str(HERE.parents[1] / 'kinematics' / 'flange_chain.urdf'))  # [수정 2026-12-19] kinematics/ 로 옮김
BIAS = np.array(REF['bias'], float)
RZ90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])

# 카메라 모델(관측 자세 기준)
J0 = np.array(REF['cam']['J0'], float)
W0 = float(REF['cam']['W0'])
FOE = np.array(REF['cam']['FOE'], float)
K = float(REF['cam']['K'])
PR = REF['plate_ref']
D_REF = K / PR['width']                      # 기준 잡기에서 카메라-접시 거리(mm)
JG = J0 * (PR['width'] / W0)
YR = PR['top_y'] + 15
RX_REF = float(np.polyval(PR['right'], YR))
XT = RX_REF - 0.5 * PR['width']
TOP_REF = float(np.polyval(PR['top'], XT))
N_CLOSE = 2

OBS = np.array(REF['obs']['q'], float)       # 모델 값(명령값 = + BIAS = M.POSE_OBS)
OBS_E = np.array(REF['obs']['obs_e'], float)
D_LAST = float(REF['obs']['d_last'])
R0 = None                                     # 관측 자세 도구 방향(아래 _init 에서)
GR = REF['grasp']
G0 = np.array(GR['q'], float)
OFF = np.array(GR['off'], float)
TR = REF['tray']
Q2_GRASP = np.array(TR['q2_grasp'], float)
Q2_OBS = np.array(TR['q2_obs'], float)
C_P = np.array(TR['c_p'], float)
D_P = float(TR['d_p'])
E_Q2 = np.array(TR['e_q2'], float)
PLACE_OFF = np.array(TR['place_off'], float)
PLACE_YAW_OFF = float(TR.get('place_yaw_off', 0.0))   # [수정 2026-12-19] 놓는 J6 각도 손 보정(도)
# [수정 2026-12-19] 서보가 무시하는 작은 명령의 크기(도, 실측 → calib servo.deadband). 느린 이동의 앞서 보내기·명령 간격을 이 값으로 정함
DEADBAND = float(REF['servo']['deadband'])


def FK(q):
    """플랜지 자세(4x4, mm)."""
    t = np.array(ARM.flange(list(q)), float)
    t[:3, 3] *= 1000
    return t


R0 = FK(OBS)[:3, :3]
GZ0 = FK(G0)[:3, 3]
TREL = np.linalg.inv(FK(Q2_GRASP)) @ FK(Q2_OBS)
P16_XYZ = FK(TR['pose16'])[:3, 3] + [0, 0, TR['place_dz']]


def _play_T(pts, fast):
    """부드러운 재생 시간(s): 가장 많이 움직이는 관절 폭과 경로 길이로 정함.

    [수정 2026-12-22] fast 는 배수 하나 또는 구간마다의 배수 목록(잡은 직후 들기처럼 느려야 하는 구간만 느리게).
    """
    fs = np.broadcast_to(np.asarray(fast, float), (len(pts) - 1,))
    span = max(float(np.max(np.abs(p - pts[0]))) for p in pts) / fs.max()
    path = sum(float(np.linalg.norm(p1 - p0)) / f for p0, p1, f in zip(pts, pts[1:], fs))
    L = span if len(pts) == 2 else max(span, path)
    return max(1.5 / fs.max(), 1.875 * L / 30.0)


def _too_long(pts, fast):
    """한 번에 재생할 수 없는 길(한 구간 90도 넘음 또는 15 s 넘음)."""
    return any(np.max(np.abs(p1 - p0)) > 90 for p0, p1 in zip(pts, pts[1:])) or _play_T(pts, fast) > 15


class Stop(Exception):
    """순서를 멈추는 이유(작업 결과의 reason)."""


# [추가 2026-12-23] 결정 1: 멈춘 이유에 따라 할 일. 아래 둘에 없는 이유(취소, 관절 오류, 읽기 실패, 시간 초과,
# 관절 한계 등)는 그 자리에 섬
# 빈손이면 앞 자세로 물러나 한 번 더 해 볼 것
AGAIN = ('NO_PLATE_AT_GRASP', 'NOT_ALIGNED', 'GRIP_WEAK', 'PLATE_NOT_', 'PLATE_ROTATED', 'PLATES_', 'REAR_PLATE_ODD',
         'HEIGHT_OUT_OF_RANGE', 'CAM_REG_FAIL', 'CAMERA_LOST', 'IK_FAIL', 'TOO_LOW', 'TOO_FAR_XY', 'NO_GROOVE',
         'GROOVE_ONLY_PARTIAL', 'GROOVE_DEPTH_ODD', 'GROOVE_TOO_FAR', 'GROOVE_ROTATED', 'TRAY_NOT_READY',
         'TRAY_SLOT_UNCLEAR', 'GRIPPER_NO_MOTION')
# 더 해 보지 않고 다음으로(빈손이면 0 자세, 접시를 들었으면 이어서 놓기): 이동은 moves 가 이미 한 번 더 했음
GO_ON = ('MOVE_NOT_REACHED', 'APPROACH_BLOCKED', 'GROOVE_WAIT_TIMEOUT', 'PLATE_LOST', 'PLACE_', 'TWO_NEEDS_TRAY_FAR',
         'NO_HELD_PLAN')
HOLDING = 'HOLDING_PLATE'   # 결과 사유의 앞말: 접시를 들고 있음


def stay(why):
    """그 자리에 서야 하는 이유인지(AGAIN·GO_ON 에 없으면 모두)."""
    return not str(why).startswith(AGAIN + GO_ON)


def seg_off(q, a, b):
    """관절값 q 와 선분 a→b 의 차이(가장 큰 관절, 도)."""
    a, d = np.asarray(a, float), np.asarray(b, float) - np.asarray(a, float)
    u = float(np.clip(np.dot(np.asarray(q, float) - a, d) / max(float(d @ d), 1e-9), 0.0, 1.0))
    return float(np.max(np.abs(q - (a + u * d))))


def _rz(deg):
    """z 축 회전 행렬(도)."""
    c, n = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, -n, 0.0], [n, c, 0.0], [0.0, 0.0, 1.0]])


def _ik(p_mm, rot, seed, what):
    r = ARM.ik(np.asarray(p_mm, float) / 1000, axis=rot[:, 2], axis2=rot[:, 0],
               tool_axis2=(1, 0, 0), seeds=[list(seed)])
    if not r.ok:
        raise Stop(f'IK_FAIL {what}')
    return np.array(r.q_deg, float)


def place_T(dxy=(0.0, 0.0), z=None):
    """놓는 플랜지 자세: q2 잡기 방향을 z 로 90도 돌림(J6 가 -35 근처에 머묾)."""
    t = np.eye(4)
    t[:3, :3] = RZ90 @ FK(Q2_GRASP)[:3, :3]
    t[:3, 3] = P16_XYZ + [dxy[0], dxy[1], 0.0]
    if z is not None:
        t[2, 3] = z
    return t


def _ikT(t, seed, what):
    return _ik(t[:3, 3], t[:3, :3], seed, what)


def place_qs(dxy, dyaw, z_rel):
    """놓는 자세와 그 위 40/27/13 mm 자세(J6 에 dyaw 더함)."""
    q_pl = _ikT(place_T(dxy, z_rel), TR['pl_seed'], 'PLACE')
    q_pl[5] += dyaw
    steps = []
    for h in TR['pre_h']:
        qh = _ikT(place_T(dxy, z_rel + h), q_pl, f'PLACE_{h}')
        qh[5] += dyaw
        steps.append(qh)
    return dict(place=q_pl, pre=steps[0], down=steps[1:])


# ---- [신규 2026-12-22] 관측 자세에서 홈 위치 계산: 손목에 달린 카메라의 자리·방향(calib tray.far) ----

def whole(g):
    """고를 수 있는 홈인지. 사진 끝에 살짝 닿아도(place_5: 왼쪽 홈 위쪽) 모양이 거의 다 보이면 후보로 씀(위치는 쟁반 위에서 다시 맞춤)."""
    a, b = g['wh']
    return bool(g['ok'] or (g['area'] > arm_vision.GROOVE_MIN_AREA and 0.85 < a / max(b, 1) < 1.18))


def far_ray(q, px, z=None):
    """사진 px 가 가리키는 점(base mm).

    Args:
        q: 읽은 관절의 모델 값(BIAS 뺌).
        px: 사진 px.
        z: 만날 면의 높이(mm). None 이면 쟁반 홈 면.

    Returns:
        np.ndarray: 쟁반 홈 면(tray.far.z)과 만나는 점, base 좌표 xyz(mm). px 가 None 이면 (카메라 방향 3x3, 카메라 자리).
    """
    f, t = TR['far'], FK(q)
    a = np.array(f['rotvec'], float)
    n = np.linalg.norm(a)
    k = a / n
    x = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    rot = t[:3, :3] @ (np.eye(3) + np.sin(n) * x + (1 - np.cos(n)) * x @ x)
    o = t[:3, 3] + t[:3, :3] @ np.array(f['t'], float)
    if px is None:
        return rot, o
    w = rot @ np.array([(px[0] - 320.0) / TR['fx'], (px[1] - 240.0) / TR['fx'], 1.0])
    return o + w * ((f['z'] if z is None else z) - o[2]) / w[2]


def far_xy(q, px):
    """관측 사진의 홈 중심 px → 놓기 기준에서 base xy(mm, tray_plan 의 dxy 와 같은 뜻)."""
    return far_ray(q, px)[:2] - P16_XYZ[:2] - np.array(TR['far']['c'], float)


def far_px(q, xy):
    """far_xy 의 반대: 홈 위치 dxy → 지금 자세에서 보일 px."""
    rot, o = far_ray(q, None)
    p = rot.T @ (np.append(np.asarray(xy, float) + P16_XYZ[:2] + np.array(TR['far']['c'], float), TR['far']['z']) - o)
    return np.array([320.0, 240.0]) + TR['fx'] * p[:2] / p[2]


def plate_pose(q, quad, z):
    """[신규 2026-12-23] 접시 안쪽 테두리 네 모서리 px → base 자리.

    카메라 자리(calib tray.far)로 테두리 높이 z 의 면에 옮긴 값. 카메라가 틀어지면 자리 전체가 몇 mm 밀리므로
    (12-22 와 12-23 사이 y 약 4 mm) 같은 사진의 두 접시 차이로만 씀.

    Args:
        q: 읽은 관절의 모델 값(BIAS 뺌).
        quad: 4x2 px(왼위, 오른위, 오른아래, 왼아래).
        z: 접시 테두리 높이(base mm).

    Returns:
        tuple: (중심 xy mm, 방향각 도, 네 변 길이 mm).
    """
    p = np.array([far_ray(q, c, z)[:2] for c in quad])
    e = np.roll(p, -1, 0) - p
    a = np.unwrap(np.arctan2(e[:, 1], e[:, 0]) + np.pi / 2 * np.arange(4), period=2 * np.pi)
    return p.mean(0), float(np.degrees(np.median(a))), np.linalg.norm(e, axis=1)


OBS_MISS_MAX = 8.0   # [수정 2026-12-23] 접시 관측 자세(04_obs)의 도착 기준(도)


class Transfer:
    """한 번의 실행(팔 입출력, 카메라, 기록)."""

    yaw = 0.0        # [수정 2026-12-22] 접시 각도에 맞춰 집게를 돌린 각도(도, 사진 기준)
    near_yaw = 0.0   # 근접 사진에서 남은 각도
    yaw_max = float(GR.get('yaw_max', 0.0))   # [수정 2026-12-23] 집게를 돌리는 한도(뒤 접시는 calib grasp.rear.yaw_max)
    side = None      # [수정 2026-12-23] 놓을 홈('left'·'right', 관측 사진 기준). None 이면 예전처럼 무작위

    def __init__(self, runner, canceled, feedback, vision=None):
        self.r = runner
        self.canceled = canceled
        self.fb = feedback
        self.v = vision
        self.camw = None
        self.gest = None
        self.floor = 0.0
        self.blind = False   # 카메라가 끊겨 근접 확인 없이 관측 사진만으로 잡았는지
        self._via = []       # [수정 2026-12-19] 멈추지 않고 지나갈 경유점(다음 부드러운 이동에 붙음)
        self.cam_lost = None   # 방금 사진 묶음 중 카메라가 끊긴 이유
        self.reg_img = None    # 관측 자세에서 찍은 배경 맞춤 사진(카메라가 끊기면 접시 측정에도 씀)
        self.run = time.strftime('%Y%m%d_%H%M%S')
        self.place_fail = None   # 놓기 확인 불합격 이유(합격이면 None)
        # [추가 2026-12-23] 결정 1: 들고 있는 것의 기록(구동부가 만든 것, 재시작해도 남음)
        self.held = getattr(runner, 'held', None) or HeldState()
        self.pl, self.e_grip, self.ang_obs = None, None, None
        self.move_tries = int(REF['retry']['move'])   # 덜 간 이동을 다시 하는 횟수(0 자세로 갈 때는 0)
        self.recheck = False     # 놓기 전에 쟁반이 그대로인지 봐야 하는지
        self.view = None         # [추가 2026-12-23] 홈이 화면 안에 다 들어오게 옮긴 관측 자세(명령값)
        self.obs0 = None         # [수정 2026-12-22] 관측 자세에서 찍은 놓기 전 사진과 홈들(calib tray.far 가 있을 때)
        self.t0 = time.monotonic()
        STATE.mkdir(parents=True, exist_ok=True)
        (STATE / 'last').mkdir(exist_ok=True)
        self._log = open(STATE / 'transfer_plate.jsonl', 'a', encoding='utf-8')

    # ---- 기록 ----
    def log(self, **k):
        k = dict(run=self.run, t=round(time.monotonic() - self.t0, 2), **k)
        self._log.write(json.dumps(k, ensure_ascii=False, default=_json) + '\n')
        self._log.flush()

    def close(self):
        self._log.close()

    # ---- 팔 입출력 ----
    def check(self):
        if self.canceled():
            self.r._halt()
            raise Stop('CANCELED')

    def read(self):
        q = self.r.read_angles()
        if q is None:
            raise Stop('ARM_OFFLINE')
        return np.array(q, float)

    def grip_value(self):
        with self.r.lock:
            g = self.r.b.get_gripper_value()
        return g if type(g) is int else None

    def pause(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self.check()
            time.sleep(min(0.05, max(0.0, end - time.monotonic())))

    def _ready_to_send(self, q):
        try:
            joint_motion.check_angles([float(v) for v in q])
        except ValueError as e:
            raise Stop(str(e)) from None
        with self.r.lock:
            code = self.r.b.get_error_information()
        why = joint_motion.error_reason(code)
        if why:
            raise Stop(why)

    def settle(self, goal, timeout=12.0):
        """멈출 때까지 기다림: 목표 3도 안에서 2번 연속 정지, 멀면 12번(움직임 시작 전·막힘).

        [수정 2026-12-21] 공통 구동부(cook_arm_driver._settle·_wait)와 같은 규칙: 목표에서 먼 채 멈췄고
        - 출발 자세에서 NO_START_DEG 도 안 움직였으면(보드가 명령을 놓침, runner.resend_no_start) 또는
        - 조금 움직이다 목표 앞에 섰으면(runner.stall_resend)
        오류 0 을 확인하고 마지막으로 보낸 명령을 같은 값으로 1번만 다시 보낸 뒤 처음부터 다시 지켜봄.
        목표 너머로 밀지 않음. 두 번째도 못 가면 지금처럼 멈춘 자리를 돌려줌(부르는 쪽이 판정).
        """
        t0 = time.monotonic()
        last, still, start, resent = None, 0, None, False
        while time.monotonic() - t0 < timeout:
            self.check()
            time.sleep(0.1)
            q = self.r.read_angles()
            if q is None:
                continue
            start = q if start is None else start
            if last is not None and max(abs(a - b) for a, b in zip(q, last)) < 0.12:
                still += 1
                near = max(abs(a - b) for a, b in zip(q, goal)) < 3.0
                dt = time.monotonic() - t0
                if still >= 2 and dt > 0.3 and near:
                    return np.array(q, float)
                if still >= 12 and dt > 2.0:
                    if not resent and self._resend_once(q, start, goal):
                        resent = True
                        t0, last, still, start = time.monotonic(), None, 0, None
                        continue
                    return np.array(q, float)
            else:
                still = 0
            last = q
        return None

    def _resend_once(self, q, start, goal):
        """[수정 2026-12-21] settle 에서 목표에서 먼 채 멈췄을 때 마지막 명령을 1번 다시 보냄. 보냈으면 True."""
        moved = max(abs(a - b) for a, b in zip(q, start))
        kind = 'no_start' if moved < joint_motion.NO_START_DEG else 'stall'
        if not getattr(self.r, 'resend_no_start' if kind == 'no_start' else 'stall_resend', False):
            return False
        cmd = getattr(self, '_last_cmd', None)
        if cmd is None or max(abs(a - b) for a, b in zip(cmd[0], goal)) > 0.006:   # 보낸 값은 0.01 반올림
            return False   # 마지막 명령이 이 목표가 아니면(재생 중간 등) 다시 보내지 않음
        with self.r.lock:
            code = self.r.b.get_error_information()
            if not (type(code) is int and code == 0) or self.canceled():
                self.log(step='resend_skip', kind=kind, error=code)
                return False
            # [수정 2026-12-23] 재생 끝의 느린 속도(4)로 다시 보내면 J1 이 4.1° 앞에서 안 움직였음(08:49 싣기)
            # → 보통 속도로 다시 보냄. 목표는 그대로
            self.r.b.stream_angles(cmd[0], max(cmd[1], M.SPEED))
        self.log(step='resend', kind=kind, q=q, goal=goal, moved=round(float(moved), 2))
        return True

    def _send(self, q, speed):
        self._ready_to_send(q)
        self.check()
        cmd = [round(float(v), 2) for v in q]
        with self.r.lock:
            self.r.b.stream_angles(cmd, int(speed))
        self._last_cmd = (cmd, int(speed))   # [수정 2026-12-21] settle 의 1번 재전송용

    def play(self, pts, T, speed, hz=10.0, lead=None, min_step=None, vmin=4, fast=1.0):
        """최소저크 부드러운 재생(experiments/aa1f/tools/aa1fd.py 'play').

        pts: 지금 자세에서 시작하는 관절값 꺾은선(마지막 = 목표). 경유점에서 멈추지 않고 길이
        비율로 한 번의 최소저크 속도로 지나가며 끝에서만 멈춤을 기다림.
        fast: 구간마다의 속도 배수(하나면 모두 같음). speed 는 가장 빠른 구간의 SDK 속도.
        """
        goal = pts[-1]
        self._ready_to_send(goal)
        # [수정 2026-12-19] 느린 이동에서 천천히 움직이는 관절의 명령이 서보 무시 폭(DEADBAND) 안에 머물러 관절마다
        # 따로 멈췄다 가던 것(12-19 계측: 11_place 에서 J4 가 늦게 따라와 접시 최대 3.5° 기울어짐) → 움직이는 관절 중
        # 가장 느린 관절이 무시 폭의 2배 앞을 받도록 앞서 보내는 시간을 이동마다 계산(빠른 이동은 0.3 s 그대로)
        if min_step is None:
            min_step = 2 * DEADBAND
        if lead is None:
            d = np.abs(np.asarray(goal, float) - np.asarray(pts[0], float))
            v = d[d >= 2 * DEADBAND] / T
            lead = float(np.clip(2 * DEADBAND / v.min(), 0.3, T / 3)) if v.size else 0.3
        if not 1 <= speed <= 50 or not 0.5 <= T <= 15:
            raise Stop(f'PLAY_PARAMS speed={speed} T={T}')
        for p0, p1 in zip(pts, pts[1:]):
            why = joint_motion.j6_problem(float(p0[5]), float(p1[5]))
            if why:
                raise Stop(why)
        fs = np.broadcast_to(np.asarray(fast, float), (len(pts) - 1,))
        seg = np.array([np.linalg.norm(p1 - p0) for p0, p1 in zip(pts, pts[1:])]) / fs
        cum = np.concatenate([[0.0], np.cumsum(seg)])

        def at_s(s):
            d = s * cum[-1]
            i = min(int(np.searchsorted(cum, d, side='right')) - 1, len(seg) - 1)
            f = 0.0 if seg[i] == 0 else (d - cum[i]) / seg[i]
            return pts[i] + f * (pts[i + 1] - pts[i])

        def rate(s):      # 이 구간의 속도 배수 / 가장 빠른 구간
            return float(fs[min(int(np.searchsorted(cum, s * cum[-1], side='right')) - 1, len(seg) - 1)] / fs.max())
        with self.r.lock:
            fm0 = self.r.b.get_fresh_mode()
            if type(fm0) is not int or fm0 not in (0, 1):
                raise Stop('STATE_UNCONFIRMED fresh_mode')
            if fm0 != 1:
                self.r.b.set_fresh_mode(1)
        try:
            last = pts[0]
            t0 = time.monotonic()
            k = 0
            while True:
                if self.canceled():
                    self.r._halt()
                    raise Stop('CANCELED')
                k += 1
                t = time.monotonic() - t0
                u = min(1.0, (t + lead) / T)
                s = u ** 3 * (10 - 15 * u + 6 * u * u)
                vel = 30 * u * u * (1 - u) ** 2 / 1.875
                tgt = goal if u >= 1.0 else at_s(s)
                if u >= 1.0 or np.max(np.abs(tgt - last)) >= min_step:
                    v = max(vmin, int(round(speed * vel * rate(min(s, 1.0)))))
                    cmd = [round(float(a), 2) for a in tgt]
                    with self.r.lock:
                        self.r.b.stream_angles(cmd, v)
                    self._last_cmd = (cmd, v)   # [수정 2026-12-21] settle 의 1번 재전송용
                    last = tgt
                if u >= 1.0:
                    break
                time.sleep(max(0.0, t0 + k / hz - time.monotonic()))
            qa = self.settle(goal)
        finally:
            if fm0 != 1:
                with self.r.lock:
                    self.r.b.set_fresh_mode(fm0)
        if qa is None:
            self.r._halt()
            raise Stop('ARM_TIMEOUT play')
        return qa

    def moves(self, name, *qs, speed=M.SPEED, one=False, fast=1.0, miss_max=4.0):
        """모델 관절값(BIAS 전) 목록으로 이동. one=True 면 한 번에(부드러운 재생, 경유점에서 안 멈춤).

        miss_max: 끝에서 목표와 이 각도(도)보다 더 어긋나면 MOVE_NOT_REACHED.
        """
        self.check()
        if self._via and one:
            # 붙였을 때 한 구간이 90도를 넘으면(STEP_TOO_BIG 검사) 붙이지 않고 경유점에서 한 번 멈춤
            # 붙인 길이 한 번 재생의 최대 시간(play 검사 15 s)을 넘어도 앞 경유점까지 먼저 가서 한 번 멈춤
            # (12-19: 잡기 실패 뒤 거치대 위 → 초기 자세 15.9 s)
            while self._via and _too_long(
                    [self.read()] + [q + BIAS for _, q, _ in self._via] + [np.asarray(q, float) + BIAS for q in qs],
                    [f for _, _, f in self._via] + [fast] * len(qs)):
                self._flush_one()
        if self._via:
            if one:   # 쌓인 경유점을 이 이동의 앞 경유점으로 붙여 한 번에 지나감
                name = '+'.join([n for n, _, _ in self._via] + [name])
                fast = [f for _, _, f in self._via] + [fast] * len(qs)
                qs = tuple(q for _, q, _ in self._via) + tuple(qs)
                self._via = []
            else:
                self.flush()
        # [수정 2026-12-23] 결정 1: 덜 갔으면 온 길로 조금 물러났다가 한 번 더(같은 명령을 다시 보내지 않음)
        pts = [self.read()] + [np.asarray(q, float) + BIAS for q in qs]
        fast = list(np.broadcast_to(np.asarray(fast, float), (len(qs),)))
        for n in range(self.move_tries + 1):
            t_start = time.monotonic()
            qa = self._go(name, pts, one, speed, fast)
            miss = float(np.max(np.abs(qa - pts[-1])))
            self.log(step='move', name=name, q=qa, sec=round(time.monotonic() - t_start, 2), miss=round(miss, 2))
            if miss <= miss_max:
                return
            if n < self.move_tries:
                pts, fast = self._back_off(name, pts, fast, qa)
        raise Stop(f'MOVE_NOT_REACHED {name} {miss:.1f}')

    def _go(self, name, pts, one, speed, fast):
        """명령값 꺾은선 pts(처음 = 지금 자세)를 따라 한 번 감. 멈춘 자리(읽은 값)."""
        sp = min(50, round(speed * float(np.max(fast))))
        if one:
            if len(pts) > 2 and any(np.max(np.abs(p1 - p0)) > 90 for p0, p1 in zip(pts, pts[1:])):
                raise Stop(f'STEP_TOO_BIG {name}')
            return self.play(pts, round(max(1.0, _play_T(pts, fast)), 2), sp, fast=fast)
        cur = prev = pts[0]
        out = []
        for tgt in pts[1:]:
            n = int(np.ceil(np.max(np.abs(tgt - cur)) / 18.0))
            out += [cur + (tgt - cur) * (k / n) for k in range(1, n + 1)] or [tgt]
            cur = tgt
        for q in out:
            if np.max(np.abs(q - prev)) > 20:
                raise Stop(f'STEP_TOO_BIG {name}')
            why = joint_motion.j6_problem(float(prev[5]), float(q[5]))
            if why:
                raise Stop(why)
            self._send(q, sp)
            qa = self.settle(q)
            if qa is None:
                self.r._halt()
                raise Stop(f'ARM_TIMEOUT {name}')
            prev = q
        return qa

    def _back_off(self, name, pts, fast, qa):
        """[신규 2026-12-23] 덜 간 자리 qa 에서 온 길 쪽으로 retry.back_deg 도 물러남.

        Returns:
            tuple: (물러난 자리에서 남은 길, 구간 배수). 다시 갈 때는 기본 속도를 넘지 않음.
        """
        i = int(np.argmin([seg_off(qa, a, b) for a, b in zip(pts, pts[1:])]))
        d = pts[i] - qa
        far = float(np.max(np.abs(d)))
        if far > DEADBAND:       # 출발도 못 했으면 물러날 길이 없음
            back = qa + d * min(1.0, float(REF['retry']['back_deg']) / far)
            self._send(back, M.SPEED_SLOW)
            if self.settle(back) is None:
                self.r._halt()
                raise Stop(f'ARM_TIMEOUT {name}')
        self.log(step='back_off', name=name, seg=i, q=qa)
        return [self.read()] + pts[i + 1:], [min(float(f), 1.0) for f in fast[i:]]

    def via(self, name, q, fast=1.0):
        """[수정 2026-12-19] 멈추지 않고 지나갈 경유점(모델 값). 다음 부드러운 이동에 붙어 한 번에 지나감.

        사용자: 로봇이 뚝뚝 끊김(12-19 계측: 카메라·그리퍼 일이 없는 경유 자세에서도 0.3~1.3 s 씩 섬).
        사진·그리퍼 닫기·끝 전에는 flush 로 먼저 감.
        """
        self._via.append((name, np.asarray(q, float), fast))

    def flush(self):
        """쌓인 경유점까지 한 번에 감(마지막 경유점에서 멈춤)."""
        while self._via:
            self._flush_one()

    def _flush_one(self):
        """쌓인 경유점 앞에서부터 한 번 재생 시간(15 s)·한 구간 90도를 넘지 않는 데까지 감(그 경유점에서 멈춤)."""
        v, k, start = self._via, 1, self.read()
        while k < len(v) and not _too_long([start] + [q + BIAS for _, q, _ in v[:k + 1]],
                                           [f for _, _, f in v[:k + 1]]):
            k += 1
        g, rest = v[:k], v[k:]
        self._via = []
        self.moves('+'.join(n for n, _, _ in g), *[q for _, q, _ in g], one=True, fast=[f for _, _, f in g])
        self._via = rest

    def push(self, name, q, joints=None):
        """작은 보정 이동 뒤 덜 간 관절을 다시 밂(고정 보정값 없이 읽은 값으로).

        [수정 2026-12-19] 사용자 OK. 서보가 1도 안쪽 명령을 무시하고 목표 0.7~0.8도 앞에서 멈춤:
        정한 관절(grasp.push_joints)이 push_tol 도 넘게 덜 갔으면 덜 간 만큼 목표 너머로 다시 명령하고
        다시 읽음(최대 push_tries 번, 명령은 목표에서 push_max 도까지).
        """
        goal = np.asarray(q, float) + BIAS
        js = [j - 1 for j in (joints or GR['push_joints'])]
        cmd = goal.copy()
        uj, ud = self.uni_joint(js)
        # [수정 2026-12-22] place_1 실물: 되물림(reenter)이 밀기 3번 중 2번을 써 J1 이 0.96° 덜 간 채 놓음(place_2 는 0.09°,
        # 놓인 자리 약 4 mm 차이). 되물림과 밀기를 따로 셈(각각 push_tries 번까지)
        tries, pushed, back = int(GR['push_tries']), 0, 0
        for i in range(2 * tries):
            short = goal - self.read()
            # [수정 2026-12-21] 사용자 OK(유격 시험): 한 방향 관절(grasp.uni)이 목표를 넘어 섰으면 너머로 더 밀지 않고
            # 목표 앞(uni.pre 도)까지 물렀다가 정한 방향으로 다시 들어감
            if uj is not None and -short[uj] * ud > GR['push_tol']:
                if back >= tries:
                    break
                back += 1
                cmd = self.reenter(name, goal, cmd, uj, ud, i)
                continue
            if np.all(np.abs(short[js]) <= GR['push_tol']) or pushed >= tries:
                break
            pushed += 1
            nxt = cmd.copy()
            nxt[js] += short[js]
            # [수정 2026-12-21] C0004 05_approach: J1 3.207·J6 3.588 덜 갔는데 J6 가 push_max(3) 를
            # 넘어 한 번도 밀지 않고 끝남. 건너뛰지 않고 목표에서 push_max 까지만 잘라 밂(한도는 그대로)
            nxt = np.clip(nxt, goal - GR['push_max'], goal + GR['push_max'])
            if np.allclose(nxt, cmd):
                break
            cmd = nxt
            self._send(cmd, M.SPEED_SLOW)
            self.settle(cmd)
            self.log(step='push', name=name, i=i, short=short[js], cmd=cmd[js])
        if uj is not None and -(goal - self.read())[uj] * ud > GR['push_tol']:
            self.reenter(name, goal, cmd, uj, ud, 'end')   # 마지막에도 넘어 섰으면 한 번 더(더 밀지 않음)
        short = (goal - self.read())[js]
        self.log(step='push_end', name=name, short=short)
        return short

    def uni_joint(self, js=None):
        """[수정 2026-12-21] 한 방향으로만 들어갈 관절(calib grasp.uni)의 (0부터 번호, 방향 ±1). 없으면 (None, 0)."""
        uni = GR.get('uni') or {}
        if not uni:
            return None, 0
        j = int(uni['joint']) - 1
        if js is not None and j not in js:
            return None, 0
        return j, (1 if float(uni['dir']) > 0 else -1)

    def reenter(self, name, goal, cmd, uj, ud, i):
        """[수정 2026-12-21] 사용자 OK(유격 시험 aa1f_backlash.md): J1 은 0.5° 명령을 무시하고 들어오는 방향에 따라
        목표 ±0.6° 에 섬(차이 1.2°). 목표 앞 uni.pre 도로 물렀다가 uni.dir 방향으로 목표에 다시 들어감. 새 명령값을 돌려줌."""
        pre = cmd.copy()
        pre[uj] = goal[uj] - ud * float(GR['uni']['pre'])
        self._send(pre, M.SPEED_SLOW)
        self.settle(pre)
        cmd = cmd.copy()
        cmd[uj] = goal[uj]
        self._send(cmd, M.SPEED_SLOW)
        self.settle(cmd)
        self.log(step='push_reenter', name=name, i=i, joint=uj + 1, read=self.read()[uj], goal=goal[uj])
        return cmd

    def actual_base(self, q):
        """[수정 2026-12-21] q 에서 push 관절(grasp.push_joints, J1·J6)만 지금 읽은 값으로 바꾼 모델 자세.

        근접 사진의 어긋남 e 는 팔이 실제로 선 자리에서 잰 값이라, 보정도 그 자리 기준이어야 함.
        J1(밑동 회전)·J6(손목 회전)은 잡기 높이를 바꾸지 않으므로 읽은 값의 높이 오차(12-18)와 무관.

        Args:
            q: 목표 모델 자세(BIAS 없음).

        Returns:
            np.ndarray: J1·J6 은 읽은 값(모델 값), 나머지는 q.
        """
        base = np.array(q, float).copy()
        js = [j - 1 for j in GR['push_joints']]
        base[js] = (self.read() - BIAS)[js]
        return base

    def raw(self, name, *qs, one=False, fast=1.0, speed=M.SPEED, miss_max=4.0):
        """명령값(팀 POSE_*, BIAS 포함)으로 이동."""
        self.moves(name, *[np.asarray(q, float) - BIAS for q in qs], one=one, fast=fast, speed=speed,
                   miss_max=miss_max)

    def grip(self, v, flush=True):
        """응답 없는 설정 명령을 보내고 값이 멈출 때까지 읽음. (멈춘 값, 움직였는지)."""
        if flush:
            self.flush()   # 잡기·놓기는 멈춘 자리에서
        self.check()
        t0 = time.monotonic()
        g0 = self.grip_value()
        self._grip_send(v)
        sends, last, g, started = 1, None, None, False
        while time.monotonic() - t0 < 3.0:
            self.pause(0.12)
            g = self.grip_value()
            if g is None:
                continue
            if abs(g - v) <= 2 or (g0 is not None and abs(g - g0) > 2):
                started = True
            if not started and time.monotonic() - t0 > 0.5 and sends == 1:
                self._grip_send(v)
                sends = 2
            if started and g == last:
                break
            last = g
        self.log(step='grip', v=v, read=g, started=started, sends=sends, sec=round(time.monotonic() - t0, 2))
        if not started:
            raise Stop(f'GRIPPER_NO_MOTION target={v} read={g}')
        return g

    def _grip_send(self, v):
        """그리퍼 설정 명령 한 번(응답을 기다리지 않음)."""
        b = self.r.b
        mc = getattr(b, 'mc', None)
        with self.r.lock:
            if mc is not None:
                from pymycobot.common import ProtocolCode
                mc._mesg(ProtocolCode.SET_GRIPPER_VALUE, v, 50, has_reply=True, _async=True)
            else:   # FakeBackend(PC 확인용)
                b.set_gripper_value(v, 50)

    # ---- [신규 2026-12-23] 들고 있는지, 실패했을 때 ----
    def grip_now(self):
        """그리퍼 값. 3번 못 읽으면 그 자리에 섬."""
        for _ in range(3):
            g = self.grip_value()
            if g is not None:
                return g
            self.pause(0.12)
        raise Stop('GRIPPER_UNREADABLE')

    def holding(self):
        """접시를 들고 있는지(기록과 그리퍼 값). 기록에는 있는데 손이 비었으면(사람이 받음) 기록을 지움.

        Raises:
            Stop: 기록이 없거나 깨졌는데 그리퍼가 무엇을 잡은 값일 때(사람이 확인).
        """
        rec, g = self.held.get(), self.grip_now()
        low = min(GR['carry_held'], GR['grip_blind']) if rec['data'].get('blind') else GR['carry_held']
        if not low <= g < GR['open_min']:
            if rec['holding']:
                self.log(step='held_gone', grip=g, was=rec['holding'], stage=rec['stage'])
                self.held.clear()
            return False
        if rec['holding'] != 'plate':
            raise Stop(f'{HOLDING} 기록 없이 그리퍼가 무엇을 잡고 있음(사람이 확인) grip={g}')
        return True

    def again(self, step, back):
        """빈손 단계를 하고, 안 되면 앞 자세로 물러나(back) 한 번 더(calib retry.pick)."""
        for n in range(int(REF['retry']['pick']) + 1):
            try:
                step()
                return
            except Stop as why:
                if (n == int(REF['retry']['pick']) or not str(why).startswith(AGAIN) or self.holding()):
                    raise
                self.log(step='again', why=str(why))
                self._via = []
                self.yaw, self.near_yaw, self.blind = 0.0, 0.0, False
                back()

    def stopped(self, why):
        """멈춘 이유대로 마무리하고 작업 결과를 돌려줌. 빈손이면 0 자세로, 접시를 들었거나 서야 하면 그 자리."""
        self._via = []
        if stay(why):
            keep = why != 'CANCELED' and self.held.get()['holding'] and HOLDING not in why
            return f'{why} | {HOLDING} 접시를 들고 있음' if keep else why
        try:
            if self.holding():
                return f'{HOLDING} 접시를 들고 있음: {why}'
            self.rest()
        except Stop as s2:
            self.log(step='stop', why=str(s2), after=why)
            return str(s2) if stay(s2) and str(s2).startswith(('CANCELED', 'ARM_OFFLINE')) else f'{why} | {s2}'
        return why

    # ---- 카메라 ----
    def snap(self, tag):
        self.flush()   # 사진은 멈춘 자리에서
        err = None
        for k in range(5):
            self.check()
            try:
                img = self.v.snap(*CAMERA)
                self.v.imwrite(STATE / 'last' / f'{tag}.png', img)
                return img
            except Exception as e:   # noqa: BLE001  송신기 재연결·USB 끊김은 다시 시도
                err = e
                self.pause(1.0 * k + 0.5)
        raise Stop(f'CAMERA_LOST {tag}: {err}')

    def cref(self, p):
        """지금 사진 px → 기준 사진 px(배경 맞춤의 역)."""
        if self.camw is None:
            return np.asarray(p, float)
        return self.camw[:, :2].T @ (np.asarray(p, float) - self.camw[:, 2])

    def cam_rot(self):
        return float(np.degrees(np.arctan2(self.camw[1, 0], self.camw[0, 0]))) if self.camw is not None else 0.0

    def look_full(self, tag):
        """접시 전체가 보일 때: 잡기 바로 위 대비 e(mm), 거리, 각도."""
        rows, got, ts = [], 0, time.monotonic()
        self.cam_lost = None
        while len(rows) < 3 and time.monotonic() - ts < 10:
            try:
                img = self.snap(f'{tag}_{got}')
            except Stop as why:
                if not str(why).startswith('CAMERA_LOST'):
                    raise
                # 카메라가 끊김: 이미 받은 사진으로. 하나도 없으면 같은 자세의 배경 맞춤 사진으로
                self.cam_lost = str(why)
                if rows or tag != 'obs' or self.reg_img is None:
                    break
                img, self.reg_img = self.reg_img, None
                self.log(step='camera_lost_use_reg_photo', tag=tag)
            got += 1
            d = self.v.detect_plate(img, open_left=False)
            if d:
                dk = self.v.rim_dark(img, d)
                # [수정 2026-12-23] 고정 밝기 65 대신 같은 사진의 접시 안쪽 흰색과 비교(검은 칠 판정 ink_mask 와 같은 0.55 배).
                # 12-23 08:51: 오른쪽 테두리가 빛에 반짝여 69~73 으로 읽혀 진짜 접시를 15번 거절(약 5 s)
                x0, y0, x1, y1 = d['box']
                white = float(np.percentile(self.v.cv2.cvtColor(img[y0:y1, x0:x1], self.v.cv2.COLOR_BGR2GRAY), 90))
                if not (dk['left'] is not None and dk['right'] is not None
                        and max(dk['left'], dk['right']) <= 0.55 * white):
                    self.log(step='not_plate', tag=tag, outside_gray=dk, white=round(white), box=d['box'])
                    d = None
            if d:
                rows.append((d['cx'], d['top_y'], d['width'], d['angle_deg']))
            elif got >= 5:
                break
            if self.cam_lost:
                break
        if not rows:
            self.log(step='look', tag=tag, status='none', got=got)
            return None
        m = np.median(np.array(rows), 0)
        m[:2] = self.cref(m[:2])
        m[3] -= self.cam_rot()
        s = m[2] / PR['width']
        tgt = FOE + (np.array([PR['cx'], PR['top_y']]) - FOE) * s
        e = np.linalg.solve(J0 * (m[2] / W0), m[:2] - tgt)
        dist = K / m[2]
        self.log(step='look', tag=tag, e=e, width=round(float(m[2]), 1), dist=round(float(dist), 1),
                 angle=round(float(m[3]), 2))
        return e, dist, float(m[3])

    def stable_look(self, tag, tries):
        """같은 값 두 장이면 그 값. 그 전에 카메라가 끊기면 이미 본 한 장으로(없으면 멈춤)."""
        prev = None
        for _ in range(tries):
            o = self.look_full(tag)
            if self.cam_lost:
                o = o if o is not None else prev
                if o is None:
                    raise Stop(self.cam_lost)
                self.log(step='camera_lost_use_last', tag=tag, why=self.cam_lost, e=o[0])
                return o
            if o is None:
                prev = None
                continue
            if prev is not None and np.linalg.norm(o[0] - prev[0]) < 1.0 and abs(o[1] - prev[1]) < 1.0:
                return o
            prev = o
        return None

    def plausible(self, e, tag):
        dev = float(np.linalg.norm(np.asarray(e) - REF['plaus']['center']))
        if dev > REF['plaus']['mm']:
            self.log(step='implausible', tag=tag, e=e, dev=round(dev, 1))
            return False
        return True

    def observe(self):
        """관측 자세에서 접시 위치. 안 보이면 base y 로 옮긴 obs2 에서 보고 obs 기준으로 환산."""
        o = self.stable_look('obs', 3)
        if o is not None and self.plausible(o[0], 'obs'):
            return o + ('obs',)
        p1 = FK(self.read())[:3, 3]
        q2 = _ik(FK(OBS)[:3, 3] + [0, REF['obs2']['dy'], 0], R0, OBS, 'OBS2')
        self.moves('to_obs2', q2)
        p2 = FK(self.read())[:3, 3]
        o = self.stable_look('obs2', 3)
        if o is None:
            raise Stop('PLATE_NOT_SEEN (obs, obs2)')
        e = o[0] - np.array(REF['obs2']['k']) * (p2 - p1)[:2]
        self.log(step='obs2_used', e_obs2=o[0], e_as_obs=e)
        if not self.plausible(e, 'obs2'):
            raise Stop('PLATE_NOT_FOUND (obs, obs2)')
        return e, o[1], o[2], 'obs2'

    def at(self, q, d):
        """FK(q)+d 를 관측 자세 도구 방향으로 IK. 너무 낮거나 추정에서 멀면 멈춤."""
        p = FK(q)[:3, 3] + np.asarray(d, float)
        if p[2] < self.floor:
            raise Stop(f'TOO_LOW {p[2]:.1f} < {self.floor:.1f}')
        if np.linalg.norm(p[:2] - self.gest[:2]) > 15:
            raise Stop('TOO_FAR_XY_FROM_ESTIMATE')
        return _ik(p, R0 if self.yaw == 0.0 else R0 @ _rz(self.yaw), q, 'GRASP')

    def turned(self, d):
        """[신규 2026-12-22] 돌린 집게(yaw 도)의 사진에서 잰 옆 어긋남 d(mm)를 밑동 좌표로. 도구 축은 아래를 봐 부호가 반대."""
        return _rz(-self.yaw)[:2, :2] @ np.asarray(d, float)

    def near_turn(self, d):
        """[신규 2026-12-22] 근접 사진에서 접시가 정답 사진보다 더 돌아간 각도(도, 사진 기준). 정답 각도가 없으면 0."""
        key = GR.get('key_ang')
        if not key:
            return 0.0
        top = np.degrees(np.arctan(np.polyval(np.polyder(d['top']), 420.0)))
        right = np.degrees(np.arctan(np.polyval(np.polyder(d['right']), 200.0)))
        # 정답 각도도 카메라가 달린 그대로 잰 값이라, 정답 사진 뒤에 카메라가 더 돌아간 만큼만 뺌(key_rot = 정답 때 배경 맞춤 각도).
        # 배경 맞춤 각도를 통째로 빼면 똑바른 접시도 1.3° 돌아간 것으로 나옴(place_2: 실제 0.1° 를 -1.2° 로 봄)
        moved = self.cam_rot() - GR['key_rot'] if 'key_rot' in GR else 0.0
        return float(((top - key[0]) - (right - key[1])) / 2 - moved)

    def look_above(self, tag, h):
        """잡기 높이 h mm 위 근접 사진: 기준 테두리를 확장 초점 기준으로 줄여 비교."""
        s = D_REF / (D_REF + h)
        yr = FOE[1] + (YR - FOE[1]) * s
        xt = FOE[0] + (XT - FOE[0]) * s
        ex = np.array([FOE[0] + (RX_REF - FOE[0]) * s, FOE[1] + (TOP_REF - FOE[1]) * s])
        rows, turn, got, ts = [], [], 0, time.monotonic()
        while len(rows) < N_CLOSE and time.monotonic() - ts < 10:
            img = self.snap(f'{tag}_{got}')
            got += 1
            d = self.v.detect_plate(img, open_left=True)
            if d:
                w = self.camw
                yn = (w @ [XT, yr, 1])[1] if w is not None else yr
                xn = (w @ [xt, TOP_REF, 1])[0] if w is not None else xt
                pr = self.cref([np.polyval(d['right'], yn), yn])
                pt = self.cref([xn, np.polyval(d['top'], xn)])
                rows.append((float(pr[0]), float(pt[1])))
                turn.append(self.near_turn(d))
            elif got >= N_CLOSE + 2:
                break
        if not rows:
            self.log(step='look', tag=tag, status='none')
            return None
        m = np.median(np.array(rows), 0)
        e = np.linalg.solve(JG * s, m - ex)
        self.near_yaw = float(np.median(turn))
        self.log(step='look', tag=tag, h=h, e=e, px=m, turn=round(self.near_yaw, 2))
        return e

    def cam_register(self):
        """배경 맞춤. 맞지 않으면 3초 쉬고 다시 찍음(최대 3장): 카메라가 USB 에서 끊겼다 다시 붙은
        직후에는 자동 노출이 덜 맞아 사진이 하얗게 나옴(2026-12-18 실물)."""
        ref = self.v.imread(arm_vision.data_file(ARM_ID, REF['reg_ref']))
        last_f = STATE / 'cam_reg_last.json'   # 지난번 맞춘 값에서 시작(빠름)
        try:
            init = np.array(json.loads(last_f.read_text())['w'], float)
        except (OSError, ValueError, KeyError):
            init = None
        rg = None
        for k in range(3):
            if k:
                self.log(step='cam_reg_retry', k=k, cc=rg and round(rg[0], 3))
                self.pause(3.0)
            img = self.snap('reg')
            d = self.v.detect_plate(img, open_left=False)
            rg = self.v.register(ref, img, d['box'] if d else None, init)
            if d and (rg is None or rg[0] < REF['plaus']['reg_cc_min']):
                # [수정 2026-12-23] 뒤에 접시가 하나 더 있으면 기준 사진과 달라 0.825 로 떨어짐(13:05) → 경사로 위쪽을 가리고
                # 한 번 더(0.908). 잡을 자리는 0.1 mm 차이
                x0, _, x1, y1 = d['box']
                r1, r2 = rg, self.v.register(ref, img, (x0, 0, x1, y1), init)
                if r2 is not None and (rg is None or r2[0] > rg[0]):
                    rg = r2
                if self.same_shift(r1, r2):
                    break
            if rg is not None and rg[0] >= REF['plaus']['reg_cc_min']:
                break
        else:
            raise Stop(f'CAM_REG_FAIL {rg and round(rg[0], 3)}')
        self.camw = rg[1]
        self.reg_img = img
        last_f.write_text(json.dumps(dict(w=np.asarray(rg[1]).tolist(), run=self.run)))
        self.log(step='cam_reg', cc=round(rg[0], 3), rot=round(self.cam_rot(), 2), shift=self.camw[:, 2])

    def same_shift(self, a, b):
        """[신규 2026-12-23] 가리는 곳을 달리한 두 배경 맞춤이 같은 자리를 가리키면 점수가 조금 낮아도 씀.

        14:08 실물: 뒤 접시와 거치대 옆 배경이 기준 사진과 달라 0.788·0.830 이었지만 두 결과는 0.7 px·0.03° 차이였고
        잡을 자리도 13:05 와 1 mm 차이. 하얗게 나온 사진처럼 점수가 아주 낮거나 두 결과가 다르면 예전처럼 멈춤.
        """
        lim = REF['plaus'].get('reg_same')
        if a is None or b is None or not lim or min(a[0], b[0]) < lim['cc_min'] or max(a[0], b[0]) < lim['cc_best']:
            return False
        mid = np.array([320.0, 240.0, 1.0])
        px = float(np.linalg.norm((a[1] - b[1]) @ mid))
        turn = abs(float(np.degrees(np.arctan2(a[1][1, 0], a[1][0, 0]) - np.arctan2(b[1][1, 0], b[1][0, 0]))))
        self.log(step='cam_reg_same', cc=[round(a[0], 3), round(b[0], 3)], px=round(px, 2), turn=round(turn, 2))
        return px <= lim['px'] and turn <= lim['deg']

    # ---- 트레이 ----
    def groove_look(self, tag, n=3, near=None):
        """좋은 사진 n 장의 중앙값. 화면 끝에 걸렸으면 한 장을 partial 로(다시 맞추기용).

        [수정 2026-12-21] 사용자: 쟁반에 홈 테두리가 둘이라 near(px)에 가장 가까운 테두리를 고름.
        같은 사진의 다른 테두리는 others 로 돌려줌(고른 홈이 한계 밖일 때 다른 홈으로 바꾸기용).
        """
        good, others = [], []

        def rest(img, g):
            # 고른 것과 60 px 넘게 떨어진 다른 테두리(같은 홈을 두 번 세지 않게)
            fn = getattr(self.v, 'grooves', None)
            out = []
            for o in (fn(img) if fn else []):
                if np.hypot(o['c'][0] - g['c'][0], o['c'][1] - g['c'][1]) > 60 and (o['ok'] or o['area'] > 3000):
                    out.append(dict(c=o['c'], ang=o['ang'], side=float(np.mean(o['wh'])), n=1,
                                    **({} if o['ok'] else {'partial': True})))
            return out

        for i in range(n):
            img = self.snap(f'{tag}_{i}')
            g = self.v.groove(img, near=near)
            if g and g['ok']:
                good.append(g)
                others = rest(img, g)
        if good:
            g = dict(c=np.median([x['c'] for x in good], 0).round(2).tolist(),
                     ang=round(float(np.median([x['ang'] for x in good])), 2),
                     side=round(float(np.median([np.mean(x['wh']) for x in good])), 1), n=len(good))
        else:
            img = self.snap(f'{tag}_partial')
            r = self.v.groove(img, near=near)
            g = (dict(c=r['c'], ang=r['ang'], side=float(np.mean(r['wh'])), n=0, partial=True)
                 if r and r['area'] > 3000 else None)
            others = rest(img, r) if g else []
        if g is not None:
            g['others'] = others
        self.log(step='groove', tag=tag, g=g)
        return g

    def wait_groove(self, tag):
        """[수정 2026-12-19] 사용자 결정(통합): 대기(관측) 자세 POSE_TRAY_OBS 에서 쟁반 파란 홈을 보며 기다리다가, 홈이 wait_still_s 동안
        제자리(중심 wait_px 픽셀·각도 wait_deg 안)에 있으면 진행. AMR 이 아직 없거나 움직이는 중이면 계속 기다리고,
        wait_max_s 를 넘으면 GROOVE_WAIT_TIMEOUT. 화면 끝에 걸린 홈(partial)도 멈춰 있으면 진행(다음 단계가 다시 맞춤)."""
        t0 = time.monotonic()
        hist = []   # (시각, 중심, 각도)
        n = 0
        while True:
            now = time.monotonic()
            if now - t0 > TR['wait_max_s']:
                self.log(step='groove_wait', tag=tag, ok=False, sec=round(now - t0, 1), snaps=n)
                raise Stop(f"GROOVE_WAIT_TIMEOUT {TR['wait_max_s']:.0f}s")
            # [수정 2026-12-21] 홈 테두리가 둘이라 앞 사진과 같은 테두리를 따라감(크기로 고르면 둘 사이를 오갈 수 있음)
            img = self.snap(f'{tag}_wait')
            g = self.v.groove(img, near=hist[-1][1] if hist else None)
            n += 1
            now = time.monotonic()
            if not g or not (g['ok'] or g['area'] > 3000):
                hist = []
                self.pause(0.3)
                continue
            c, a = np.asarray(g['c'], float), float(g['ang'])
            # 지금 값에서 벗어난 앞 기록은 버림(움직이는 중)
            hist = [h for h in hist if np.max(np.abs(h[1] - c)) <= TR['wait_px'] and abs(h[2] - a) <= TR['wait_deg']]
            hist.append((now, c, a))
            if now - hist[0][0] >= TR['wait_still_s']:
                self.log(step='groove_wait', tag=tag, ok=True, sec=round(now - t0, 1), snaps=n, c=c, ang=a)
                if TR.get('far'):
                    self.obs0 = dict(img=img, gs=[x for x in self.v.grooves(img) if whole(x)], q=self.read() - BIAS)
                return

    def center_tray(self):
        """[신규 2026-12-23] 홈이 사진 끝에 가까우면 그만큼만 카메라를 옮겨 다시 찍음(쟁반이 매번 조금 다르게 섬, 14:52 실물).

        자세를 새로 정해 두지 않고, 지금 사진에서 모자란 px 를 관절의 가장 작은 움직임으로 바꿈(view_max_deg 까지).
        못 옮기면 있던 사진 그대로 감(뒤 단계가 홈 수·자리를 검사).
        """
        self.view = None
        f, o = TR['far'], self.obs0
        if not o or 'view_px' not in f:
            return
        base, h, w = np.asarray(M.POSE_TRAY_OBS, float), *o['img'].shape[:2]
        cmd = base.copy()
        for k in range(3):
            gs = [g for g in self.v.grooves(o['img']) if g['area'] > 3000]
            if not gs:
                return
            gs = gs + self.neighbour(o['q'], gs)
            b = np.array([g['box'] for g in gs], float)
            low, high = b[:, :2].min(0), (b[:, :2] + b[:, 2:]).max(0)
            m = float(f['view_px'])
            need = np.maximum(m - low, 0) - np.maximum(high - (np.array([w, h]) - m), 0)     # 사진에서 홈이 옮겨 갈 px
            if np.max(np.abs(need)) < 5:
                return
            pts = [far_xy(o['q'], g['c']) for g in gs]
            see = lambda q: np.concatenate([far_px(q, p) for p in pts])
            goal, q = see(o['q']) + np.tile(need, len(pts)), o['q'].copy()
            for _ in range(5):
                jac = np.array([see(q + e) - see(q - e) for e in np.eye(6) * 0.5]).T
                q = q + jac.T @ np.linalg.solve(jac @ jac.T + 25.0 * np.eye(len(goal)), goal - see(q))
            cmd = cmd + q - o['q']
            if np.max(np.abs(cmd - base)) > f['view_max_deg']:
                self.log(step='tray_view', ok=False, need=need, dq=cmd - base)
                return
            self.raw('tray_view', cmd, one=True, fast=M.FAST)
            self.pause(0.8 * M.PAUSE)
            img = self.snap('tray_view')
            o = self.obs0 = dict(img=img, gs=[x for x in self.v.grooves(img) if whole(x)], q=self.read() - BIAS)
            self.view = cmd.copy()
            self.log(step='tray_view', ok=True, n=k + 1, need=need, dq=cmd - base, seen=len(o['gs']))

    def neighbour(self, q, gs):
        """[신규 2026-12-23] 홈이 하나만 보이면 옆 홈 자리(접시가 놓였을 곳)도 사진에 넣을 대상으로 돌려줌.

        한 번에 한 개씩 옮기면 둘째 LOAD 는 옆 접시를 봐야 어느 홈인지 앎. 14:55·15:02 실물 사진은 왼쪽 접시가 끝에 잘렸음.
        """
        if not self.side or len(gs) != 1:
            return []
        g, way = gs[0], 1.0 if self.side == 'left' else -1.0      # 보이는 홈이 놓을 홈이면 옆 홈은 반대쪽
        c = far_px(q, far_xy(q, g['c']) + way * np.array(TR['slot_gap'], float))
        move = c - np.asarray(g['c'], float)
        return [dict(c=c.tolist(), box=[g['box'][0] + move[0], g['box'][1] + move[1], *g['box'][2:]])]

    def groove_dxy(self, g, d_g):
        """홈 위치 → 놓는 자세의 base xy 이동(거치대 접시와 같은 관계가 되는 곳 기준)."""
        tgt = FOE + (C_P - FOE) * (D_P / d_g)
        jm = J0 * (K / d_g) / W0
        e = np.linalg.solve(jm, self.cref(g['c']) - tgt)
        return RZ90[:2, :2] @ (-e), tgt, jm, e

    def seen_shift(self, qo, d):
        """[수정 2026-12-19] 관측 자세에서 서보가 덜 가(1~2.5°) 카메라가 모델과 다른 곳을 봄 → 읽은 관절과 명령 자세로
        각각 손목 축 d mm 앞 점을 구해 그 차이(base xy mm). 홈 위치 계산에 더함(12-19 run6~8: 홈 위치 흔들림 3~6 mm → 1.5 mm)."""
        q = self.read() - BIAS
        p1, p0 = FK(q), FK(np.asarray(qo, float))
        return ((p1[:3, 3] + p1[:3, 2] * d) - (p0[:3, 3] + p0[:3, 2] * d))[:2]

    def other_groove(self, g0, acc, qo):
        """[신규 2026-12-21] 고른 홈이 한계(max_mm) 밖일 때: 같은 사진의 다른 홈 중 한계 안이고 가장 가까운 것.

        Returns:
            tuple | None: (홈, 깊이 mm, 이번 이동 dxy) 또는 없으면 None.
        """
        best = None
        for g in g0.get('others', []):
            d_g = 150.0 if g.get('partial') else TR['fx'] * TR['groove_mm'] / g['side']
            dxy = self.groove_dxy(g, d_g)[0] + self.seen_shift(qo, d_g)
            size = float(np.linalg.norm(acc + dxy))
            if size <= TR['max_mm'] and (best is None or size < best[0]):
                best = (size, dict(g, others=[]), d_g, dxy)
        return None if best is None else best[1:]

    def random_groove(self, g0, d_g, dxy, acc, qo):
        """[신규 2026-12-22] 이 사진의 홈 중 놓을 수 있는(한계·각도 안, 놓는 자세가 나오는) 것에서 무작위로 하나.

        Returns:
            tuple | None: (홈, 깊이 mm, 이번 이동 dxy) 또는 놓을 수 있는 홈이 없으면 None(그 뒤는 예전 순서대로).
        """
        cand = [(dict(g0, others=[]), d_g, dxy)]
        for g in g0.get('others', []):
            d = 150.0 if g.get('partial') else TR['fx'] * TR['groove_mm'] / g['side']
            cand.append((dict(g, others=[]), d, self.groove_dxy(g, d)[0] + self.seen_shift(qo, d)))
        ok = []
        for g, d, m in cand:
            dyaw = g['ang'] - TR['ang_p']
            if np.linalg.norm(acc + m) > TR['max_mm'] or abs(dyaw) > TR['max_yaw']:
                continue
            try:
                place_qs(acc + m, dyaw, float(TR['z_rel']))
            except Stop:
                continue
            ok.append((g, d, m))
        if not ok:
            return None
        k = self.choose([acc + m for _, _, m in ok])
        self.log(step='groove_random', seen=len(cand), can=[c[0]['c'] for c in ok], pick=ok[k][0]['c'])
        return ok[k]

    def choose(self, dxys):
        """놓을 수 있는 홈들(놓기 기준에서 base xy mm) 중 고른 번호. 무작위."""
        return random.randrange(len(dxys))

    def far_groove(self):
        """[신규 2026-12-22] 관측 자세 사진에 다 보이는 홈들의 위치를 계산해 놓을 수 있는 것 중 하나를 고름.

        쟁반 위 사진(po0)에는 홈이 하나만 보일 때가 있어(place_2) 두 홈이 다 보이는 관측 자세에서 고른다.

        Returns:
            np.ndarray | None: 고른 홈의 dxy(놓기 기준에서 base xy mm). 카메라 자리값(calib tray.far)이나 홈이 없으면 None.
        """
        if not self.obs0 or not self.obs0['gs']:
            if self.side:
                raise Stop(f'TRAY_NOT_READY {self.side} free=0')
            return None
        ok = []
        gs = [self.slot_groove()] if self.side else self.obs0['gs']
        for g in gs:
            xy = far_xy(self.obs0['q'], g['c'])
            if np.linalg.norm(xy) > TR['max_mm']:
                continue
            try:
                place_qs(xy, 0.0, float(TR['z_rel']))
            except Stop:
                continue
            ok.append((g, xy))
        if self.side and not ok:
            raise Stop(f'TRAY_NOT_READY {self.side} reach=0')
        if not ok:
            return None
        k = 0 if self.side else self.choose([xy for _, xy in ok])
        self.obs0['pick'], self.obs0['xy'] = ok[k]
        self.log(step='groove_far', seen=len(self.obs0['gs']), can=[xy for _, xy in ok], pick=ok[k][1])
        return ok[k][1].copy()

    def slot_groove(self):
        """[신규 2026-12-23] 결정 12: 관측 사진에서 정해진 홈(side)을 고름. 접시가 놓인 홈은 뺌.

        빈 홈이 둘이면 왼쪽·오른쪽을 바로 알고, 하나뿐이면 옆 홈 자리(slot_gap)에 놓인 접시로 어느 쪽인지 정함.

        Raises:
            Stop: 그 홈이 차 있거나(TRAY_NOT_READY) 어느 홈인지 모를 때(TRAY_SLOT_UNCLEAR).
        """
        o, f, gap, near = self.obs0, TR['far'], np.array(TR['slot_gap'], float), TR['far']['near_mm']
        plates = [np.mean([far_ray(o['q'], px, f['z'] + f['rim_h'])[:2] for px in quad], 0) - P16_XYZ[:2] - np.array(f['c'])
                  for quad in self.v.plate_quads(o['img'])]
        on = lambda xy: any(np.linalg.norm(p - xy) <= near for p in plates)
        free = [(far_xy(o['q'], g['c']), g) for g in o['gs']]
        free = sorted([x for x in free if not on(x[0])], key=lambda x: float(x[0] @ gap))
        if len(free) > 1:
            return free[0 if self.side == 'left' else -1][1]
        if not free:
            raise Stop(f'TRAY_NOT_READY {self.side} free=0')
        xy, g = free[0]
        is_left, is_right = on(xy + gap), on(xy - gap)
        if is_left == is_right:
            raise Stop(f'TRAY_SLOT_UNCLEAR {self.side} free=1')
        if is_left != (self.side == 'left'):
            raise Stop(f'TRAY_NOT_READY {self.side}: 이미 접시가 있음')
        return g

    def goto_po(self, qo, it):
        self.via(f'po{it}_pre', qo + np.full(6, -4.0), fast=M.FAST)   # [수정 2026-12-19] 앞 자세에서 멈추지 않고 같은 방향으로 들어감
        self.moves(f'po{it}', qo, one=True, fast=M.FAST)
        self.pause(0.8 * M.PAUSE)

    def tray_plan(self):
        """빈손으로 홈을 보고 놓을 자세를 계산(cycle.tray_plan)."""
        last_f = STATE / 'tray_last.json'
        # 지난번 찾은 홈 위치에서 보기 시작(홈이 화면 안에 들어오게). 기록이 없으면 보정값의 시작 위치
        # [수정 2026-12-22] 관측 사진에서 홈을 골랐으면 그 홈 바로 위에서 시작(한 번 고르면 바꾸지 않음)
        far = self.far_groove()
        acc = far if far is not None else np.array(
            json.loads(last_f.read_text())['dxy'] if last_f.exists() else TR['start_dxy'], float)
        qo, g0, tc = None, None, None
        for it in range(TR['iters']):
            tc = place_T(acc)
            qo = _ikT(tc @ TREL, TR['po_seed'] if qo is None else qo, 'PLACE_OBS')
            self.goto_po(qo, it)
            # [수정 2026-12-21] 사용자: 쟁반의 두 홈 중 하나만 골라 놓음. 화면의 놓기 기준 px(C_P)에 가까운 홈
            g0 = self.groove_look(f'po{it}', near=C_P)
            if not g0:
                raise Stop('NO_GROOVE_AT_PLACE_OBS')
            d_g = 150.0 if g0.get('partial') else TR['fx'] * TR['groove_mm'] / g0['side']
            seen = self.seen_shift(qo, d_g)
            dxy = self.groove_dxy(g0, d_g)[0] + seen
            # [수정 2026-12-22] 사용자: 접시는 하나씩만 옮기므로 놓을 수 있는 홈이 둘이면 그중 무작위로 고름.
            #    첫 사진에서 한 번만 고름(그 홈이 화면 가운데로 오게 다시 맞추면 다음부터는 그 홈이 가장 가까움)
            if it == 0 and far is None:
                pick = self.random_groove(g0, d_g, dxy, acc, qo)
                if pick is not None:
                    g0, d_g, dxy = pick
                    seen = self.seen_shift(qo, d_g)
            if far is None and np.linalg.norm(acc + dxy) > TR['max_mm']:
                alt = self.other_groove(g0, acc, qo)
                if alt is not None:
                    self.log(step='groove_switch', it=it, was=g0['c'], was_dxy=acc + dxy, to=alt[0]['c'],
                             to_dxy=acc + alt[2])
                    g0, d_g, dxy = alt
                    seen = self.seen_shift(qo, d_g)
            if not g0.get('partial') and (np.linalg.norm(dxy) < TR['recentre_mm'] or it == TR['iters'] - 1):
                break
            if it == TR['iters'] - 1:
                raise Stop('GROOVE_ONLY_PARTIAL')
            acc = acc + dxy
            self.log(step='recentre', it=it, dxy=dxy, acc=acc)
            if np.linalg.norm(acc) > TR['max_mm']:
                raise Stop(f'GROOVE_TOO_FAR {np.round(acc, 1).tolist()}')
        d_g = TR['fx'] * TR['groove_mm'] / g0['side']
        if not 90 < d_g < 220:
            raise Stop(f'GROOVE_DEPTH_ODD {d_g:.1f}')
        dxy, tgt, jm, e = self.groove_dxy(g0, d_g)
        dxy = acc + dxy + seen
        dyaw = g0['ang'] - TR['ang_p']
        z_rel = float(TR['z_rel'])
        self.log(step='tray_plan', d_g=round(d_g, 1), c=g0['c'], tgt=tgt, e=e, dxy=dxy, seen=seen,
                 dyaw=round(dyaw, 2), z_rel=z_rel)
        if np.linalg.norm(dxy) > TR['max_mm']:
            raise Stop(f'GROOVE_TOO_FAR {np.round(dxy, 1).tolist()}')
        if abs(dyaw) > TR['max_yaw']:
            raise Stop(f'GROOVE_ROTATED {dyaw:.1f}')
        pq = place_qs(dxy, dyaw, z_rel)
        last_f.write_text(json.dumps(dict(dxy=dxy.tolist(), dyaw=dyaw, run=self.run)))
        if self.side:      # [추가 2026-12-23] 접시를 든 채 이 홈을 다시 볼 때 씀(카메라 자리로 계산한 값과의 차이)
            fixes = self.tray_fix()
            fixes[self.side] = (dxy - far_xy(self.read() - BIAS, g0['c'])).tolist()
            (STATE / 'tray_fix.json').write_text(json.dumps(fixes))
        return dict(qo=qo, **pq, dxy=dxy, dyaw=dyaw, z_rel=z_rel, c_g=np.array(g0['c']), d_g=d_g, J=jm, g0=g0, acc=acc)

    def tray_fix(self):
        """홈마다 '쟁반 위에서 잰 자리 - 카메라 자리로 계산한 자리'(mm). 없으면 빈 표."""
        try:
            return dict(json.loads((STATE / 'tray_fix.json').read_text()))
        except (OSError, ValueError):
            return {}

    def goto_tray_obs(self, tag='tray_obs'):
        """초기(기본) 자세: 늘 같은 방향에서 들어가고(각 관절 -4도 앞에서 짧게) 그리퍼를 엶.

        [수정 2026-12-18] 사용자: 초기 자세는 그리퍼 열기까지(도착한 뒤 엶).
        """
        # [수정 2026-12-19] 사용자: 거치대 쪽에서 초기 자세로 바로 가면 벽을 쳐 카메라가 틀어짐 → 거치대 쪽(J1 이
        # 쟁반 쪽 경유 POSE_24 보다 거치대 쪽 경유 POSE_11 에 가까움)이면 옮길 때 온 길을 거꾸로(POSE_11 → POSE_24)
        q = self.unfold()       # [추가 2026-12-24] 접은 자세(주행)에서 오면 먼저 똑바로 세움
        j1 = q[0]
        tgt = np.asarray(M.POSE_TRAY_OBS, float)
        if abs(q[1]) < 20 and abs(q[2]) < 20:
            # [수정 2026-12-19] 사용자: 밀기 구간에 0 자세에서 대기 자세로 감(aa85 가 거치대에서 접시 미는 중) →
            # 똑바로 선 채 J1·J6 만 대기 자세 쪽으로 돌린 뒤 내려감(거치대 쪽 경유점 POSE_11 로 가지 않음)
            turn = q.copy()
            turn[0], turn[5] = tgt[0], tgt[5]
            self.via(tag + '_turn', turn - BIAS, fast=M.FAST)
        elif abs(j1 - M.POSE_11[0]) < abs(j1 - M.POSE_24[0]):
            self.via(tag + '_back11', np.asarray(M.POSE_11, float) - BIAS, fast=M.FAST)
            self.via(tag + '_back24', np.asarray(M.POSE_24, float) - BIAS, fast=M.FAST)
        pre = np.array(REF['tray_obs']['pre'], float)
        self.via(tag + '_pre', np.asarray(M.POSE_TRAY_OBS) + pre - BIAS, fast=M.FAST)   # [수정 2026-12-19] 멈추지 않고 같은 방향으로
        self.raw(tag, M.POSE_TRAY_OBS, one=True, fast=M.FAST)
        self.grip(M.TRAY_OBS_GRIP)
        self.pause(0.8 * M.PAUSE)

    def folded(self, q) -> bool:
        """[추가 2026-12-24] q 가 접은 자세이거나 접고 펴는 길(POSE_STAND ↔ POSE_FOLD) 위인지."""
        return seg_off(q, M.POSE_STAND, M.POSE_FOLD) <= M.ENTRY_TOL

    def unfold(self):
        """[추가 2026-12-24] 접혀 있으면 접은 길을 거꾸로 가 똑바로 세움. 읽은 관절값을 돌려줌."""
        q = self.read()
        if self.folded(q) and float(np.max(np.abs(q))) > M.REST_TOL:
            self.raw('unfold', M.POSE_STAND, one=True)
            q = self.read()
        return q

    def fold(self, fold=True):
        """[추가 2026-12-24] MOTION_FOLD: 팔을 세우고(rest_route) 그리퍼를 닫은 뒤 접음. 이미 접혀 있으면 움직이지 않음.

        fold=False(MOTION_STAND): 똑바로 세운 0도(POSE_STAND)까지만.

        [수정 2026-12-24] 사용자: 예전 serving_arm_driver 처럼 그리퍼 값으로 거절하지 않음(반쯤 열린 64 를
        접시로 잘못 보고 거절해 AMR 이 출발하지 못함). 덜 가면 그 자리에 섬.
        그리퍼는 팀이 실물로 확인한 대로 완전히 닫고 접음(serving_arm.yaml rest_gripper).
        """
        goal = np.asarray(M.POSE_FOLD if fold else M.POSE_STAND, float)
        if float(np.max(np.abs(self.read() - goal))) <= M.REST_TOL:
            return
        tries, self.move_tries = self.move_tries, 0
        try:
            q = self.read()
            if not self.folded(q):
                for name, qc in [*self.fold_route(q), ('fold_stand', M.POSE_STAND)]:
                    self.raw(name, qc, one=True, fast=0.7 * (1.0 if name.startswith('rest_lift') else M.FAST))
            if not fold:
                self.unfold()
                return
            self.flush()
            self._grip_send(M.FOLD_GRIP)
            self.pause(0.8)
            self.raw('fold', M.POSE_FOLD, one=True)
        finally:
            self.move_tries = tries
        self.log(step='fold', q=self.read())

    def fold_route(self, q):
        """[추가 2026-12-24] 접으려고 똑바로 세우기까지의 [(이름, 명령값)].

        [수정 2026-12-24] 사용자: 예전 serving_arm_driver 처럼 어느 자세에서든 접음. 아는 길(rest_route)이
        아니면 높이로 거절하지 않고 제자리에서 J2~J4 를 폄.
        """
        try:
            return self.rest_route(q)[:-1]
        except Stop as why:
            if not str(why).startswith('REST_START_UNKNOWN'):
                raise
            self.log(step='fold_route', q=q, why=str(why))
            return [('fold_up', np.array([q[0], 0.0, 0.0, 0.0, q[4], q[5]]))]

    def rest_route(self, q):
        """[수정 2026-12-21] 지금 자세(명령값 q)에서 0 자세(POSE_REST)로 가는 경유점 [(이름, 명령값)].

        오늘 실물로 쓴 길만 씀: 똑바로 서거나 대기 자세·POSE_24·POSE_11 근처면 제자리에서 J2~J4 를 펴 세운 뒤
        선 채로 J1·J5·J6 을 0 으로. 거치대 위(관측 POSE_OBS, 잡기 근처 abort_up 등)면 수직으로 lift_h 까지
        들어 올리거나 POSE_OBS 에서 POSE_11 로 간 뒤 같은 방법. 어느 것도 아니면 REST_START_UNKNOWN.
        """
        q = np.asarray(q, float)
        near = lambda p: float(np.max(np.abs(q - np.asarray(p, float)))) <= M.ENTRY_TOL
        pre = []
        upright = abs(q[1]) < 20 and abs(q[2]) < 20
        holder = abs(q[0] - M.POSE_11[0]) < abs(q[0] - M.POSE_24[0])
        # [수정 2026-12-23] 덜 가서 두 자세 사이에 선 때도 그 길 위면 이어 감
        between = lambda a, b: seg_off(q, a, b) <= M.ENTRY_TOL
        if upright or near(M.POSE_TRAY_OBS) or near(np.asarray(M.POSE_TRAY_OBS) + REF['tray_obs']['pre']) \
                or between(M.POSE_24, M.POSE_11):
            pass
        elif self.over_tray(q):       # 쟁반 위(홈 보기·놓기·대기 자리): 똑바로 올린 뒤 온 길(POSE_24)로
            pre = [(n, c) for n, c in self.tray_lifts(q)] + [('rest_p24', np.asarray(M.POSE_24, float))]
        elif holder and (between(M.POSE_OBS, M.POSE_OBS1) or between(M.POSE_OBS, M.POSE_11)):
            pre = [('rest_p11', np.asarray(M.POSE_11, float))]
        elif holder:
            pre = self.holder_lifts(q, GR['lift_h'])
            pre.append(('rest_p11', np.asarray(M.POSE_11, float)))
        else:
            raise Stop(f'REST_START_UNKNOWN {np.round(q, 1).tolist()}')
        last = pre[-1][1] if pre else q
        up = np.array([last[0], 0.0, 0.0, 0.0, last[4], last[5]])
        return pre + [('rest_up', up), ('rest', np.asarray(M.POSE_REST, float))]

    def holder_lifts(self, q, h_top, name='rest_lift'):
        """거치대 접시 자리 위에서 잡기 높이 h_top mm 위까지 30 mm 씩 똑바로 올리는 [(이름, 명령값)]."""
        qm = q - BIAS
        t = FK(qm)
        ang = np.degrees(np.arccos(np.clip(np.dot(t[:3, 2], R0[:, 2]), -1, 1)))
        # [수정 2026-12-23] 뒤 접시 자리(grasp.rear.at)도 거치대 위로 봄
        rear = GZ0[:2] + np.array(GR['rear']['at'], float)
        back = np.linalg.norm(t[:2, 3] - rear) < np.linalg.norm(t[:2, 3] - GZ0[:2])
        if np.linalg.norm(t[:2, 3] - (rear if back else GZ0[:2])) > 40 or ang > 10:
            raise Stop(f'REST_START_UNKNOWN {np.round(q, 1).tolist()}')
        return self._lifts(t, qm, GZ0[2] + h_top, t[:3, :3] if back else R0, name)   # 뒤 접시: 돌린 채로 올림

    def _lifts(self, t, seed, top, rot, name):
        """플랜지 자세 t 에서 높이 top 까지 30 mm 씩 똑바로 올리는 [(이름, 명령값)]."""
        out = []
        for h in range(30, int(max(0.0, top - t[2, 3])) + 30, 30):
            z = min(t[2, 3] + h, top)
            seed = _ik([t[0, 3], t[1, 3], z], rot, seed, 'REST_LIFT')
            out.append((f'{name}{h}', seed + BIAS))
            if z >= top:
                break
        return out

    def over_tray(self, q):
        """[신규 2026-12-23] 명령값 q 가 쟁반 위에서 집게를 아래로 둔 자세인지(홈 보기·놓기·POSE_24)."""
        t = FK(np.asarray(q, float) - BIAS)
        level = np.degrees(np.arccos(np.clip(np.dot(t[:3, 2], place_T()[:3, 2]), -1, 1)))
        return bool(level <= 10 and np.linalg.norm(t[:2, 3] - P16_XYZ[:2]) <= TR['max_mm'] + TR['far']['near_mm']
                    and t[2, 3] >= TR['z_rel'] - TR['pre_h'][-1])

    def tray_lifts(self, q):
        """쟁반 위에서 놓기 전 높이(pre_h)까지 똑바로 올리는 [(이름, 명령값)]. 이미 그 위면 빈 목록."""
        qm = np.asarray(q, float) - BIAS
        t = FK(qm)
        return self._lifts(t, qm, TR['z_rel'] + TR['pre_h'][0], t[:3, :3], 'rest_lift')

    def back_from_holder(self):
        """[신규 2026-12-23] 다시 잡기 전: 접시 위에서 똑바로 올라감(그다음 grasp_first 가 거치대 자세 2 로)."""
        q = self.read()
        if min(seg_off(q, a, b) for a, b in ((M.POSE_OBS, M.POSE_OBS1), (M.POSE_11, M.POSE_OBS))) > M.ENTRY_TOL:
            for name, qc in self.holder_lifts(q, GR['swing_h'], 'back_lift'):
                self.raw(name, qc, one=True)
        if self.grip_now() < GR['open_min']:
            self.grip(100)

    def rest(self):
        """[수정 2026-12-21] MOTION_REST: 0 자세로 가서 그리퍼를 엶. 이미 REST_TOL 안이면 움직이지 않음."""
        # [수정 2026-12-23] 접시를 든 채 가지 않음(기록도 봄). 가는 길에 덜 가면 다시 하지 않고 그 자리(결정 1)
        try:
            hold = self.holding()
        except Stop as why:
            if not str(why).startswith(HOLDING):
                raise
            hold = True
        if hold:
            raise Stop(f'REST_HOLDING_PLATE grip={self.grip_value()}')
        tries, self.move_tries = self.move_tries, 0
        try:
            self._rest()
        finally:
            self.move_tries = tries

    def _rest(self):
        g, q = self.grip_value(), self.read()
        if float(np.max(np.abs(q - np.asarray(M.POSE_REST, float)))) > M.REST_TOL:
            q = self.unfold()   # [추가 2026-12-24]
            for name, qc in self.rest_route(q):
                self.raw(name, qc, one=True, fast=0.7 * (1.0 if name.startswith('rest_lift') else M.FAST))
            self.flush()
        if g is None or g < GR['open_min']:
            self.grip(M.TRAY_OBS_GRIP)
        self.log(step='rest', q=self.read())

    # ---- 단계: aa1f_motions.transfer_plate 가 이 순서로 부름 ----
    def find_groove(self, side=None):
        """00 빈손으로 쟁반의 파란 홈을 찾아 놓을 자세를 계산. side: 놓을 홈('left'·'right'), None 이면 예전처럼."""
        self.side = side
        if side and not TR.get('far'):
            raise Stop('TWO_NEEDS_TRAY_FAR')
        # [수정 2026-12-19] 사용자: 대기(관측) 자세에서 AMR·쟁반 전체를 보며 홈이 2초 멈출 때까지 기다림
        self.fb('groove_wait', 0.01)
        self.wait_groove('tray_obs')
        self.center_tray()
        self.fb('tray_plan', 0.02)
        self.pl = self.tray_plan()
        self.fb('to_holder', 0.15)

    def moveJ(self, q, carry=False):
        """고정 자세로 부드럽게 이동(접시를 들고 있으면 carry=True: CARRY 배수). 기록 이름은 POSE 이름."""
        name = next((k for k, v in vars(M).items() if k.startswith('POSE_') and v == list(q)), 'moveJ')
        # [수정 2026-12-19] 경유 자세: 멈추지 않고 다음 이동과 이어서 지나감
        self.via(name, np.asarray(q, float) - BIAS, fast=M.CARRY_FAST if carry else M.FAST)

    def gripper_open(self):
        """그리퍼 열기(100, 값이 멈출 때까지 읽음). [수정 2026-12-19] 경유 이동을 세우지 않음(빈손: 초기 자세에서 이미 열림)."""
        self.grip(100, flush=False)

    def grasp_by_camera(self):
        """04~07 자세 23 대신: POSE_OBS 에서 카메라로 접시를 찾아 잡고 30 mm 들기."""
        # [수정 2026-12-23] 사용자: 접시를 보러 가는 도착 기준을 4° → 8° 로 낮춤. 빈손이고, 덜 간 만큼은 배경
        # 맞춤(cam_register)이 고치며 맞지 않으면 CAM_REG_FAIL 로 멈춤. 접시를 든 이동은 4° 그대로
        self.raw('04_obs', M.POSE_OBS, one=True, fast=M.FAST, miss_max=OBS_MISS_MAX)
        self.fb('observe', 0.3)
        self.cam_register()
        e_obs, d_obs, ang, where = self.observe()
        self.aim(e_obs, d_obs, ang)
        self.grasp_aimed(de=e_obs - OBS_E, dz=d_obs - D_LAST, ang=ang, where=where)

    def aim(self, e_obs, d_obs, ang):
        """거치대 자세 2 에서 잰 접시 → 집게 각도 yaw 와 잡을 자리 gest."""
        # [수정 2026-12-22] 사용자: 접시가 틀어져 있어도 계산해서 맞춤. 집게를 접시 각도만큼 돌려 잡음(yaw_max 도까지).
        # 전에는 각도를 재기만 하고 그대로 잡아, 닫힐 때 접시가 돌아감(pick_2 영상). yaw_max 가 없으면 예전과 같음
        lean = ang - REF['plaus']['angle_ref']
        if abs(lean) > max(REF['plaus']['angle_tol'], GR.get('yaw_max', 0.0)):
            raise Stop(f'PLATE_ROTATED {ang:.1f}')
        self.yaw = float(lean) if GR.get('yaw_max') else 0.0
        dz = d_obs - D_LAST
        de = e_obs - OBS_E
        if not -5 < dz < 35:
            raise Stop(f'HEIGHT_OUT_OF_RANGE {dz:.1f}')
        self.gest = np.array([GZ0[0] - de[0] + OFF[0], GZ0[1] - de[1] + GR['y_bias'] + OFF[1], GZ0[2] - dz])
        self.floor = self.gest[2] - 4

    def front_xy(self):
        """원래 옮기던 자리의 접시를 잡는 자리(base xy mm, calib plaus.center)."""
        d = np.array(REF['plaus']['center']) - OBS_E
        return np.array([GZ0[0] - d[0] + OFF[0], GZ0[1] - d[1] + GR['y_bias'] + OFF[1]])

    def look_plates(self):
        """[신규 2026-12-23] 거치대 자세 1 사진에서 접시 개수와 자리.

        Returns:
            tuple: ('both', 두 접시의 차이 [x, y mm, 각도]) · ('front', None) · ('rear', 잡을 자리 [x, y mm, 관측 각도]) ·
                ('none', None). 각도는 사진 기준 시계 방향 +. 사진마다 다르거나 자리가 이상하면 Stop.
        """
        rr, rows, kinds = GR['rear'], {'both': [], 'rear': []}, []
        for k in range(5):
            img = self.snap(f'two_{k}')
            q = self.read() - BIAS
            ps = [plate_pose(q, c, rr['rim_z']) for c in self.v.plate_quads(img)]
            ps = [p for p in ps if np.all(np.abs(p[2] - rr['side_mm']) <= rr['side_tol'])]
            if len(ps) == 2:
                back, front = ps            # 화면 위쪽이 뒤 접시
                turn = (back[1] - front[1] + 45.0) % 90.0 - 45.0
                kind = 'both'
                rows[kind].append([*(back[0] - front[0]), -turn])
            elif len(ps) == 1:
                xy = ps[0][0] - rr['one_off']
                d = xy - self.front_xy()
                kind = 'odd'
                if np.linalg.norm(d) <= REF['plaus']['mm']:
                    kind = 'front'
                elif d[1] < 0 and rr['gap_mm'][0] <= np.linalg.norm(d) <= rr['gap_mm'][1] and abs(d[0]) <= rr['side_off_mm']:
                    kind = 'rear'
                    rows[kind].append([*xy, (rr['one_ang'] - ps[0][1] + 45.0) % 90.0 - 45.0])
            else:
                kind = 'none' if not ps else 'odd'
            kinds.append(kind)
            if kinds.count(kind) == 3:
                break
        # 두 개로 두 번 보였으면 두 개(한 장은 검은 테두리가 끊겨 하나만 보일 수 있음)
        kind = 'both' if kinds.count('both') >= 2 else max(set(kinds), key=kinds.count)
        if kind == 'odd' or kind != 'both' and (kinds.count(kind) < 3 or 'both' in kinds):
            raise Stop(f'PLATES_UNCLEAR {kinds}')
        if kind not in rows:
            self.log(step='plates', kind=kind, seen=kinds)
            return kind, None
        m, spread = np.median(np.array(rows[kind]), 0), np.ptp(np.array(rows[kind]), 0)
        self.log(step='plates', kind=kind, xy=m[:2], ang=round(float(m[2]), 2), spread=spread, seen=kinds)
        if np.max(spread[:2]) > 1.5 or spread[2] > 2.0:
            raise Stop(f'PLATES_UNSTEADY {np.round(spread, 1).tolist()}')
        if kind == 'both':
            gap = float(np.linalg.norm(m[:2]))
            if not rr['gap_mm'][0] <= gap <= rr['gap_mm'][1] or abs(m[0]) > rr['side_off_mm']:
                raise Stop(f'REAR_PLATE_ODD {np.round(m[:2], 1).tolist()}')
        return kind, m

    def grasp_first(self):
        """[신규 2026-12-23] 사용자: 거치대의 접시가 두 개면 뒤(화면 위쪽) 접시를, 한 개면 그 접시를 잡음.

        원래 옮기던 자리의 접시는 거치대 자세 2 에서 예전 방법으로 재고(배경 맞춤으로 카메라 틀어짐을 빼고, 실물에서 맞춘 값),
        뒤 접시는 거치대 자세 1 의 같은 사진에서 잰 두 접시의 차이를 더함. 뒤 접시만 있으면 그 사진의 자리를 바로 씀
        (one_off·one_ang: 거치대 자세 2 로 잰 값과의 차이). 마지막 자리는 늘 근접 사진이 맞춤.

        [수정 2026-12-23] 결정 12: 한 번에 한 개만 잡음. 두 개면 뒤쪽을 잡고 앞 접시는 다음 LOAD 가 옮김.
        """
        rr, front, reg_why = GR['rear'], None, None
        self.raw('04_obs', M.POSE_OBS, one=True, fast=M.FAST, miss_max=OBS_MISS_MAX)
        self.fb('observe', 0.3)
        try:
            self.cam_register()
        except Stop as why:      # 원래 자리에 접시가 없으면 기준 사진과 달라 안 맞을 수 있음 → 개수를 보고 정함
            if not str(why).startswith('CAM_REG_FAIL'):
                raise
            reg_why = why
        if reg_why is None:
            o = self.stable_look('obs', 3)
            if o is not None and self.plausible(o[0], 'obs'):
                front = o + ('obs',)
        self.raw('04_obs1', M.POSE_OBS1, one=True, fast=M.FAST, miss_max=OBS_MISS_MAX)   # 읽은 관절로 계산하므로 덜 가도 됨
        self.fb('observe_two', 0.33)
        kind, m = self.look_plates()
        if front is not None and kind in ('rear', 'none'):
            raise Stop(f'PLATES_UNCLEAR {kind}, obs=front')
        if kind == 'none':
            raise Stop('PLATE_NOT_SEEN')
        self.yaw_max = float(rr['yaw_max']) if kind != 'front' else type(self).yaw_max
        try:
            if kind == 'rear':
                if reg_why is not None:
                    self.last_cam(reg_why)
                self.yaw = float(m[2] - REF['plaus']['angle_ref'])
                self.gest = np.array([m[0], m[1], GZ0[2] - rr['one_dz'] + rr['up_mm']])
                de, dz, ang, where = m[:2] - self.front_xy(), rr['one_dz'], float(m[2]), 'one'
            else:
                if reg_why is not None:
                    raise reg_why
                # 거치대 자세 2 로 돌아 지나감: 접시로 들어가는 길을 예전과 같게(한 개일 때)
                if front is None:
                    self.raw('04_obs_again', M.POSE_OBS, one=True, fast=M.FAST, miss_max=OBS_MISS_MAX)
                    front = self.observe()
                elif kind == 'front':
                    self.via('04_back', np.asarray(M.POSE_OBS, float) - BIAS, fast=M.FAST)
                e_obs, d_obs, ang, where = front
                self.aim(e_obs, d_obs, ang)
                de, dz = e_obs - OBS_E, d_obs - D_LAST
                if kind == 'both':
                    self.yaw += float(m[2])
                    self.gest = self.gest + [m[0], m[1], rr['up_mm']]     # 뒤 접시는 1~2 mm 높음(사용자)
                    ang, where = ang + float(m[2]), where + '+two'
            if abs(self.yaw) > max(self.yaw_max, REF['plaus']['angle_tol']):
                raise Stop(f'PLATE_ROTATED {self.yaw:.1f}')
            self.floor = self.gest[2] - 4
            self.grasp_aimed(de=de, dz=dz, ang=ang, where=where)
        finally:
            self.yaw_max = type(self).yaw_max

    def last_cam(self, why):
        """배경 맞춤이 안 됐을 때(원래 자리가 비어 있음) 지난번 맞춘 카메라 자리를 씀. 없으면 why 로 멈춤."""
        try:
            self.camw = np.array(json.loads((STATE / 'cam_reg_last.json').read_text())['w'], float)
        except (OSError, ValueError, KeyError):
            raise why from None
        self.log(step='cam_reg_last', rot=round(self.cam_rot(), 2), why=str(why))

    def grasp_aimed(self, de, dz, ang, where):
        """정한 자리(gest)·각도(yaw)로 들어가 근접 사진으로 맞춘 뒤 잡고 똑바로 듦."""
        gdz = GR['gdz']
        qi = self.at(G0, [self.gest[0] - GZ0[0], self.gest[1] - GZ0[1], self.gest[2] + gdz - GZ0[2]])
        # [수정 2026-12-22] 사용자: 집게에 접시를 직접 끼워 찍은 정답 사진의 옆 위치(key_dxy mm)에 맞춰 잡음(없으면 0, 예전과 같음)
        key = np.array(GR.get('key_dxy', [0.0, 0.0]), float)
        if np.any(key):
            qi = self.at(qi, [*self.turned(key), 0])
        self.log(step='plan', yaw=round(self.yaw, 2), where=where, grasp_tcp=self.gest + [0, 0, gdz], dz=round(float(dz), 1), de=de)
        self.fb('grasp', 0.4)
        # [수정 2026-12-19] 사용자: 잡으러 갈 때 팔이 뒤로 물러나며(J2·J3·J4 바뀜) 동시에 J1 이 벽 쪽으로 돌아 칸막이에 닿음
        # → "(" 순서: 높이(접시 swing_h 위)에서 J1 을 돌려 접시 위로 들어간 뒤 24 mm 위를 지나 똑바로 내려감
        # (멈추지 않고 한 번에). 관측 자세가 이미 그 높이·벽에서 먼 쪽이라 경유점은 하나만(사용자: 불필요한 동작 줄이기)
        self.approach(qi)
        e = None
        for k in range(3):
            try:
                e = self.look_above(f'grasp{k}', gdz)
            except Stop as why:
                if not str(why).startswith('CAMERA_LOST'):
                    raise
                # 카메라가 끊김: 근접 확인 없이 지금 자리(관측 사진으로 계산한 위치)에서 잡음
                self.blind = True
                e = key.copy()
                self.log(step='camera_lost_grasp_blind', k=k, why=str(why))
                break
            if e is None:
                self.moves('abort_up', self.at(qi, [0, 0, 24]))
                raise Stop('NO_PLATE_AT_GRASP')
            turn = self.near_yaw if self.yaw_max else 0.0
            if np.all(np.abs(np.asarray(e, float) - key) <= GR['tol']) and abs(turn) <= GR.get('yaw_tol', 90.0):
                break
            if k == 2 and np.all(np.abs(np.asarray(e, float) - key) <= GR.get('tol_last', 0.0)):
                break       # [수정 2026-12-23] 시험용: 세 번 맞춘 뒤 이만큼 안이면 잡음(calib 에 없으면 예전과 같음)
            if k == 2:
                self.moves('abort_up', self.at(qi, [0, 0, 24]))
                raise Stop('NOT_ALIGNED')
            # 목표 자세(qi) 기준으로 보정. [2026-12-18] 실제 읽은 자세 기준으로 바꿨다가 되돌림: 읽은 값의
            # FK 높이가 목표보다 약 10 mm 낮게 나와 다시 내려갈 때 9~10 mm 더 내려갈 수 있음(17:14·17:27 계산).
            # [수정 2026-12-21] C0004 NO_PLATE_AT_GRASP: e 는 덜 간 자리(J1 33.83, 목표 37.04)에서 잰 값인데
            # 목표 qi 위에 더해 부족분을 두 번 보정 → J1 38.94 로 넘어가 접시 위 테두리가 화면 밖. 높이를
            # 바꾸지 않는 push 관절(J1·J6)만 읽은 값으로 바꾼 자세에서 보정(J2~J5 는 목표 그대로, 높이 문제 없음)
            base = self.actual_base(qi)
            step = self.turned(-0.8 * (np.asarray(e, float) - key))
            if abs(self.yaw + turn) > max(self.yaw_max, REF['plaus']['angle_tol']):
                self.moves('abort_up', self.at(qi, [0, 0, 24]))
                raise Stop(f'PLATE_ROTATED {self.yaw + turn:.1f}')
            self.yaw += turn            # 근접 사진에서 남은 각도만큼 더 돌림
            q2 = self.at(base, [*step, 0])
            self.moves(f'rearrive{k}', self.at(qi, [0, 0, 24]), self.at(q2, [0, 0, 24]), q2, one=True)
            self.push(f'rearrive{k}', q2)   # [수정 2026-12-19] 작은 이동을 서보가 무시해 덜 간 만큼 다시 밂
            qi = q2
        # [수정 2026-12-19] 사용자: 잡은 뒤 ")" 로 앞으로 불룩하게 빠지며 벽에 닿음 → 수직으로 lift_h 까지 똑바로 들어 올린 뒤
        # POSE_11 로("(" 쪽). 관절 보간은 높이 올릴수록 옆으로 휘어서 30 mm 마다 경유점(멈추지 않고 한 번에)
        lifts = [(h, self.at(qi, [0, 0, h])) for h in range(30, int(GR['lift_h']) + 1, 30)]
        self.e_grip, self.ang_obs = e, ang - self.yaw    # 손안의 접시 각도 = 관측 각도 - 집게를 돌린 각도
        # [추가 2026-12-23] 결정 1: 닫기 직전에 적어 중간에 꺼져도 '들고 있음'으로 남음. path = 들고 가는 길(명령값)
        self.remember('grasp', path=[(q + BIAS).tolist() for q in [np.asarray(qi, float)] + [q for _, q in lifts]]
                      + [M.POSE_11, M.POSE_24])
        g = self.grip(GR['grip_cmd'])
        if g is None:            # 잡았는지 모르면 열지 않고 그 자리
            raise Stop('GRIPPER_UNREADABLE')
        # 근접 확인 없이 잡았으면 '완전히 닫히지 않음'(빈 그리퍼는 23)이면 잡은 것으로 봄
        if g < (GR['grip_blind'] if self.blind else GR['grip_held']):
            self.grip(100)
            self.held.clear()
            self.pause(0.8)
            self.moves('empty_up', self.at(qi, [0, 0, 24]))
            raise Stop(f'GRIP_WEAK {g} (released in place)')
        self.held.set(stage='carry')
        self.fb('carry', 0.55)
        for h, q in lifts:
            self.via(f'07_lift{h}', q, fast=M.LIFT if h == 30 else M.CARRY_FAST)   # 들기 시작(30 mm)은 예전 속도

    def remember(self, stage, **more):
        """[신규 2026-12-23] 접시를 든 것과, 다시 켜도 이어서 놓는 데 쓸 값을 기록(held)에 적음."""
        pl, o = self.pl or {}, self.obs0 or {}
        d = dict(more, side=self.side, blind=self.blind, e_grip=np.asarray(self.e_grip, float).tolist(),
                 ang_obs=float(self.ang_obs), obs=None, camw=None if self.camw is None else np.asarray(self.camw, float).tolist())
        if self.side and 'g0' in pl:
            d.update(dxy=np.asarray(pl['dxy'], float).tolist(), ang=float(pl['g0']['ang']), z_rel=float(pl['z_rel']))
        if self.side and 'pick' in o:
            small = lambda g: dict(c=[float(v) for v in g['c']], box=[int(v) for v in g['box']])
            d['obs'] = dict(q=np.asarray(o['q'], float).tolist(), xy=np.asarray(o['xy'], float).tolist(), pick=small(o['pick']),
                            others=[small(g) for g in o['gs'] if g is not o['pick']])
        self.held.set('plate', stage, **d)

    def approach(self, qi):
        """05 접시 위(잡기 높이 gdz 위)로 "(" 순서로 들어가 덜 간 관절을 밂.

        [수정 2026-12-21] 사용자 OK(C0004): 밀고도 push_max 넘게 덜 갔으면(걸림) 그 자리에서 다시 맞추지 않고
        swing_h 위로 올라갔다 다시 들어감(calib grasp.approach_retries 번). 그래도 덜 가면 24 mm 위로 빠지고
        APPROACH_BLOCKED.
        """
        # [수정 2026-12-21] 사용자 OK(유격 시험): 첫 도착은 한 방향 관절을 목표 앞 uni.first_back 도(접시 테두리가 화면 안에
        # 남는 쪽)에 세움. 마지막 자리는 근접 사진(rearrive)이 정하고, 다가갈 때는 늘 uni.dir 방향
        qf = np.array(qi, float).copy()
        uj, ud = self.uni_joint()
        if uj is not None:
            qf[uj] -= ud * float(GR['uni'].get('first_back', 0.0))
        # [수정 2026-12-23] 15:43 실물: J6 가 5.1° 덜 가 아래의 밀기·다시 들어가기를 해 보기 전에 MOVE_NOT_REACHED(4°)로
        # 멈춤 → 빈손으로 다가가는 이 이동은 관측 자세와 같은 기준. 끝내 덜 가면 아래에서 APPROACH_BLOCKED
        self.moves('05_approach', self.at(qi, [0, 0, GR['swing_h']]), self.at(qi, [0, 0, 24]), qf, one=True,
                   miss_max=OBS_MISS_MAX)
        short = self.push('05_approach', qf)   # [수정 2026-12-19] 사용자 OK: J1 이 2.5° 덜 가 근접 확인이 빗나감(run13) → 채운 뒤 봄
        # [수정 2026-12-21] 사용자 OK(C0004): 밀고도 push_max 넘게 덜 갔으면(걸림, 12-18 17:14·12-19 14:04·14:21·C0004
        # 모두 J1 33~34·J6 -9.5~-11 에서 4 s 멈춤) 그 자리에서 다시 맞추지 않고 swing_h 위로 올라갔다 다시 들어감
        for n in range(int(GR.get('approach_retries', 1))):
            if np.max(np.abs(short)) <= GR['push_max']:
                break
            self.log(step='approach_blocked', n=n, short=short)
            self.moves(f'05_retry{n}', self.at(qi, [0, 0, GR['swing_h']]), self.at(qi, [0, 0, 24]), qf, one=True,
                       miss_max=OBS_MISS_MAX)
            short = self.push(f'05_retry{n}', qf)
        if np.max(np.abs(short)) > GR['push_max']:
            self.moves('abort_up', self.at(qi, [0, 0, 24]))
            raise Stop(f'APPROACH_BLOCKED short={np.round(short, 1).tolist()}')

    def check_held(self, why='PLATE_LOST_AFTER_LIFT'):
        """들고 가는 중 그리퍼 값으로 접시가 손에 있는지 확인."""
        g = self.grip_now()      # [수정 2026-12-23] 못 읽으면 놓친 것으로 보지 않고 그 자리
        if g < (min(GR['carry_held'], GR['grip_blind']) if self.blind else GR['carry_held']):
            raise Stop(f'{why} grip={g}')

    def keep_photo(self, tag):
        """[추가 2026-12-23] 손안의 접시를 기록용으로 한 장 남김(놓기 어긋남 원인 확인). 카메라가 끊겨도 계속 감."""
        try:
            img = self.snap(tag)
            self.log(step='keep_photo', tag=tag, q=self.read())
            return img
        except Stop as why:
            if not str(why).startswith('CAMERA_LOST'):
                raise
            self.log(step='keep_photo', tag=tag, why=str(why))

    def held_look(self, img):
        """[신규 2026-12-23] 손에 든 접시 사진 → (기준에서 어긋난 자리 e mm(잡기 때의 base 방향), 돌아간 각도 도(사진에서 시계 방향 +)). 못 찾으면 None."""
        d = self.v.detect_plate(img, open_left=True) if img is not None else None
        if not d:
            return None
        h, key = TR['held'], GR['key_ang']
        px = np.array([np.polyval(d['right'], 200.0), np.polyval(d['top'], 420.0)])
        top, right = (float(np.degrees(np.arctan(d[k][0]))) for k in ('top', 'right'))
        e = np.linalg.solve(JG * D_REF / (D_REF + GR['gdz']), px - h['px'])
        return e, ((top - key[0]) - (right - key[1])) / 2 - h['ang']

    def held_fix(self, img):
        """[신규 2026-12-23] 사용자: 놓기 직전 손에 든 접시 사진으로 놓는 자리와 각도를 고침.

        집게가 닫힐 때 접시가 매번 다르게 밀리고 돌아 홈에 걸쳤음(14:29·14:36 실물). 카메라와 집게가 함께 움직이므로
        사진 속 접시 자리가 곧 손안의 자리. 잘 들어간 접시들의 사진(calib tray.held)과 다른 만큼만 옮김.
        접시를 못 찾거나 차이가 한도를 넘으면 예전 계산대로 놓음.

        Returns:
            bool: 고친 자리 위(pre)로 옮겼으면 True.
        """
        h, pl = TR.get('held'), self.pl
        got = self.held_look(img) if h else None
        if got is None:
            self.log(step='held_fix', used=False, why='접시 못 찾음' if h else 'calib 없음')
            return False
        e, ang = got
        dxy = pl['dxy'] + np.array(h['dxy']) + RZ90[:2, :2] @ e
        dyaw = float(pl['dyaw'] + h['turn'] - ang)
        ok = bool(np.max(np.abs(e)) <= h['max_mm'] and abs(ang) <= h['max_deg']
                  and np.linalg.norm(dxy) <= TR['max_mm'] and abs(dyaw) <= TR['max_yaw'])
        self.log(step='held_fix', used=ok, e=e, ang=round(ang, 2), dxy=dxy, dyaw=round(dyaw, 2))
        if not ok:
            return False
        pl.update(place_qs(dxy, dyaw, pl['z_rel'] + float(TR.get('open_up', 0.0))))
        self.moves('10_held_fix', pl['pre'], one=True, fast=M.CARRY_FAST)
        self.push('10_held_fix', pl['pre'], TR['push_joints'])
        return True

    # ---- [신규 2026-12-23] 결정 1: 접시를 든 뒤 ----
    def deliver(self):
        """08~13 든 접시를 쟁반까지 가져가 놓음. 안 되면 쟁반이 그대로인지 보고 한 번 더, 그래도 안 되면 hover."""
        last = None
        for n in range(int(REF['retry']['place']) + 1):
            try:
                if last is None and not self.recheck:
                    self.moveJ(M.POSE_11, carry=True)  # 08 자세 11(접시 들고)
                    self.check_held()
                    self.moveJ(M.POSE_24, carry=True)  # 09 자세 24(접시 들고)
                elif last is not None:
                    self._via = []
                    self.to_tray()
                    if not self.same_tray():
                        break
                self.place_by_camera()
                return
            except Stop as why:
                # 놓은 뒤·놓친 뒤이거나 서야 하는 이유면 여기서 끝(stopped 가 마무리)
                if stay(why) or self.held.get()['holding'] != 'plate' or not self.holding():
                    raise
                self.log(step='deliver_again', n=n, why=str(why))
                last = str(why)
        self.hover(last)

    def to_tray(self):
        """접시를 든 채 멈춘 자리에서 놓기 전 높이의 쟁반 위로. 온 길 위도 쟁반 위도 아니면 그 자리에 섬."""
        q = self.read()
        if self.over_tray(q):
            pts = self.tray_lifts(q)
        else:
            path = [np.asarray(p, float) for p in self.held.get()['data'].get('path', [])]
            off = [seg_off(q, a, b) for a, b in zip(path, path[1:])]
            if not off or min(off) > M.ENTRY_TOL:
                raise Stop(f'{HOLDING} 온 길 밖이라 움직이지 않음 {np.round(q, 1).tolist()}')
            pts = [(f'held_path{i}', p) for i, p in enumerate(path)][int(np.argmin(off)) + 1:]
        for name, p in pts:
            self.via(name, p - BIAS, fast=M.LIFT)
        self.flush()
        self.check_held()

    def hover(self, why):
        """놓을 자리 wait_up mm 위에서 그리퍼를 닫은 채 수평으로 대기하고 '접시를 들고 있음'으로 끝냄."""
        self._via = []
        self.fb('holding_plate', 0.8)
        try:
            self.to_tray()
            dxy, dyaw = self.place_target()
            z = self.pl['z_rel']
            self.moves('hold_pre', place_qs(dxy, dyaw, z)['pre'], one=True, fast=M.LIFT)
            self.moves('hold_wait', place_qs(dxy, dyaw, z + float(TR['wait_up']))['place'], one=True, fast=0.55)
            self.check()
            self._grip_send(GR['grip_cmd'])      # 여는 명령이 늦게 먹지 않게 닫는 명령을 마지막으로 둠
            self.held.set(stage='wait')
        except Stop as s2:
            if stay(s2) or not self.holding():      # 서야 하는 이유이거나 접시를 놓침
                raise
            why = f'{why} | {s2}'
        raise Stop(f'{HOLDING} 접시를 들고 있음: {why}')

    def find_groove_held(self, side):
        """전에 든 접시: 그리퍼를 열지 않고 쟁반 위로 가서 홈을 다시 보고 놓을 자리를 새로 계산. 안 보이면 hover."""
        d, gap = self.held.get()['data'], np.array(TR['slot_gap'], float)
        if not all(k in d for k in ('dxy', 'ang', 'z_rel', 'e_grip', 'ang_obs', 'path')) or d.get('side') not in ('left', 'right'):
            raise Stop(f'{HOLDING} 놓을 자리 기록이 없음(사람이 받음)')
        self.side, self.blind = side, bool(d.get('blind'))
        self.e_grip, self.ang_obs = np.array(d['e_grip'], float), float(d['ang_obs'])
        self.camw = None if d.get('camw') is None else np.array(d['camw'], float)
        turn = (side == 'right') - (d['side'] == 'right')       # 다른 홈으로 바뀌었으면 그만큼 옆
        self.set_plan(np.array(d['dxy'], float) + turn * gap, float(d['ang']), float(d['z_rel']))
        self.recheck = True
        self.fb('groove_held', 0.6)
        self.to_tray()
        near, step = TR['far']['near_mm'], TR['edge']['step']
        spots = [0.0] + [s * k * step for k in range(1, int(near / step) + 1) for s in (1, -1)]
        got = self.edge_look(spots)
        if got is None:
            self.hover(f'홈이 안 보임 {side}')
        dxy, ang = got
        o = d.get('obs')
        self.set_plan(dxy, ang, float(d['z_rel']))
        if o:       # 놓은 뒤 관측 사진으로 확인할 값: 쟁반이 옮겨진 만큼 더함
            moved = dxy - np.array(d['dxy'], float) - turn * gap
            self.obs0 = dict(img=None, q=np.array(o['q'], float), xy=np.array(o['xy'], float) + turn * gap + moved,
                             pick=o['pick'], gs=[] if turn else [o['pick']] + o['others'], moved=moved)
        self.remember('carry')

    def set_plan(self, dxy, ang, z_rel):
        """쟁반 위 사진 없이 홈 자리 dxy(mm)·각도 ang(도)로 놓기 계획(pl)을 만듦."""
        dxy = np.asarray(dxy, float)
        if np.linalg.norm(dxy) > TR['max_mm'] or abs(ang - TR['ang_p']) > TR['max_yaw']:
            raise Stop(f'{HOLDING} 홈이 놓을 수 있는 범위 밖 {np.round(dxy, 1).tolist()} {ang:.1f}')
        dyaw = ang - TR['ang_p']
        qo = _ikT(place_T(dxy) @ TREL, TR['po_seed'], 'PLACE_OBS')
        self.pl = dict(qo=qo, **place_qs(dxy, dyaw, z_rel), dxy=dxy, dyaw=dyaw, z_rel=z_rel, g0=dict(ang=ang))

    def same_tray(self):
        """쟁반이 홈을 잰 때 그대로인지(접시를 든 채 홈의 위쪽 선으로 봄). 안 보이면 모르는 것으로 보고 False."""
        return self.is_same(self.edge_look([0.0]))

    def is_same(self, got):
        """다시 본 홈 (dxy, 각도)이 홈을 잰 때와 같은 자리인지. None(안 보임)이면 False."""
        same = got is not None and bool(np.linalg.norm(got[0] - self.pl['dxy']) <= TR['recentre_mm']
                                        and abs(got[1] - self.pl['g0']['ang']) <= GR['yaw_tol'])
        self.log(step='same_tray', same=same, seen=got and got[0], was=self.pl['dxy'])
        return same

    def edge_pose(self, fix):
        """놓기 전 높이에서 홈의 위쪽 선이 사진 높이 edge.y 에 오는 자세를 주는 함수(s = 거기서 더 옮길 mm)."""
        ed = TR['edge']
        off = _rz(ed['dyaw'] - self.pl['dyaw'])[:2, :2] @ np.array(ed['off'][self.side], float)
        u = off / np.linalg.norm(off)
        dxy, dyaw = self.place_target()
        z = self.pl['z_rel']
        at = lambda s: place_qs(dxy + s * u, dyaw, z)['pre']
        # 1 mm 옮길 때의 변화로 한 번 고침
        y = lambda s: far_px(at(s), self.pl['dxy'] + off - fix)[1]
        y0, near = y(0.0), TR['far']['near_mm']
        s0 = float(np.clip((ed['y'] - y0) / (y(1.0) - y0), -near, near))
        return lambda s=0.0: at(s0 + s)

    def edge_look(self, spots):
        """접시를 든 채 홈의 위쪽 선을 찾아 홈 자리를 잼(calib tray.edge).

        Args:
            spots: 놓기 전 높이에서 사진의 위아래 방향으로 옮겨 볼 거리들(mm).

        Returns:
            tuple | None: (홈 dxy mm, 홈 각도 도). 못 찾거나 2초 사이 움직이면 None.
        """
        fix = self.tray_fix().get(self.side)
        if fix is None:
            self.log(step='edge', why='이 홈의 보정값(tray_fix) 없음')
            return None
        at = self.edge_pose(fix)
        for k, s in enumerate(spots):
            self.moves(f'edge{k}', at(s), one=True, fast=M.LIFT)
            self.push(f'edge{k}', at(s), TR['push_joints'])      # 덜 가면 선이 사진 밖으로 나감(J1 1도 = 약 30 px)
            self.pause(0.8 * M.PAUSE)
            a = self.edge_xy(f'edge{k}', fix)
            if a is None:
                continue
            self.pause(TR['wait_still_s'])
            b = self.edge_xy(f'edge{k}_still', fix)
            if b is None or np.linalg.norm(a[0] - b[0]) > 1.0 or abs(a[1] - b[1]) > TR['wait_deg']:   # 1 mm = wait_px 4 px
                self.log(step='edge', why='움직이는 중')
                return None
            return (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        return None

    def edge_xy(self, tag, fix):
        """사진 한 장을 찍어 홈 자리와 각도. 선이 없으면 None."""
        return self.edge_in(self.snap(tag), tag, fix)

    def edge_in(self, img, tag, fix):
        """지금 자세에서 찍은 사진 img 의 홈 자리와 각도. 선이 없으면 None."""
        ed, q = TR['edge'], self.read() - BIAS
        for line, x0, x1 in self.edge_lines(img):
            ends = np.array([far_xy(q, [x, np.polyval(line, x)]) for x in (x0, x1)]) + fix
            d = ends[1] - ends[0]
            size, turn = float(np.linalg.norm(d)), float(np.degrees(np.arctan2(d[1], d[0]))) - ed['ang']
            xy = ends.mean(0) - _rz(turn)[:2, :2] @ np.array(ed['off'][self.side], float)
            ok = bool(abs(size - ed['len']) <= ed['len_tol'] and np.linalg.norm(xy - self.pl['dxy']) <= TR['far']['near_mm']
                      and abs(ed['dyaw'] - turn) <= TR['max_yaw'])
            self.log(step='edge', tag=tag, ok=ok, dxy=xy, turn=round(turn, 2), size=round(size, 1))
            if ok:
                return xy, ed['dyaw'] - turn + TR['ang_p']
        return None

    def edge_lines(self, img):
        """든 접시 위로 보이는 홈의 위쪽 선 [(직선 계수, 왼끝 x, 오른끝 x)]. 접시가 놓인 홈(검은 테두리가 보임)은 뺌."""
        cv2, low, out = self.v.cv2, int(TR['edge']['low']), []
        blue = self.blue(img)
        blue[low:] = False
        n, lab, st, _ = cv2.connectedComponentsWithStats(blue.astype(np.uint8))
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)[:low].astype(float)
        for i in range(1, n):
            x, top, w, h, _ = (int(v) for v in st[i])
            if w < 150 or x < 3 or x + w > img.shape[1] - 3 or top < 2:       # 작은 조각, 사진 끝에 잘린 선
                continue
            m = lab == i
            xs = np.arange(x + 30, x + w - 30)
            ys = [np.flatnonzero(m[:, u]) for u in xs]
            seen = np.array([len(v) > 0 for v in ys])
            if seen.mean() < 0.95:
                continue
            mid = np.array([(v[0] + v[-1]) / 2 for v in ys if len(v)])
            line = np.polyfit(xs[seen], mid, 1)
            thick = float(np.median([len(v) for v in ys if len(v)]))
            if np.std(mid - np.polyval(line, xs[seen])) > 2.0 or thick > 0.1 * w:
                continue
            box, b = gray[top:, x:x + w], blue[top:low, x:x + w]
            dark = float(((box < 0.55 * np.percentile(gray, 90)) & ~b).mean())
            if dark > 0.1:
                self.log(step='edge', why='홈에 접시가 있음', dark=round(dark, 2))
                continue
            out.append((line, float(x), float(x + w - 1)))
        return out

    def place_target(self):
        """손안의 접시 자리·각도(calib tray.hold)로 고친 놓을 자리 (dxy mm, dyaw 도)."""
        pl, e, ang = self.pl, self.e_grip, self.ang_obs
        # 이번 잡기 기준으로 놓을 자세 고침: 손안 위치(근접 e - q2 의 e), 접시 각도, 이번 배경 맞춤
        # [수정 2026-12-22] 손안의 접시 자리·각도(calib tray.hold)는 실물 5회(place_1~5)의 사진 맞춤으로 정함.
        # 집게가 닫히는 쪽 어긋남(e_y)과 접시 각도는 닫힐 때 거의 없어져 더하지 않고, 옆 어긋남(e_x)만 정답 위치와의 차이로 더함
        hold = TR.get('hold')
        if hold and GR.get('key_dxy'):
            side = np.array([float(e[0]) - GR['key_dxy'][0], 0.0])
            dxy2 = pl['dxy'] + np.array(hold['dxy']) + RZ90[:2, :2] @ side
            moved = self.cam_rot() - GR['key_rot'] if 'key_rot' in GR else 0.0
            dyaw2 = pl['g0']['ang'] - (hold['ang'] + moved) + PLACE_YAW_OFF
        elif 'acc' in pl:
            dxy_r = pl['acc'] + self.groove_dxy(pl['g0'], pl['d_g'])[0]
            dxy2 = dxy_r + PLACE_OFF + RZ90[:2, :2] @ (np.asarray(e, float) - E_Q2)
            dyaw2 = pl['g0']['ang'] - (ang + self.cam_rot()) + PLACE_YAW_OFF
        else:
            raise Stop('NO_HELD_PLAN')
        return dxy2, dyaw2

    def place_by_camera(self):
        """10~13 자세 16 대신: 찾아 둔 홈에 맞춰 내려놓고 열기 → 위로 → 결과 사진."""
        pl, e, ang = self.pl, self.e_grip, self.ang_obs
        dxy2, dyaw2 = self.place_target()
        self.log(step='place_adjust', e_grip=e, ang_obs=round(ang, 2), dxy=dxy2, dyaw=round(float(dyaw2), 2))
        if np.linalg.norm(dxy2) > TR['max_mm'] or abs(dyaw2) > TR['max_yaw']:
            raise Stop('PLACE_ADJUST_TOO_BIG')
        # [수정 2026-12-22] 사용자: 놓을 자리보다 open_up mm 위에서 그리퍼를 엶(calib tray.open_up, 없으면 0)
        pl.update(place_qs(dxy2, dyaw2, pl['z_rel'] + float(TR.get('open_up', 0.0))))
        self.fb('place', 0.75)
        # [수정 2026-12-23] 결정 1: 내리기 전에 쟁반이 그대로인지 봄(첫 놓기도). 내린 뒤에는 든 접시가 홈을 다 가리므로
        # 홈의 위쪽 선이 보이는 이 높이(pre_h 40 mm)가 실물 사진으로 확인된 마지막 높이. held_pre 사진 한 장을 같이 씀
        fix = self.tray_fix().get(self.side) if self.side else None
        pre = self.edge_pose(fix)() if fix is not None else pl['pre']
        self.moves('10_preplace', pre, one=True, fast=M.CARRY_FAST)
        self.push('10_preplace', pre, TR['push_joints'])   # [수정 2026-12-19] 덜 간 손목을 채워 평평한 자세에서 내리기 시작
        self.check_held('PLATE_LOST_BEFORE_PLACE')
        img = self.keep_photo('held_pre')
        if self.side and not self.is_same(None if img is None or fix is None else self.edge_in(img, 'held_pre', fix)):
            raise Stop('PLACE_TRAY_CHANGED 쟁반이 없거나 그대로인지 모름')
        if not self.held_fix(img) and pre is not pl['pre']:
            self.moves('10_over', pl['pre'], one=True, fast=M.CARRY_FAST)
            self.push('10_over', pl['pre'], TR['push_joints'])
        # [수정 2026-12-18] 27·13 mm 경유점에서 멈추지 않고 한 번에 부드럽게 내림(사용자: 뚝뚝 끊김).
        # 걸리는 시간은 전과 같게(약 2.8 s: fast 0.55 → 보통 이동의 1/0.55 배)
        self.moves('11_place', *pl['down'], pl['place'], one=True, fast=0.55)
        self.keep_photo('held_place')
        self.grip(100)
        self.held.clear()        # [추가 2026-12-23] 다 연 뒤에 지움(중간에 꺼지면 들고 있음으로 남음)
        self.pause(0.8 * M.PAUSE)
        self.via('12_up', pl['pre'], fast=M.UP)   # [수정 2026-12-19] 올라가며 멈추지 않고 관측 자세로
        self.moves('13_po', pl['qo'], one=True, fast=M.FAST)
        self.pause(0.8 * M.PAUSE)
        if self.obs0 and 'pick' in self.obs0:
            self.snap('after')       # 기록만. 판정은 관측 자세로 돌아간 뒤(place_check_obs)
        elif 'J' not in pl:          # 든 채 이어받았고 처음 관측 기록이 없음: 확인할 기준이 없음
            self.place_fail = 'PLACE_CHECK_SKIPPED'
        else:
            self.place_check(pl)

    def home(self):
        """14~15 초기 자세 POSE_TRAY_OBS 로 가서 그리퍼 열기."""
        self.fb('tray_obs', 0.95)
        self.goto_tray_obs('14_tray_obs')
        if self.obs0 and 'pick' in self.obs0:
            if self.view is not None:      # 놓기 전과 같은 곳에서 봄
                self.raw('14_view', self.view, one=True, fast=M.FAST)
                self.pause(0.8 * M.PAUSE)
            self.place_check_obs()

    def place_check_obs(self):
        """[신규 2026-12-22] 놓은 뒤 관측 자세 사진으로 접시가 홈에 들어갔는지 확인.

        고른 홈이 지금 사진에서 있을 자리를 읽은 관절로 계산하고 남은 홈이 실제로 보이는 자리로 고친 뒤, 접시 중심과 비교.
        접시 중심은 테두리 높이(rim_h)에서 계산하므로 테두리가 홈보다 높아 생기는 시차가 빠짐.
        예전 검사(place_check)는 들어간 place_1 을 11.9 mm 불합격, 걸친 place_2 를 7.5 mm 합격으로 봄.
        """
        o, img, q = self.obs0, self.snap('after_obs'), self.read() - BIAS
        # 남은 홈: 계산한 자리와 보이는 자리의 차이(카메라·관절 오차)
        now = [g for g in self.v.grooves(img) if g['ok']]
        far0 = lambda g: far_xy(o['q'], g['c']) + o.get('moved', 0.0)      # [수정 2026-12-23] 든 채 기다린 사이 쟁반이 옮겨진 만큼
        gap = [np.asarray(n['c'], float) - far_px(q, far0(g)) for g in o['gs'] if g is not o['pick'] for n in now]
        gap = [x for x in gap if np.linalg.norm(x) < 30]
        fix = min(gap, key=np.linalg.norm) if gap else np.zeros(2)
        c = far_px(q, o['xy']) + fix
        move = c - np.asarray(o['pick']['c'], float)
        # [수정 2026-12-23] 사용자: 홈이 접시 바닥보다 약 4 mm(gap_mm) 넓어 들어가도 파란 선이 보임(들어간 접시 12개 0.05~0.61).
        # 파란 비율로 정하던 것을 접시와 홈의 중심 거리로 바꿈: 들어간 접시는 여유의 절반 + 재는 오차(err_mm) 안에만 있음.
        # 원래: seen > blue_max 면 NOT_SEATED, dist > place_ok_mm 면 FAIL. 파란 비율은 기록만
        f = TR['far']
        seen = 0.0      # 기록만(처음 사진이 없으면 재지 않음)
        if o['img'] is not None:
            seen = self.blue_in(img, o['pick']['box'], move) / max(self.blue_in(o['img'], o['pick']['box'], (0.0, 0.0)), 1)
        best = None
        # [추가 2026-12-23] 16:36 실물: 잘 들어간 접시를 3.3 mm 로 재 불합격. 홈마다 늘 같은 쪽으로 재지는 만큼(seat_bias)을 뺌
        bias = min(f.get('seat_bias', []), key=lambda b: np.linalg.norm(o['xy'] - b['at']), default={'mm': [0.0, 0.0]})['mm']
        for quad in self.v.plate_quads(img):
            # 접시 안쪽 테두리 네 모서리 → 테두리 높이(rim_h, 홈 면에서 mm)의 점 → 중심
            p = np.mean([far_ray(q, px - fix, f['z'] + f['rim_h'])[:2] for px in quad], 0)
            err = p - P16_XYZ[:2] - np.array(f['c']) - o['xy'] - bias
            if best is None or np.linalg.norm(err) < np.linalg.norm(best):
                best = err
        limit = f['gap_mm'] / 2 + f['err_mm']
        if best is None or np.linalg.norm(best) > f['near_mm']:      # 이 홈 둘레에 접시가 없음(옆 홈의 접시는 세지 않음)
            self.place_fail = 'PLACE_CHECK_NO_PLATE'
            self.log(step='place_check', where='obs', blue=round(seen, 3), plate=None, ok=False)
            return
        dist = float(np.linalg.norm(best))
        self.place_fail = None if dist <= limit else f'PLACE_CHECK_NOT_SEATED dist={dist:.1f} limit={limit:.1f}'
        self.log(step='place_check', where='obs', blue=round(seen, 3), plate_minus_groove_mm=best, dist=round(dist, 2),
                 fix_px=fix, ref=bool(gap), ok=self.place_fail is None)

    def plate_at(self, img, c):
        """홈 자리 c(px) 둘레의 접시. 접시 위쪽이 사진 위 끝에 닿으면(place_3) 위에 검은 여백을 붙여(끊긴 테두리를 이음) 찾고 좌표를 되돌림."""
        d = self.v.detect_plate(img, open_left=False, near=c)   # [수정 2026-12-23] 두 개 놓았을 때 이 홈의 접시
        if d:
            return d
        n = 40
        d = self.v.detect_plate(self.v.cv2.copyMakeBorder(img, n, 0, 0, 0, self.v.cv2.BORDER_CONSTANT,
                                                          value=(20, 20, 20)), open_left=False, near=(c[0], c[1] + n))
        if not d or np.hypot(d['cx'] - c[0], (d['top_y'] + d['box'][3]) / 2 - n - c[1]) > 60:
            return None
        d['top'][1] -= n
        d['top_y'] -= n
        d['box'] = [d['box'][0], d['box'][1] - n, d['box'][2], d['box'][3] - n]
        for k in ('left', 'right'):       # x = a*y + b 에서 y 를 n 만큼 되돌림
            d[k][1] += d[k][0] * n
        return d

    def blue_in(self, img, box, move, d=None, pad=6):
        """box(x, y, w, h)를 move px 옮기고 pad px 넓힌 안의 파란 px 수. 접시 d 가 있으면 접시와 검은 테두리 자리는 뺌."""
        x0, y0 = np.round(np.array(box[:2]) + move - pad).astype(int)
        x1, y1 = x0 + box[2] + 2 * pad, y0 + box[3] + 2 * pad
        m = self.blue(img)
        if d:
            m = m & ~self.rim_area(img.shape[:2], d)
        return int(m[max(0, y0):max(0, y1), max(0, x0):max(0, x1)].sum())

    def rim_area(self, shape, d):
        """접시 안쪽과 검은 테두리 자리(참·거짓). 테두리 가장자리에 파란 번짐이 있어(다 덮여도 0.06) 셀 때 뺌."""
        rows, cols = np.mgrid[0:shape[0], 0:shape[1]]
        w = 0.1 * d['width']        # 안쪽 선에서 검은 테두리 바깥까지(실제 약 2.3 mm / 안쪽 폭 30.8 mm)보다 조금 넓게
        low = np.polyval(d['top'], cols) + d['box'][3] - np.polyval(d['top'], d['box'][2])
        return ((rows > np.polyval(d['top'], cols) - w) & (cols > np.polyval(d['left'], rows) - w)
                & (cols < np.polyval(d['right'], rows) + w) & (rows < low + w))

    def blue(self, img):
        """홈 테두리 파란색인 px(참·거짓)."""
        v = self.v
        hsv = v.cv2.cvtColor(img, v.cv2.COLOR_BGR2HSV)
        return ((hsv[..., 0] >= v.BLUE_H[0]) & (hsv[..., 0] <= v.BLUE_H[1]) & (hsv[..., 1] > v.BLUE_S)
                & (hsv[..., 2] >= v.BLUE_V))

    def place_check(self, pl):
        """놓은 뒤 사진: 접시 중심과 놓기 전 홈 중심의 차이(mm, 기록만)."""
        img = self.snap('after')
        d = self.v.detect_plate(img, open_left=False)
        if d:
            x0, y0, x1, y1 = d['box']
            cpl = np.array([(x0 + x1) / 2, (y0 + y1) / 2])
            err = RZ90[:2, :2] @ (-np.linalg.solve(pl['J'], cpl - pl['c_g']))
            dist, ang = float(np.linalg.norm(err)), float(d['angle_deg'])
            # [수정 2026-12-19] 사용자 결정(통합): 합격 = 접시 검출 + 중심 차이 place_ok_mm 안(각도는 기록만).
            # 결과는 초기 자세로 돌아간 뒤 run 이 돌려줌(합격만 'OK')
            self.place_fail = (None if dist <= TR['place_ok_mm'] else f'PLACE_CHECK_FAIL dist={dist:.1f} ang={ang:.1f}')
            self.log(step='place_check', plate_c=cpl, plate_minus_groove_mm=err, dist=round(dist, 2),
                     angle=round(ang, 2), ok=self.place_fail is None)
        else:
            self.place_fail = 'PLACE_CHECK_NO_PLATE'
            self.log(step='place_check', plate=None, ok=False)


def _json(o):
    if isinstance(o, np.ndarray):
        return np.round(o, 3).tolist()
    if isinstance(o, np.generic):
        return o.item()
    return str(o)


def _start(runner, canceled, name):
    """준비 확인과 서보 켜기(aab4_wok.play 와 같음)."""
    if canceled():
        return 'CANCELED'
    why = joint_motion.check_ready(runner)
    if why:
        return why
    with runner.lock:
        if canceled():
            return 'CANCELED'
        runner.record_stage('focus', sdk=runner.b.focus_all_servos(), motion=name)
    return ''


def run(runner, canceled, feedback, steps) -> str:
    """MOTION_TRANSFER_PLATE 실행 틀: 시작 확인 → steps(Transfer) → 'OK' 또는 멈춘 이유.

    Args:
        runner: cook_arm_driver.JobRunner.
        canceled: 멈춰야 하면 True 를 돌려주는 함수.
        feedback: (단계 이름, 진행률) 을 받는 함수.
        steps: Transfer 를 robot 으로 받아 단계를 차례로 부르는 함수(aa1f_motions.transfer_plate).

    Returns:
        'OK' 또는 멈춘 이유. 시작은 초기 자세 POSE_TRAY_OBS 에서만(ENTRY_TOL 도 안).
    """
    if not arm_vision.available():
        return 'AA1F_VISION_UNAVAILABLE: OpenCV(cv2) 없음'
    why = _start(runner, canceled, 'transfer_plate')
    if why:
        return why
    q = runner.read_angles()
    if q is None:
        return 'ARM_OFFLINE'
    off = max(abs(a - b) for a, b in zip(q, M.POSE_TRAY_OBS))
    job = Transfer(runner, canceled, feedback, arm_vision)
    try:
        # [수정 2026-12-23] 접시를 든 채 멈춰 있었으면 그 자리에서 이어 감
        if not job.holding() and off > M.ENTRY_TOL:
            return f'ENTRY_MISMATCH {off:.1f}deg: 먼저 MOTION_TRAY_OBS'
        steps(job)
        job.flush()
        job.log(step='done', total_s=round(time.monotonic() - job.t0, 1), place_fail=job.place_fail)
        return job.place_fail or 'OK'   # 마스터는 'OK' 만 성공으로 봄
    except Stop as s:
        job.log(step='stop', why=str(s))
        return job.stopped(str(s))       # [수정 2026-12-23] 빈손이면 0 자세로
    finally:
        job.close()


def play_tray_obs(runner, canceled, feedback, speed=None) -> str:
    """MOTION_TRAY_OBS: 지금 자세에서 초기(기본) 자세 TRAY_OBS 로 가서 그리퍼를 엶(카메라 안 씀)."""
    why = _start(runner, canceled, 'tray_obs')
    if why:
        return why
    job = Transfer(runner, canceled, feedback)
    try:
        feedback('tray_obs', 0.0)
        # [수정 2026-12-23] 결정 1: 접시를 들고 있으면 기울이지도 열지도 않음. 다음 단계(접시 옮기기)가 이어서 놓음
        if job.holding():
            job.log(step='tray_obs_skip', why=HOLDING)
        else:
            job.goto_tray_obs()
        feedback('tray_obs', 1.0)
        return 'OK'
    except Stop as s:
        job.log(step='stop', why=str(s))
        return str(s)
    finally:
        job.close()


def play_rest(runner, canceled, feedback, speed=None) -> str:
    """[수정 2026-12-21] MOTION_REST: 지금 자세에서 0 자세(POSE_REST)로 가서 그리퍼를 엶(카메라 안 씀)."""
    why = _start(runner, canceled, 'rest')
    if why:
        return why
    job = Transfer(runner, canceled, feedback)
    try:
        feedback('rest', 0.0)
        job.rest()
        feedback('rest', 1.0)
        return 'OK'
    except Stop as s:
        job.log(step='stop', why=str(s))
        return str(s)
    finally:
        job.close()


def _start_fold(runner, canceled, name):
    """[추가 2026-12-24] 접기·펴기 시작: 예전 serving_arm_driver 처럼 전원·움직임으로 거절하지 않고 서보 전원을 켬."""
    if canceled():
        return 'CANCELED'
    if runner.read_angles() is None:
        return 'ARM_OFFLINE'
    with runner.lock:
        if canceled():
            return 'CANCELED'
        runner.b.power_on()
        runner.record_stage('focus', sdk=runner.b.focus_all_servos(), motion=name)
    return ''


def play_fold(runner, canceled, feedback, speed=None, fold=True, via=None) -> str:
    """[추가 2026-12-24] MOTION_FOLD: 주행용 접은 자세(POSE_FOLD)로. fold=False(MOTION_STAND): 0도로(카메라 안 씀).

    via: 회수·반납 자리 표시 자세. 있으면 0도 → via → 0도 를 지난 뒤 접음(예전 serving_arm.yaml).
    """
    why = _start_fold(runner, canceled, 'fold' if fold else 'stand')
    if why:
        return why
    job = Transfer(runner, canceled, feedback)
    try:
        feedback('fold', 0.0)
        if via is not None:
            job.fold(False)
            job.raw('dishes', via, one=True)
            job.raw('dishes_back', M.POSE_STAND, one=True)
        job.fold(fold)
        feedback('fold', 1.0)
        return 'OK'
    except Stop as s:
        job.log(step='stop', why=str(s))
        return str(s)
    finally:
        job.close()
