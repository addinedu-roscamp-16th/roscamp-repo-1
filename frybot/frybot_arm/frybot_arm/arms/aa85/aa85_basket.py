"""aa85 튀김 바구니 잡기: 관측 자세에서 AprilTag 24 를 보고 바구니가 옮겨진 만큼 따라가서 잡기.

[신규 2026-12-18] aa85 탭: PC 실험(experiments/aa85_fry/tag_grasp.py, 2026-12-18 실물 확인)을
팀 구동부 위로 옮김. 전체 순서는 aa85_motions.cook_fried_chicken(robot) 에 원본처럼 한 줄씩
적혀 있고(robot = 이 모듈의 Basket), ROS 작업 MOTION_COOK_FRIED_CHICKEN(named_motions:=true)
으로 실행된다(joint_motion.tracks_for).

실물 확인(2026-12-18, 사용자 "너무 잘 잡혔어"):
  - 기준 위치의 바구니: FRY_2 → 위 → 수직으로 내려감 → FRY_3 → 잡기(FRY_4) → 닫기, 그리퍼 13
  - 옆으로 19.1 mm 옮긴 바구니: 같은 순서를 태그로 옮겨서, 그리퍼 14
방법:
  1. see_basket: 관측 자세(FRY_2)에서 사진 → 태그 24 중심 픽셀의 시선을 기준 높이(z_plane)의
     수평면과 만나게 해서 위치를 구함 → 기준(hit)과의 차이 (dx, dy) = 바구니 이동량.
     태그 3차원 자세(solvePnP)는 같은 바구니에서도 깊이가 수 mm 흔들려서(21 이 7.7 mm 달라짐)
     쓰지 않음. 바구니는 튀김기 바닥에서 옆으로만 움직인다고 봄(회전은 따라가지 않음).
  2. see_basket 뒤 그리퍼를 닫을 때까지의 moveJ(q, back, up, near): 고정값 q 의 그리퍼 끝(TCP)을
     바구니 이동량만큼, 그리고
     손 방향의 수평 성분으로 back mm 뒤·up mm 위로 옮긴 자리를 IK 로 풀어 감(방향은 q 그대로,
     J4 는 J4_MAX 이하: 구동부 한계 145). 21 부근은 J4 가 한계라 손 방향이 2 도쯤 덜 맞을 수 있음.
카메라 위치는 플랜지 좌표계로 둠(정확한 외부 보정 없음). 기준과 실행에 같은 가정을 쓰므로
바구니가 옮겨진 만큼만 오차가 생김(19 mm 이동에서 잡기 성공).
보정값: arm_data/cook_arm_a/calib.json (카메라 주소, 내부 파라미터, 태그, 도구점, 바구니 기준).
  3. 그리퍼를 닫은 뒤 moveJ 가 들어 올리기·털기 자세(aa85_motions.FROM_GRASP: 4·5·7·17)면, 그 자세가
     원래 잡기 자세(calib basket.lift_ref_q = FRY_4 의 원래 값)에서 움직인 양(위치 차이 + 회전)을 실제로 잡은
     자리에 더해서 감. 받침대·바구니가 옮겨져도 같은 들어 올리기·털기가 됨. 19 부터는 고정값.
그리퍼: 구동부 grip_step 은 실물 닫기를 늘 GRIPPER_UNCONFIRMED 로 돌려줌(빈 닫힘과 파지를 구분할
근거 없음). 바구니 잡기에서는 닫힌 값을 읽어 GRIP_HELD 범위면 잡은 것으로 보고 계속함
(2026-12-18: 빈 닫힘 10, 손잡이 13·14). 범위 밖이면 BASKET_NOT_HELD 로 멈춤.
기록: FRYBOT_AA85_STATE(기본 ~/.local/state/frybot/aa85)의 basket.jsonl, last/ 사진.

[추가 2026-12-18] 같은 실행기(Basket)에 PC 에서 실물 확인한 두 단계를 더함(판단은 aa85_vision):
  4. wait_cooked: 관측 자세에서 바구니 안에 연어색(생) 조각이 하나라도 있으면 wait_s 초마다 다시 보며
     기다림. 모두 튀긴 색이면 계속. 태그·바구니가 연속 miss_max 번 안 보이거나 비었으면 멈춤.
  5. pick_plate_camera: 치킨 뒷부분의 고정값 접시 잡기(교시 자세 23 -> 24 -> 닫기·열기·닫기 -> 23)를 대신함
     (PC experiments/aa85_d17/full_cycle.py, 2026-12-18 치킨 순서 안에서 실물 성공 2 번):
     팔 세우기 -> 접시 관측 자세(calib plate.obs_q) -> 검은 테두리로 접시 있는 홈 -> 그 홈의 잡기 관절값
     24 mm 위 -> 12 mm 위(손목 카메라로 옆 오차 4 mm 안까지 맞춤) -> 잡는 높이(오차·높이가 허용 안일 때까지
     다시 내려가기, 닫을 때 밀림 만큼 +0.6 mm 앞을 목표) -> 닫기(35) -> 닫은 뒤 다시 확인(1.5 mm) -> 30 mm 들기 -> 밀림 2 mm 안 확인.
     안 되면 24 mm 위로 올라가 관측 자세로 가서 멈춤(PLATE_*). 성공한 잡기 관절값은 STATE/plate_known.json.
     [12-18] 사용자 순서(12-15): 관측에서 본 접시는 숫자 순서대로 다 쓰고(STATE/plate_queue.json, 그동안 관측 사진
     안 찍음), 다 쓰면 다시 관측. MOTION_PICK_PLATE 도 이것(aa85_motions.pick_plate).
카메라: 사진을 못 받으면(송신기 재시작·USB 끊김) 받을 때까지 계속 다시 시도(사용자 12-18, 취소로만 멈춤).
"""
import json
import time
from pathlib import Path

import numpy as np

from frybot_arm.vision import aa85_vision
from frybot_arm.vision import arm_vision
from frybot_arm.core import joint_motion
from frybot_arm.arms.aa85.aa85_live import Live, STATE, Stop
from frybot_arm.arms.aa85.aa85_live import run as live_run
from frybot_arm.kinematics.team_kinematics import ArmModel

HERE = Path(__file__).resolve().parent
ARM_ID = 'cook_arm_a'
ARM = ArmModel(str(HERE.parents[1] / 'kinematics' / 'flange_chain.urdf'))  # [수정 2026-12-19] kinematics/ 로 옮김
J4_MAX = 143.0          # 구동부 관절 한계(145)보다 2 도 안쪽
# [수정 2026-12-21] 관측 자세 읽은 값이 지령과 이 각도(도) 안이면 이동량을 지령값으로 계산
OBS_CMD_TOL = 2.0
MAX_SHIFT_MM = 40.0     # 바구니 이동량이 이보다 크면 멈춤(튀김기 칸 밖이거나 다른 것을 봄)
POS_TOL_MM, ROT_TOL_DEG = 3.0, 4.0   # PC 실험: 옆 19 mm 에서 잡기 전 2.4 도, 21 2.1 도
GRIP_HELD = (12, 40)    # 닫은 뒤 읽은 값이 이 범위면 손잡이를 쥔 것으로 봄
# [수정 2026-12-21] 10:26 에 하한을 11 로 낮췄다가 되돌림: C0004 에서 10(빈 닫힘)이 나와 판정이 아니라
# 잡는 위치(see_basket 앞뒤 이동량)가 문제였음. 판정은 12-18 실물 값(빈 10, 손잡이 13·14) 그대로


def _cal():
    return arm_vision.calib(ARM_ID)


def flange(q):
    """플랜지 자세(4x4, mm)."""
    t = np.array(ARM.flange(list(q)), float)
    t[:3, 3] *= 1000
    return t


def tcp(q, tool):
    """그리퍼 끝(TCP) 자세(4x4, mm): 플랜지 + 도구점."""
    t = flange(q)
    t[:3, 3] = t[:3, :3] @ np.asarray(tool, float) + t[:3, 3]
    return t


def find_tag(img, tag_id):
    """태그 중심 픽셀(x, y) 또는 None. 빛 반사로 못 찾으면 대비를 바꾼 사본으로 다시 찾음."""
    cv2 = arm_vision.cv2
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco, 'ArucoDetector'):          # OpenCV 4.7 이상(팔 Pi)
        det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
        detect = det.detectMarkers
    else:                                            # 예전 API(개발 PC)
        def detect(x):
            return cv2.aruco.detectMarkers(x, d)
    for x in (g, cv2.createCLAHE(2.0, (8, 8)).apply(g),
              np.clip(((g / 255.0) ** 2.0) * 255, 0, 255).astype(np.uint8)):
        cs, ids, _ = detect(x)
        if ids is not None and tag_id in ids.ravel():
            c = cs[list(ids.ravel()).index(tag_id)].reshape(4, 2).astype(np.float32)
            cv2.cornerSubPix(g, c, (5, 5), (-1, -1), (3, 30, 0.01))
            return c.mean(0)
    return None


def tag_hit(q_obs, px, cal, z_plane=None):
    """관측 관절값과 태그 중심 픽셀 → 기준 높이(z_plane, 없으면 바구니 값) 수평면 위의 점(mm, 밑동 기준)."""
    cv2 = arm_vision.cv2
    K = np.array(cal['intrinsics']['K'], float)
    D = np.array(cal['intrinsics']['D'], float)
    n = cv2.undistortPoints(np.asarray(px, float).reshape(1, 1, 2), K, D).ravel()
    t = flange(q_obs)
    c = t[:3, 3]
    d = t[:3, :3] @ np.array([n[0], n[1], 1.0])
    z = cal['basket']['z_plane'] if z_plane is None else z_plane
    return c + (z - c[2]) / d[2] * d


def tag_shift(q_obs, img, cal, tag_id, ref):
    """태그가 기준(ref: z_plane·hit)에서 옮겨진 양 (dx, dy, 0) mm 또는 None(태그 없음)."""
    px = find_tag(img, tag_id)
    if px is None:
        return None
    delta = tag_hit(q_obs, px, cal, ref['z_plane']) - np.array(ref['hit'], float)
    delta[2] = 0.0
    return delta


def basket_shift(q_obs, img, cal):
    """바구니 이동량 (dx, dy, 0) mm 또는 None(태그 없음)."""
    return tag_shift(q_obs, img, cal, cal['tag']['id'], cal['basket'])


LO = np.array([a for a, _ in joint_motion.LIMITS_DEG], float) + 2.0
HI = np.minimum(np.array([b for _, b in joint_motion.LIMITS_DEG], float) - 2.0,
                [180, 180, 180, J4_MAX, 180, 180])


def _ik(pos, rot, seed, tool, w):
    """TCP 가 pos(mm), 방향이 rot 에 오도록(감쇠 최소제곱, 수치 야코비안, 한계에서 자름).

    w: 방향 오차(회전행렬 원소) 가중치. 60 = 방향까지 맞춤, 5 = 위치 우선(J4 한계에서
    방향을 조금 양보). PC 실험(scipy least_squares, 같은 가중치)과 같은 뜻.
    """
    def res(q):
        t = tcp(q, tool)
        return np.r_[t[:3, 3] - pos, w * (t[:3, :3] - rot).ravel()]
    q = np.clip(np.asarray(seed, float), LO, HI)
    r = res(q)
    lam = 1e-2
    for _ in range(200):
        J = np.empty((r.size, 6))
        for j in range(6):
            dq = np.zeros(6)
            dq[j] = 1e-3
            J[:, j] = (res(q + dq) - r) / 1e-3
        g = J.T @ r
        # 한계에 닿아 있고 더 밖으로 밀리는 관절은 이번 걸음에서 뺌(한계 위에서 나머지로 풂)
        free = ~(((q <= LO + 1e-6) & (g > 0)) | ((q >= HI - 1e-6) & (g < 0)))
        step = np.zeros(6)
        Jf = J[:, free]
        A = Jf.T @ Jf
        step[free] = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), -Jf.T @ r)
        qn = np.clip(q + step, LO, HI)
        rn = res(qn)
        if rn @ rn < r @ r:
            done = np.max(np.abs(qn - q)) < 1e-4
            q, r, lam = qn, rn, max(lam / 3, 1e-7)
            if done:
                break
        else:
            lam *= 4
            if lam > 1e6:
                break
    return q


def _err(q, pos, rot, tool):
    t = tcp(q, tool)
    pe = float(np.linalg.norm(t[:3, 3] - pos))
    re = float(np.degrees(np.arccos(np.clip((np.trace(rot.T @ t[:3, :3]) - 1) / 2, -1, 1))))
    return pe, re


def from_grasp(goal, grasp_T, cal, seed):
    """들어 올리기·털기 자세: 교시된 goal 이 원래 잡기(lift_ref_q)에서 움직인 양을 실제 잡은 자리 grasp_T 에 더함.

    위치는 밑동 기준 차이를 그대로, 방향은 밑동 기준 회전(R_goal R_ref^T)을 잡은 방향에 곱함.

    Returns:
        (관절값, 위치 오차 mm, 방향 오차 도).
    """
    tool = np.array(cal['tool_offset_flange_mm'], float)
    tr = tcp(cal['basket']['lift_ref_q'], tool)
    tg = tcp(goal, tool)
    pos = grasp_T[:3, 3] + (tg[:3, 3] - tr[:3, 3])
    rot = tg[:3, :3] @ tr[:3, :3].T @ grasp_T[:3, :3]
    q = _ik(pos, rot, seed, tool, 60.0)
    q = _ik(pos, rot, q, tool, 60.0)
    pe, re = _err(q, pos, rot, tool)
    return q, pe, re


def solve(q_ref, shift, back, up, cal, seed=None):
    """q_ref 기준으로 back mm 뒤·up mm 위의 자세를 바구니 이동량 shift 만큼 옮긴 관절값.

    PC 실험(experiments/aa85_fry/tag_grasp.py, 2026-12-18 실물 성공)과 같은 순서:
      1. 기준 바구니 위치에서의 자세 T0: q_ref 의 TCP 를 손 방향의 수평 성분으로 back mm 뒤로
         (back 이 있으면 위치 우선 w=5: 21 뒤쪽은 J4 한계라 손 방향을 7 도쯤 양보), 그 위 up mm
         (방향은 뒤로 뺀 자세 그대로).
      2. T0 를 shift 만큼 평행이동(방향 그대로)한 자리를 풂(잡기 전 B 만 w=5, 나머지 w=60).

    Returns:
        (관절값, 위치 오차 mm, T0 방향과의 차이 도).
    """
    tool = np.array(cal['tool_offset_flange_mm'], float)
    t = tcp(q_ref, tool)
    if back:
        zh = t[:3, 2].copy()
        zh[2] = 0.0
        zh /= np.linalg.norm(zh)
        pos0 = t[:3, 3] - back * zh
        q0 = _ik(pos0, t[:3, :3], q_ref, tool, 5.0)
        t = tcp(_ik(pos0, t[:3, :3], q0, tool, 5.0), tool)
    pos = t[:3, 3] + [0.0, 0.0, up] + np.asarray(shift, float)
    rot = t[:3, :3]
    w = 5.0 if back and not up else 60.0
    q = _ik(pos, rot, q_ref if seed is None else seed, tool, w)
    pe, re = _err(q, pos, rot, tool)
    return q, pe, re


class Basket(Live):
    """cook_fried_chicken(robot) 의 robot: Live + 바구니 보기·따라가기·잡은 자리 기준 들기."""

    LOG = 'basket.jsonl'

    def __init__(self, runner, canceled, feedback, speed, name='cook_fried_chicken', lift=()):
        super().__init__(runner, canceled, feedback, speed, name)
        self.cal = _cal()
        self.tool = np.array(self.cal['tool_offset_flange_mm'], float)
        self.shift = None
        self.held = None        # 태그를 보고 잡을 때 닫힌 값 범위(바구니 GRIP_HELD, 주걱 calib turner.held)
        self.lift = [list(map(float, q)) for q in lift]   # aa85_motions.FROM_GRASP
        self.grasp_T = None     # 실제 잡은 자리(TCP 목표). 닫은 뒤 FROM_GRASP 자세의 기준
        self.last_T = None
        (STATE / 'last').mkdir(exist_ok=True)

    def _solved(self, name, q, pe, re):
        self.log(step='solve', name=name, q=q, pos_err=round(pe, 2), rot_err=round(re, 2))
        if pe > POS_TOL_MM or re > ROT_TOL_DEG:
            raise Stop(f'BASKET_IK {name} {pe:.1f}mm {re:.1f}deg')
        return [float(v) for v in q]

    def target(self, goal, only=None, back=0.0, up=0.0):
        """see_basket 뒤 닫기 전: 바구니 따라감. 닫은 뒤 FROM_GRASP: 잡은 자리 기준. back/up: goal 기준 상대 이동."""
        g = [float(v) for v in goal]
        if self.grasp_T is not None and g in self.lift:
            if only or back or up:
                raise Stop('BAD_MOTION: 들어 올리기 자세에 only/back/up 을 쓸 수 없음')
            q, pe, re = from_grasp(g, self.grasp_T, self.cal, self._seed())
            return self._solved(f'lift{self.lift.index(g) + 1}', q, pe, re), f'lift{self.lift.index(g) + 1}'
        if self.shift is not None or back or up:
            if only:
                raise Stop('BAD_MOTION: 바구니·상대 이동 moveJ 에 only 를 쓸 수 없음')
            shift = self.shift if self.shift is not None else np.zeros(3)
            name = f'{"basket" if self.shift is not None else "rel"}(back={back:g},up={up:g})'
            q, pe, re = solve(g, shift, back, up, self.cal, seed=self._seed())
            q = self._solved(name, q, pe, re)
            # 잡기 자세의 목표(실측 아님: 서보 처짐과 상관없이 같은 기준). 닫은 뒤 들어 올리기의 기준
            self.last_T = tcp(q, self.tool)
            return q, name
        return super().target(goal, only, back, up)

    def gripper_open(self):
        super().gripper_open()
        self.grasp_T = None

    def gripper_close(self, held=None):
        """닫기. 바구니를 잡는 닫기(see_basket 뒤)는 GRIP_HELD 범위여야 계속(아니면 NOT_HELD)."""
        basket = self.shift is not None
        g = super().gripper_close(self.held if basket and held is None else held)
        if basket:
            self.grasp_T = self.last_T
        self.shift = None
        return g

    def see_basket(self, tries=3, q_cmd=None):
        """관측 자세에서 태그 24 로 바구니 이동량을 잼(그 자리에서, 움직이지 않음).

        [수정 2026-12-21] q_cmd: 관측 자세 지령값(FRY_2). 읽은 값이 지령과 OBS_CMD_TOL 도 안이면
        이동량을 지령값으로 계산. 튀김 C0003·C0004(10:24·10:28): 읽은 J2·J5 가 지령과 0.7° 달라
        앞뒤(x) 이동량이 -7 mm 로 나와 손잡이 앞에서 닫음(그리퍼 11·10). 같은 사진을 지령값으로
        계산하면 [0.5, 5.3] mm 이고 사진의 태그 세로 위치도 기준과 같음(aa85 탭 확인).
        """
        self._see_tag('basket', 'BASKET', self.cal['tag']['id'], self.cal['basket'], GRIP_HELD, tries,
                      q_cmd=q_cmd)

    def see_turner(self, tries=3):
        """[2026-12-18] POSE_5 에서 주걱 받침의 태그 23 으로 받침 이동량을 잼. 이 뒤 닫기 전까지 moveJ 는 그만큼 옮겨서 감."""
        tu = self.cal['turner']
        held = tuple(tu['held']) if tu.get('held') else None
        self._see_tag('turner', 'TURNER', int(tu['tag_id']), tu, held, tries)

    def _see_tag(self, name, code, tag_id, ref, held, tries, q_cmd=None):
        self.flush()
        self.last = self._read()
        q_obs = self.last
        # [수정 2026-12-21] 지령값이 있고 읽은 값과 가까우면 이동량은 지령값으로(읽기 오차 0.7° → x 7 mm)
        if q_cmd is not None and np.max(np.abs(np.asarray(q_cmd, float)
                                               - np.asarray(self.last, float))) <= OBS_CMD_TOL:
            q_obs = list(map(float, q_cmd))
        self.n += 1
        self.fb(f'{self.n}:see_{name}', 0.0)
        err = None
        for k in range(tries + 2):
            img = self._snap(f'{name}_{k}')
            d = tag_shift(q_obs, img, self.cal, tag_id, ref)
            if d is not None:
                break
            err = 'no tag'
            if self.r._pause(0.5, self.canceled):
                raise Stop('CANCELED')
        else:
            raise Stop(f'{code}_TAG_NOT_FOUND: {err}')
        self.log(step=f'see_{name}', q=self.last, q_obs=q_obs, shift=d)
        if float(np.linalg.norm(d)) > MAX_SHIFT_MM:
            raise Stop(f'{code}_OUT_OF_RANGE {d[0]:.0f},{d[1]:.0f} mm')
        self.shift = d
        self.held = held

    # ---- 카메라 ----
    def _snap(self, name=None):
        """손목 카메라 사진. 못 받으면 받을 때까지 계속 다시 시도(취소로만 멈춤)."""
        host, port = arm_vision.camera(ARM_ID, self.cal)
        k = 0
        while True:
            self._check()
            try:
                img = arm_vision.snap(host, port)
                break
            except Exception as e:   # noqa: BLE001  송신기 재시작·USB 끊김
                k += 1
                if k == 1 or k % 10 == 0:
                    self.log(step='camera_retry', n=k, why=str(e)[:80])
                    self.fb(f'{self.n}:camera_retry', 0.0)
                if self.r._pause(min(3.0, 0.5 + 0.5 * k), self.canceled):
                    raise Stop('CANCELED') from None
        if name:
            arm_vision.imwrite(STATE / 'last' / f'{name}.png', img)
        return img

    # ---- 생닭 대기 ----
    def wait_cooked(self):
        """관측 자세에서 바구니 안에 생(연어색) 조각이 없어질 때까지 기다림(그 자리에서)."""
        self.flush()
        ck = self.cal['cook']
        self.n += 1
        label = f'{self.n}:wait_cooked'
        n = miss = 0
        while True:
            n += 1
            self.fb(label, 0.0)
            state, info = aa85_vision.cook_state(self._snap(f'cook_{n % 3}'), self.cal)
            self.log(step='cook_check', n=n, state=state,
                     items=[(it['state'], it['hue']) for it in info.get('items', [])],
                     raw_blob=info.get('raw_blob'))
            if state == 'cooked':
                return
            if state != 'raw':                  # no_tag·roi_out·no_basket·empty: 반사로 한 장씩 놓칠 수 있음
                miss += 1
                if miss >= ck['miss_max']:
                    raise Stop(f'COOK_CHECK_FAILED {state}')
                pause = 0.5
            else:
                miss = 0
                pause = float(ck['wait_s'])
            if self.r._pause(pause, self.canceled):
                raise Stop('CANCELED')

    # ---- 카메라 접시 잡기 ----
    def _shift(self, q, d):
        """q 의 TCP 를 밑동 기준 d(mm) 만큼 옮긴 관절값(방향 그대로)."""
        t = tcp(q, self.tool)
        pos = t[:3, 3] + np.asarray(d, float)
        q2 = _ik(pos, t[:3, :3], q, self.tool, 60.0)
        q2 = _ik(pos, t[:3, :3], q2, self.tool, 60.0)
        pe, re = _err(q2, pos, t[:3, :3], self.tool)
        if pe > 0.5 or re > 0.5:
            raise Stop(f'PLATE_IK {pe:.1f}mm {re:.1f}deg')
        return [round(float(v), 3) for v in q2]

    def _turn(self, q, deg):
        """q 를 자기 TCP 의 공구 z 축으로 deg 만큼 돌린 관절값(TCP 위치 그대로)."""
        t = tcp(q, self.tool)
        c, sn = np.cos(np.radians(deg)), np.sin(np.radians(deg))
        rot = t[:3, :3] @ np.array([[c, -sn, 0.], [sn, c, 0.], [0., 0., 1.]])
        q2 = _ik(t[:3, 3], rot, q, self.tool, 60.0)
        q2 = _ik(t[:3, 3], rot, q2, self.tool, 60.0)
        pe, re = _err(q2, t[:3, 3], rot, self.tool)
        if pe > 0.5 or re > 0.5:
            raise Stop(f'PLATE_IK {pe:.1f}mm {re:.1f}deg')
        return [round(float(v), 3) for v in q2]

    def _meas(self, name, n=2, abs_top=False):
        """잡기 높이 근처에서 n 장이 테두리를 찾을 때까지(최대 n+2 장) -> (e mm, s, angle) 평균 또는 None."""
        vs = []
        for i in range(n + 2):
            v = aa85_vision.plate_look(self._snap(f'plate_{name}_{i}'), self.cal, abs_top)
            if v:
                vs.append(v)
            if len(vs) == n:
                break
        if len(vs) < n:
            self.log(step='plate_look', name=name, found=len(vs))
            return None
        e = np.mean([v['e'] for v in vs], 0)
        s = float(np.mean([v['s'] for v in vs]))
        a = float(np.mean([v['angle'] for v in vs]))
        self.log(step='plate_look', name=name, err_mm=e, scale=round(s, 3), angle=round(a, 2))
        return e, s, a

    def _known(self):
        k = dict(self.cal['plate']['known_grasp'])
        f = STATE / 'plate_known.json'
        if f.exists():
            k.update(json.loads(f.read_text(encoding='utf-8')))
        return k

    def _plate_stop(self, why, qg):
        """위로 24 mm -> 관측 자세 -> 멈춤(PC full_cycle up_and_stop)."""
        self.log(step='plate_stop', why=why)
        self._go([self._shift(qg, [0, 0, 24])], 1.0, 'plate_up')
        self._go([self.cal['plate']['obs_q']], 1.0, 'plate_obs')
        raise Stop(f'PLATE_{why}')

    def _plate_close(self, pc):
        g = self._grip(pc['close_value'])
        if g is None:
            st = joint_motion.gripper_state(self.r, self.canceled)
            g = st.get('value') if st.get('valid') else None
        self.log(step='plate_close', grip=g)
        return g is not None and pc['held'][0] <= g <= pc['held'][1]

    def pick_plate_camera(self, home=None, wait_s=180.0):
        """접시 관측 -> 접시 있는 홈 -> 손목 카메라로 맞추며 내려가 닫기 -> 30 mm 들기(모듈 설명 5).

        home: 팔을 세울 때 쓰는 홈 자세(aa85_motions.POSE_1). 끝나면 접시를 든 채 들어 올린 자리.
        """
        self.flush()
        pc = self.cal['plate']
        obs = [float(v) for v in pc['obs_q']]
        q = self._read()
        pts = []
        if home is not None and np.abs(np.array(q) - home).max() > 3.0:
            pts += [[q[0]] + list(home[1:5]) + [q[5]], list(home)]   # J1·J6 그대로 팔 세우기 -> 홈
        h = home if home is not None else q
        pts += [[obs[0]] + list(h[1:4]) + obs[4:], obs]               # 관측 자세 J1·J5·J6 -> 내리기
        self._go(pts, 1.0, 'plate_obs')
        self.gripper_open()
        # 1) 접시 있는 홈(사진 두 장이 같아야). [수정 2026-12-18] 사용자 순서(12-15): 한 번 본 접시는
        #    숫자 순서대로 다 쓰고(관측 자세는 지나가기만), 다 쓰면 다시 관측
        qf = STATE / 'plate_queue.json'
        full = json.loads(qf.read_text(encoding='utf-8')) if qf.exists() else []
        if full:
            self.log(step='plate_queue', slots=full)
        else:
            self.n += 1
            label = f'{self.n}:see_plate'
            t0 = time.monotonic()
            while True:
                self.fb(label, 0.0)
                a = aa85_vision.obs_slots(self._snap('plate_obs_0'), self.cal)
                b = aa85_vision.obs_slots(self._snap('plate_obs_1'), self.cal)
                full = sorted(set(a) & set(b))
                self.log(step='see_plate', slots=full)
                if full:
                    break
                if time.monotonic() - t0 > wait_s:
                    raise Stop('PLATE_NOT_FOUND')
                if self.r._pause(3.0, self.canceled):
                    raise Stop('CANCELED')
        # 이 홈은 잡기 성공·실패와 상관없이 쓴 것으로(실패하면 다음 번에 다음 홈 또는 다시 관측)
        qf.write_text(json.dumps(full[1:]), encoding='utf-8')
        slot = f'slot{full[0]}'
        qg = [float(v) for v in self._known()[slot]]
        # 2) 24 mm 위 -> 12 mm 위에서 옆 오차 맞추기
        self._go([self._shift(qg, [0, 0, 24])], 1.0, f'{slot}_up24')
        self._go([self._shift(qg, [0, 0, 12])], 1.0, f'{slot}_up12')
        # [수정 2026-12-18] 사용자: 접시가 돌아간 만큼 그리퍼도 돌려 잡기(예전: 4 도 넘으면 멈춤). 먼저 돌리고 옆 오차 맞추기
        prev = None
        for k in range(5):
            r = self._meas(f'a12_{k}')
            if r is None:
                self._plate_stop('NO_RIM_AT_12', qg)
            e, s, ang = r
            if abs(ang) > 12.0 or np.abs(e).max() > 15.0:
                self._plate_stop('OFF_AT_12', qg)
            if prev is not None and abs(ang) > abs(prev) + 0.5:
                self._plate_stop('TURN_WRONG_WAY', qg)
            if abs(ang) <= pc['ang_ok_deg'] and np.abs(e).max() <= 4.0:
                break
            if k == 4:
                self._plate_stop('NOT_ALIGNED_AT_12', qg)
            if abs(ang) > pc['ang_ok_deg']:
                d = float(np.clip(-ang / pc['ang_gain'], -10.0, 10.0))
                qg, prev = self._turn(qg, d), ang
                self.log(step='plate_turn', deg=round(d, 2))
            else:
                qg, prev = self._shift(qg, [-e[0], -e[1], 0]), None
            self._go([self._shift(qg, [0, 0, 12])], 1.0, f'shift12_{k}')
        self._go([qg], 1.0, 'to_grasp')

        def ok(e, s):
            return (abs(e[0]) <= pc['xtol_mm'] and abs(e[1]) <= pc['ytol_mm']
                    and pc['scale_ok'][0] <= s <= pc['scale_ok'][1])

        def redescend(name, e, s, gx=0.8):
            nonlocal qg
            dz = float(np.clip(pc['d_ref_mm'] * (1 / s - 1), -4, 4))
            q2 = self._shift(qg, [-gx * e[0], -0.5 * e[1], -0.7 * dz])
            self._go([self._shift(qg, [0, 0, 10]), self._shift(q2, [0, 0, 10]), q2], 1.0, name)
            qg = q2

        # 3) 잡는 높이: 맞을 때까지 다시 내려가기 -> 닫기 -> 닫은 뒤 확인(얕거나 치우치면 한 번 다시)
        rc = None
        for regrasp in range(2):
            for k in range(int(pc['nlook'])):
                r = self._meas(f'g{regrasp}{k}', abs_top=True)
                if r is None:
                    self._plate_stop('NO_RIM_AT_GRASP', qg)
                # [수정 2026-12-18] 닫을 때 테두리가 약 -0.6 mm 밀려서 닫기 전에는 +close_bias 를 목표로
                e = r[0] - [pc['close_bias_mm'], 0]
                if ok(e, r[1]):
                    break
                if k == int(pc['nlook']) - 1:
                    self._plate_stop('NOT_OK', qg)
                redescend(f'retry{regrasp}{k}', e, r[1])
            if not self._plate_close(pc):
                self.gripper_open()
                self._plate_stop('CLOSE_FAIL', qg)
            rc = self._meas(f'closed{regrasp}', abs_top=True)
            if rc is None:
                break
            if (abs(rc[0][0]) <= pc['xtol_closed_mm'] and rc[1] >= 0.95) or regrasp == 1:
                break
            self.log(step='regrasp', ex=round(float(rc[0][0]), 2), scale=round(rc[1], 3))
            self.gripper_open()
            redescend('regrasp', rc[0] - [pc['close_bias_mm'], 0], rc[1], gx=1.0)
        if rc is not None and (abs(rc[0][0]) > pc['xtol_closed_mm'] or rc[1] < 0.95):
            self.gripper_open()
            self._plate_stop('GRIP_NOT_CENTRED', qg)
        # 4) 들기 -> 밀림 확인
        self._go([self._shift(qg, [0, 0, pc['lift_mm']])], 1.0, 'plate_lift')
        rh = self._meas('held')
        st = joint_motion.gripper_state(self.r, self.canceled)
        g = st.get('value') if st.get('valid') else None
        slip = None if rc is None or rh is None else float(np.linalg.norm(rh[0] - rc[0]))
        self.log(step='plate_held', slot=slot, slip_mm=slip, grip=g)
        if slip is None or slip > pc['max_slip_mm'] or g is None or not pc['held'][0] <= g <= pc['held'][1]:
            self._go([qg], 1.0, 'putback')
            self.gripper_open()
            self._plate_stop('HOLD_BAD', qg)
        known = {}
        f = STATE / 'plate_known.json'
        if f.exists():
            known = json.loads(f.read_text(encoding='utf-8'))
        known[slot] = [round(v, 3) for v in qg]
        f.write_text(json.dumps(known, indent=1), encoding='utf-8')


def run(runner, canceled, feedback, speed, steps, lift=(), name='cook_fried_chicken') -> str:
    """MOTION_COOK_FRIED_CHICKEN·MOTION_PICK_PLATE·MOTION_PICK_TURNER 실행 틀(aa85_live.run + Basket)."""
    if not arm_vision.available():
        return 'AA85_VISION_UNAVAILABLE: OpenCV(cv2) 없음'
    return live_run(runner, canceled, feedback, speed, steps, name=name,
                    make=lambda r, c, f, sp, nm: Basket(r, c, f, sp, nm, lift))
