"""크랭크 웍질 궤적 생성(웍 팔): 화구 위치와 손잡이 방향을 받아 관절값을 만든다.

팀 저장소 roscamp-repo-1 main 1e99ced 의 tools/jetcobot_motion_player/
sources/make_toss_크랭크스냅_1.2초_20261127.py(읽기만 함)의 크랭크 공식과
값을 frybot 코드로 다시 구현했습니다(기획 3.2·3.3절, 정정 3).
  - 웍은 손목 꽂이 공구(37 mm)로 손목 끝판에 고정. 소켓 윗면 = 웍 좌표
    (82, 0, 32) mm, 웍 → 끝판 변환 = 회전 diag(1, -1, -1), 위치
    (82, 0, 32 + 37) mm
  - 웍 자세(d, h, t): 소켓 윗면을 중심으로 손잡이 방향(u)으로 d, 위로 h
    옮기고 손잡이 축 둘레(y)로 t 만큼 기울임
  - 크랭크: 손잡이 끝 C 가 반지름 CR_R 원을 돌고 손잡이가 고정 지지점 P 를
    지나 미끄러짐. 소켓 S = C 에서 손잡이를 따라 CR_LS. 튕기는 반 바퀴를
    SNAP 만큼 빠르게. 주기 1.2초, 20 Hz
  - 화구에 닿지 않게 전체를 띄우는 높이: 팀 clearance.gap 은 사본에 없어
    웍 겉면 표본점과 화구 링 윗면의 높이 차로 근사(1 mm 이상)
  - IK: 팀은 scipy BFGS, frybot 은 kinematics.ArmModel.ik(위치 + 두 축).
    URDF 도 팀(J2 높이 0.13156 m)과 다른 frybot_description(0.13956 m)
좌표·길이는 웍 팔 밑동 좌표, 내부 계산은 팀 코드처럼 mm.
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 1단계(정정 3)의 웍질 생성

import dataclasses
import math

import numpy as np

from frybot_arm.kinematics import ArmModel

# 팀 생성 코드의 값(mm, 초)
TOOL = 37.0                      # 공구 길이(원판 4 + 목 30 + 꽂이 판 3)
SOCKET = (82.0, 0.0, 32.0)       # 웍 좌표의 소켓 윗면
TABLE_Z = -10.0                  # 밑동 좌표의 조리대 면(받침 10 mm)
WOK_LIFT = 10.06                 # 조리대에서 웍 바닥까지(화구에 얹힘)
# [수정 2026-12-01] 작업 지시 24 arm B-5: 팔꿈치 방향 고정(J3 음수) 범위를 한
# 곳에(웍질 생성 두 곳과 cook_cell 이 씀. cook_cell.yaml 의 ik_j3_range_deg
# 는 Choreographer 가 읽으며 같은 값이어야 함)
J3_RANGE_DEG = (-150.0, -5.0)
PERIOD, HZ = 1.2, 20
CR_R, CR_LC, CR_LP, CR_LS = 25.0, 100.0, 40.0, 42.0
SNAP = 0.6
TH0 = math.pi / 2                # 시작 위상(맨 아래, 앞으로 밀기 직전)
# 웍 겉면(바닥 반지름 19, 테두리 72, 깊이 32 mm) 근사 표본
_WOK_R0, _WOK_R1, _WOK_D = 19.0, 72.0, 32.0


def _h(rot: np.ndarray, p) -> np.ndarray:
    """회전과 위치로 4x4."""
    m = np.eye(4)
    m[:3, :3] = rot
    m[:3, 3] = p
    return m


def _rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


# 웍 → 끝판(플랜지)
T_WF = _h(np.diag([1.0, -1.0, -1.0]), [SOCKET[0], 0.0, SOCKET[2] + TOOL])


def crank_xyz(th: float) -> tuple[np.ndarray, float]:
    """크랭크 각 th 에서 소켓 S(손잡이 쪽 x, 위 z, mm)와 기울기(rad)."""
    p = np.array([CR_LP, 0.0])
    c = np.array([CR_LP + CR_LC + CR_R * math.cos(th), CR_R * math.sin(th)])
    e = (c - p) / np.linalg.norm(c - p)
    s = c - CR_LS * e
    return s, -math.atan2(e[1], e[0])


def snap(s: float) -> float:
    """튕기는 반 바퀴를 빠르게(팀 코드 snap)."""
    return s + SNAP * math.sin(s - 1.5 * math.pi)


_TH = np.linspace(0, 2 * math.pi, 48, endpoint=False)
_S = np.array([crank_xyz(t)[0] for t in _TH])
_XC, _ZMIN = float(_S[:, 0].mean()), float(_S[:, 1].min())


@dataclasses.dataclass
class Toss:
    """웍질 궤적(도, 0.05초 간격).

    Attributes:
        start: 화구 위 시작 자세(웍을 화구에 얹은 자세).
        ramp_in: 시작 자세 → 크랭크 시작점(1초, 20점).
        cycle: 한 주기(1.2초, 24점, 크랭크 시작점에서 끝남).
        ramp_out: 크랭크 시작점 → 시작 자세(1초, 20점).
        max_err_mm: IK 위치 오차 최대.
        max_axis_deg: IK 축 오차 최대.
        ok: 모든 점의 IK 가 성공했는지.
        dt: 점 사이 시간(초). 크랭크는 0.05, 두 자세 왕복은 반 주기.
    """

    start: tuple
    ramp_in: list
    cycle: list
    ramp_out: list
    # [수정 2026-12-01] 작업 지시 24 arm A-13 삭제: lift_mm(쓰기만 함)
    max_err_mm: float
    max_axis_deg: float
    ok: bool
    dt: float = 1.0 / HZ


class TossMaker:
    """화구 위치·손잡이 방향마다 크랭크 웍질을 만든다."""

    def __init__(self, model: ArmModel | None = None,
                 burner_inner_mm: float = 44.0,
                 burner_outer_mm: float = 68.0,
                 burner_height_mm: float = 22.0) -> None:
        """화구 치수를 받고 웍 겉면 표본을 만든다.

        Args:
            model: 기구학 모델.
            burner_inner_mm: 화구 링 안 반지름.
            burner_outer_mm: 화구 링 바깥 반지름.
            burner_height_mm: 화구 높이(조리대에서).
        """
        self.model = model or ArmModel()
        self.ring = (burner_inner_mm, burner_outer_mm,
                     TABLE_Z + burner_height_mm)
        # 웍 좌표의 겉면 표본(벽 3단 + 바닥)
        pts = []
        for k in np.linspace(0.0, 1.0, 9):
            r = _WOK_R0 + (_WOK_R1 - _WOK_R0) * k
            for a in np.linspace(0, 2 * math.pi, 24, endpoint=False):
                pts.append([r * math.cos(a), r * math.sin(a), _WOK_D * k])
        self._wok_pts = np.array(pts)

    def wok_pose(self, w, th: float, d: float, h: float,
                 t: float) -> np.ndarray:
        """웍 좌표계(mm) 4x4: 팀 코드 wok_pose."""
        u = np.array([math.cos(th), math.sin(th), 0.0])
        sock_z = TABLE_Z + WOK_LIFT + SOCKET[2]
        sc = np.array([w[0], w[1], sock_z]) + SOCKET[0] * u
        return (_h(np.eye(3), sc + u * d + [0.0, 0.0, h])
                @ _h(_rz(th) @ _ry(t), [0.0, 0.0, 0.0])
                @ _h(np.eye(3), [-SOCKET[0], 0.0, -SOCKET[2]]))

    def gap(self, wok: np.ndarray, w) -> float:
        """웍 겉면과 화구 링 윗면의 높이 차 최소(mm, 링 위 점만)."""
        p = (wok[:3, :3] @ self._wok_pts.T).T + wok[:3, 3]
        r = np.hypot(p[:, 0] - w[0], p[:, 1] - w[1])
        rin, rout, top = self.ring
        on = (r >= rin - 2.0) & (r <= rout + 2.0)
        if not on.any():
            return math.inf
        return float(np.min(p[on, 2] - top))

    def crank_pose(self, th: float, dz: float) -> tuple[float, float, float]:
        """크랭크 각의 웍 자세 (d, h, t)."""
        s, t = crank_xyz(th)
        return s[0] - _XC, dz + s[1] - _ZMIN, t

    # [수정 2026-12-01] 작업 지시 24 arm A-11 삭제: make·make_simple·_start 의
    # seed
    # 인자(호출 3곳 모두 안 줌)
    def make(self, burner_xy, handle_deg: float) -> Toss:
        """한 화구 위치·손잡이 방향의 웍질을 만든다.

        Args:
            burner_xy: 화구 중심(웍 팔 밑동 좌표, m).
            handle_deg: 웍 중심 → 소켓 방향(웍 팔 밑동 좌표, 도).

        Returns:
            Toss.
        """
        w = np.array(burner_xy, dtype=float) * 1000.0
        th = math.radians(handle_deg)
        dz = max(0.0, max(1.0 - self.gap(self.wok_pose(
            w, th, *self.crank_pose(t, 0.0)), w) for t in _TH))
        ramp = [(1 - math.cos(math.pi * k / HZ)) / 2 for k in range(HZ + 1)]
        p0 = np.array(self.crank_pose(TH0, dz))
        n = int(round(PERIOD * HZ))
        poses = [tuple(p0 * k) for k in ramp]
        poses += [self.crank_pose(snap(TH0 + 2 * math.pi * i / n), dz)
                  for i in range(1, n + 1)]
        poses += [tuple(p0 * k) for k in ramp[::-1][1:]]
        ranges = [(-180.0, 180.0)] * 6
        ranges[2] = J3_RANGE_DEG
        qs, errs, axes, ok = [], [], [], True
        prev = None
        for i, (d, h, t) in enumerate(poses):
            tf = self.wok_pose(w, th, d, h, t) @ T_WF
            pos = tf[:3, 3] / 1000.0
            if i == 0:
                res = self._start(pos, tf, ranges)
            else:
                res = self.model.ik(pos, axis=tf[:3, 2], axis2=tf[:3, 0],
                                    seeds=[prev], ranges=ranges,
                                    max_starts=2)
            prev = res.q_deg
            qs.append(tuple(res.q_deg))
            errs.append(res.pos_err * 1000.0)
            axes.append(res.axis_err_deg)
            ok = ok and res.ok
        # 끝 점은 시작 점과 같은 웍 자세라 IK 오차(0.1도 안)를 없애려고
        # 시작 자세를 그대로 씀(반복해도 어긋나지 않게)
        qs[-1] = qs[0]
        return Toss(start=qs[0], ramp_in=qs[1:HZ + 1],
                    cycle=qs[HZ + 1:HZ + 1 + n],
                    ramp_out=qs[HZ + 1 + n:],
                    max_err_mm=max(errs), max_axis_deg=max(axes), ok=ok)

    def make_simple(self, burner_xy, handle_deg: float,
                    amplitude: float = 0.6) -> Toss:
        """간략 웍질: 크랭크의 밀기·당기기 두 자세를 반 주기씩 왕복.

        크랭크 공식에서 웍이 가장 앞으로 나간 자세(밀기)와 가장 뒤로 온
        자세(당기기)를 골라 앞뒤 거리와 기울기를 amplitude 배로 줄임.
        주기는 1.2초(두 자세 각 0.6초) 그대로. 실물이 빠른 왕복을 따라가지
        못한다는 팀 기록(Confluence 31)에 따라 정정 4 에서 줄임.

        Args:
            burner_xy: 화구 중심(웍 팔 밑동 좌표, m).
            handle_deg: 웍 중심 → 소켓 방향(웍 팔 밑동 좌표, 도).
            amplitude: 앞뒤 거리·기울기 배율(0..1).

        Returns:
            Toss(cycle = [밀기, 당기기], ramp_out = [시작 자세],
            dt = 0.6초).
        """
        w = np.array(burner_xy, dtype=float) * 1000.0
        th = math.radians(handle_deg)
        crank = [self.crank_pose(snap(t), 0.0) for t in _TH]
        push = max(crank, key=lambda p: p[0])
        pull = min(crank, key=lambda p: p[0])
        poses = [(0.0, 0.0, 0.0)]
        for d, h, t in (push, pull):
            poses.append((d * amplitude, h, t * amplitude))
        dz = max(0.0, max(1.0 - self.gap(self.wok_pose(w, th, *p), w)
                          for p in poses[1:]))
        poses = [poses[0]] + [(d, h + dz, t) for d, h, t in poses[1:]]
        ranges = [(-180.0, 180.0)] * 6
        ranges[2] = J3_RANGE_DEG
        qs, errs, axes, ok = [], [], [], True
        for i, (d, h, t) in enumerate(poses):
            tf = self.wok_pose(w, th, d, h, t) @ T_WF
            pos = tf[:3, 3] / 1000.0
            if i == 0:
                res = self._start(pos, tf, ranges)
            else:
                res = self.model.ik(pos, axis=tf[:3, 2], axis2=tf[:3, 0],
                                    seeds=[qs[-1]], ranges=ranges)
            qs.append(tuple(res.q_deg))
            errs.append(res.pos_err * 1000.0)
            axes.append(res.axis_err_deg)
            ok = ok and res.ok
        return Toss(start=qs[0], ramp_in=[], cycle=qs[1:3],
                    ramp_out=[qs[0]], max_err_mm=max(errs),
                    max_axis_deg=max(axes), ok=ok, dt=PERIOD / 2)

    def _start(self, pos, tf, ranges):
        """시작 자세: 여러 시작값 중 성공한 해 가운데 관절 여유가 큰 것."""
        m = self.model
        seeds = [
            (-50, -55, -85, 50, 0, 0), (-30, -40, -100, 50, 0, 0),
            (0, -40, -100, 50, 0, 0), (30, -40, -100, 50, 0, 0),
            (60, -50, -90, 50, 0, 0), (-90, -50, -90, 50, 0, 0),
            (90, -50, -90, 50, 0, 0)]
        best = None
        for s in seeds:
            r = m.ik(pos, axis=tf[:3, 2], axis2=tf[:3, 0], seeds=[s],
                     ranges=ranges, max_starts=1)
            key = (r.ok, m.limit_margin(r.q_deg) if r.ok else -r.pos_err)
            if best is None or key > best[0]:
                best = (key, r)
        return best[1]


def interpolate_motion(q0, q1, sec: float = 5.5) -> list[tuple]:
    """두 자세 사이 관절 공간 보간(0.05초 간격, 코사인 가감속).

    팀의 동작 1·3(MoveIt 경로) 대신 쓰는 단순 이동입니다.

    Args:
        q0: 시작 관절값(도).
        q1: 끝 관절값(도).
        sec: 걸리는 시간(초).

    Returns:
        관절값 목록(q0 포함, q1 로 끝남).
    """
    n = int(round(sec * HZ))
    out = []
    for i in range(n + 1):
        k = (1 - math.cos(math.pi * i / n)) / 2
        out.append(tuple(a + (b - a) * k for a, b in zip(q0, q1,
                                                       strict=True)))
    return out
