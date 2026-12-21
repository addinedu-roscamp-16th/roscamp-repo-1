"""JetCobot 280 (myCobot 280 Pi) 기구학: URDF FK, 수치 IK, 관절 한계.

ROS 없이 동작합니다. numpy 만 씁니다(이 PC 의 scipy 1.11 은 사용자
numpy 2.5 와 맞지 않아 import 가 실패하므로 쓰지 않음).

관절값은 pymycobot 과 같은 도(deg) 단위, 같은 순서·부호(J1..J6)이며
URDF 관절(rad)과 영점이 같습니다(실물 웍 기준 자세의 플랜지 위치를
기획 문서 3.1절 값과 대조해 확인).

좌표는 팔 밑동(URDF 의 g_base) 기준이며 단위는 m 입니다.
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 1단계(시뮬)의 FK·IK

import dataclasses
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

# 관절 한계(도): 팀이 웍 동작을 만들 때 쓴 값(기획 3.1절. 팀 저장소
# roscamp-repo-1 main 1e99ced tools/jetcobot_motion_player/sources/
# make_toss_크랭크스냅_1.2초_20261127.py 의 lo·hi)
TEAM_LIMITS_DEG = ((-168.0, 168.0), (-140.0, 140.0), (-150.0, 150.0),
                   (-150.0, 150.0), (-155.0, 160.0), (-180.0, 180.0))
# [수정 2026-12-01] 작업 지시 24 arm A-16 삭제: PYMYCOBOT_LIMITS_DEG(cell_check
# 의
# 참고 출력에만 쓰였음. 같은 값이 cook_arm_driver·serving_arm_driver 에 있음)
# IK 해를 한계 안쪽으로 이만큼 떨어뜨려 찾음(도). 서빙 팔 rest 자세를
# 정할 때 쓴 여유(2도)와 같음
IK_LIMIT_MARGIN_DEG = 2.0
# 위치 오차 1 m 와 같은 무게로 보는 도구 축 오차(단위 벡터 차이)의 배율
_AXIS_WEIGHT = 0.1
# 시작값에서 멀어지는 것에 대한 작은 벌점(관절 rad 당). 해가 여러 개일 때
# 앞 키프레임에 가까운 해를 고르게 함
_REG_WEIGHT = 2e-3
# 시작값 하나당 최대 반복 수
_IK_ITERS = 200
# 시작값을 주지 않았거나 주어진 시작값이 실패할 때 더 시도할 자세(도)
_DEFAULT_SEEDS = ((0, -30, -100, 40, 0, 0), (0, 30, -120, 0, 0, 0),
                  (0, 0, -90, 0, 0, 0), (-60, -20, -100, 30, 0, 0),
                  (60, -20, -100, 30, 0, 0))



# [수정 2026-12-01] 작업 지시 24 arm B-10: cook_cell.default_config_path 와
# urdf 경로 찾기에 두 벌 있던 설치 경로(ament share) 찾기를 한 곳에
def installed_share_file(package: str, rel: str) -> str:
    """설치된 패키지 share 폴더 안의 파일 경로를 찾는다.

    Args:
        package: 패키지 이름.
        rel: share 폴더 기준 상대 경로.

    Returns:
        파일이 있으면 그 경로, ament 가 없거나 패키지·파일이 없으면 ''.
    """
    try:
        from ament_index_python import packages as ament_packages
    except ImportError:
        return ''
    try:
        path = os.path.join(
            ament_packages.get_package_share_directory(package), rel)
    except ament_packages.PackageNotFoundError:
        return ''
    return path if os.path.exists(path) else ''

def default_urdf_path() -> str:
    """JetCobot 280 URDF 경로를 찾는다.

    설치된 frybot_description 을 먼저 보고, 없으면(빌드 전 단위 시험)
    소스 트리의 이웃 패키지를 본다.

    Returns:
        mycobot_280_pi.urdf 의 경로.

    Raises:
        FileNotFoundError: 두 곳 모두에 파일이 없을 때.
    """
    rel = os.path.join('jetcobot', 'mycobot_280_pi.urdf')
    # [수정 2026-12-01] 작업 지시 24 arm B-10: 설치 경로 찾기는
    # installed_share_file
    path = installed_share_file('frybot_description', rel)
    if path:
        return path
    here = os.path.dirname(os.path.realpath(__file__))
    # [수정 2026-12-19] 패키지 정리: kinematics/ 로 옮겨져 한 단계 더 올라감
    path = os.path.join(here, '..', '..', '..', 'frybot_description', rel)
    if os.path.exists(path):
        return os.path.normpath(path)
    raise FileNotFoundError(f'URDF not found: {rel}')


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF rpy(고정축 X→Y→Z) 회전 행렬을 만든다.

    Args:
        roll: x 축 회전(rad).
        pitch: y 축 회전(rad).
        yaw: z 축 회전(rad).

    Returns:
        3x3 회전 행렬.
    """
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def _rot_axis(axis: np.ndarray, angle: float) -> np.ndarray:
    """단위 축 둘레로 angle(rad) 돌리는 4x4 변환(로드리게스)."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    v = 1.0 - c
    out = np.eye(4)
    out[:3, :3] = [
        [c + x * x * v, x * y * v - z * s, x * z * v + y * s],
        [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
        [z * x * v - y * s, z * y * v + x * s, c + z * z * v]]
    return out


@dataclasses.dataclass
class _Joint:
    """URDF 관절 하나(부모 → 자식 고정 변환, 회전축)."""

    name: str
    revolute: bool
    origin: np.ndarray        # 4x4
    axis: np.ndarray          # 단위 벡터(자식 좌표)
    child: str


@dataclasses.dataclass
class IkResult:
    """역기구학 결과.

    Attributes:
        q_deg: 관절값(도) 6개.
        pos_err: 도구점 위치 오차(m).
        axis_err_deg: 도구 축 방향 오차(도). 축 목표가 없으면 0.
        ok: 위치·축 오차가 허용 범위 안이고 관절 한계 안이면 True.
    """

    q_deg: tuple
    pos_err: float
    axis_err_deg: float
    ok: bool


class ArmModel:
    """JetCobot 280 한 대의 기구학 모델(URDF 에서 읽음).

    Attributes:
        limits_deg: 관절별 (하한, 상한) 도. URDF 한계와 팀 한계
            (TEAM_LIMITS_DEG) 중 좁은 쪽.
        links: FK 가 돌려주는 프레임 이름 순서(g_base 다음부터).
    """

    def __init__(self, urdf_path: str | None = None) -> None:
        """URDF 를 읽어 관절 사슬을 만든다.

        Args:
            urdf_path: URDF 파일 경로. None 이면 default_urdf_path().
        """
        root = ET.parse(urdf_path or default_urdf_path()).getroot()
        self._joints = []
        urdf_limits = []
        for j in root.findall('joint'):
            o = j.find('origin')
            xyz = [float(v) for v in o.get('xyz').split()]
            rpy = [float(v) for v in o.get('rpy').split()]
            tf = np.eye(4)
            tf[:3, :3] = rpy_matrix(*rpy)
            tf[:3, 3] = xyz
            revolute = j.get('type') == 'revolute'
            ax = j.find('axis')
            axis = np.array([float(v) for v in ax.get('xyz').split()])
            if revolute:
                axis = axis / np.linalg.norm(axis)
                lim = j.find('limit')
                urdf_limits.append((math.degrees(float(lim.get('lower'))),
                                    math.degrees(float(lim.get('upper')))))
            self._joints.append(_Joint(j.get('name'), revolute, tf, axis,
                                       j.find('child').get('link')))
        if len(urdf_limits) != 6:
            raise ValueError(f'expected 6 revolute joints, got '
                             f'{len(urdf_limits)}')
        self.limits_deg = tuple(
            (max(u[0], p[0]), min(u[1], p[1]))
            for u, p in zip(urdf_limits, TEAM_LIMITS_DEG, strict=True))
        self.links = [j.child for j in self._joints]

    def frames(self, q_deg) -> list[np.ndarray]:
        """모든 링크 프레임의 밑동 기준 4x4 변환을 구한다.

        Args:
            q_deg: 관절값(도) 6개.

        Returns:
            self.links 순서의 4x4 행렬 목록(마지막이 플랜지 joint6_flange).
        """
        tf = np.eye(4)
        out = []
        i = 0
        for j in self._joints:
            tf = tf @ j.origin
            if j.revolute:
                tf = tf @ _rot_axis(j.axis, math.radians(q_deg[i]))
                i += 1
            out.append(tf)
        return out

    def flange(self, q_deg) -> np.ndarray:
        """플랜지(J6 끝, joint6_flange) 의 밑동 기준 4x4 변환.

        플랜지의 +z 축이 도구 방향(그리퍼가 향하는 쪽)입니다.

        Args:
            q_deg: 관절값(도) 6개.

        Returns:
            4x4 행렬.
        """
        return self.frames(q_deg)[-1]

    def within_limits(self, q_deg, margin_deg: float = 0.0) -> bool:
        """관절값이 모두 한계 안인지.

        Args:
            q_deg: 관절값(도) 6개.
            margin_deg: 한계에서 안쪽으로 둘 여유(도).

        Returns:
            모두 안이면 True.
        """
        return all(lo + margin_deg <= q <= hi - margin_deg
                   for q, (lo, hi) in zip(q_deg, self.limits_deg,
                                          strict=True))

    def limit_margin(self, q_deg) -> float:
        """관절 한계까지 가장 작은 여유(도). 한계 밖이면 음수.

        Args:
            q_deg: 관절값(도) 6개.

        Returns:
            도.
        """
        return min(min(q - lo, hi - q) for q, (lo, hi) in zip(
            q_deg, self.limits_deg, strict=True))

    def ik(self, pos, axis=None, tool=(0.0, 0.0, 0.0),
           tool_axis=(0.0, 0.0, 1.0), seeds=(), pos_tol: float = 0.005,
           axis_tol_deg: float = 3.0, ranges=None,
           max_starts: int = 0, axis2=None,
           tool_axis2=(1.0, 0.0, 0.0)) -> IkResult:
        """도구점이 pos 에, 도구 축이 axis 방향에 오도록 관절값을 찾는다.

        감쇠 최소제곱(수치 야코비안, 관절 한계에서 자름)을 여러 시작값에서
        풀고 가장 좋은 해를 고릅니다. 첫 시작값(보통 앞 키프레임의 해)으로
        성공하면 그 해를 써서 키프레임 사이 관절이 튀지 않게 합니다.

        Args:
            pos: 도구점 목표 위치(밑동 기준, m).
            axis: 도구 축 목표 방향(밑동 기준 단위 벡터). None 이면 위치만.
            tool: 플랜지 좌표에서 본 도구점 위치(m).
            tool_axis: 플랜지 좌표에서 본 도구 축(단위 벡터).
            seeds: 시작 관절값(도) 목록. 비면 기본 시작값들을 씀.
            pos_tol: 성공으로 볼 위치 오차(m).
            axis_tol_deg: 성공으로 볼 축 오차(도).
            ranges: 관절별 (하한, 상한) 도로 해 범위를 더 좁힘(예: 팔꿈치
                방향 고정). None 이면 관절 한계만.
            max_starts: 시도할 시작값 수 상한(0 이면 전부). 후보를 여럿
                훑을 때 시간을 줄임.
            axis2: 둘째 도구 축의 목표 방향(주면 자세 전체를 맞춤).
            tool_axis2: 플랜지 좌표에서 본 둘째 도구 축.

        Returns:
            IkResult.
        """
        target = np.asarray(pos, dtype=float)
        want = None if axis is None else (
            np.asarray(axis, dtype=float) / np.linalg.norm(axis))
        tool_p = np.append(np.asarray(tool, dtype=float), 1.0)
        tool_a = np.asarray(tool_axis, dtype=float)
        want2 = None if axis2 is None else (
            np.asarray(axis2, dtype=float) / np.linalg.norm(axis2))
        # [수정 2026-12-01] 작업 지시 24 arm B-7: 둘째 축을 self._axis2 에 숨겨
        # getattr 로 읽던 것을 인자(ax2)로 넘김(호출 사이 상태가 남지 않게)
        ax2 = (want2, np.asarray(tool_axis2, dtype=float))
        lo = np.array([a + IK_LIMIT_MARGIN_DEG for a, _ in self.limits_deg])
        hi = np.array([b - IK_LIMIT_MARGIN_DEG for _, b in self.limits_deg])
        if ranges is not None:
            lo = np.maximum(lo, [r[0] for r in ranges])
            hi = np.minimum(hi, [r[1] for r in ranges])
        starts = [np.asarray(s, dtype=float) for s in seeds] + [
            np.asarray(s, dtype=float) for s in _DEFAULT_SEEDS]
        if max_starts:
            starts = starts[:max_starts]
        best = None
        for k, x0 in enumerate(starts):
            q = self._solve(np.clip(x0, lo, hi), target, want, tool_p,
                            tool_a, lo, hi, ax2)
            res = self._score(q, target, want, tool_p, tool_a, pos_tol,
                              axis_tol_deg, ax2)
            # 첫 시작값(앞 키프레임 해)이 성공하면 바로 씀(관절 연속성)
            if res.ok and k == 0:
                return res
            key = (not res.ok, res.pos_err + 0.001 * res.axis_err_deg)
            if best is None or key < best[0]:
                best = (key, res)
        return best[1]

    def _residual(self, q_deg, target, want, tool_p, tool_a,
                  ax2=(None, None)) -> np.ndarray:
        """위치 오차(m)와 무게를 곱한 축 오차를 이어 붙인 벡터."""
        tf = self.flange(q_deg)
        r = (tf @ tool_p)[:3] - target
        if want is not None:
            r = np.concatenate(
                [r, _AXIS_WEIGHT * (tf[:3, :3] @ tool_a - want)])
        want2, tool_a2 = ax2
        if want2 is not None:
            r = np.concatenate(
                [r, _AXIS_WEIGHT * (tf[:3, :3] @ tool_a2 - want2)])
        return r

    def _solve(self, q0, target, want, tool_p, tool_a, lo, hi,
               ax2=(None, None)) -> np.ndarray:
        """한 시작값에서 감쇠 최소제곱 반복(도 단위로 돌려줌)."""
        q = q0.copy()
        ref = q0.copy()
        step = 1e-4                      # 수치 미분 간격(도)
        lam = 1e-3                       # 감쇠 계수
        r = self._residual(q, target, want, tool_p, tool_a, ax2)
        cost = float(r @ r)
        for _ in range(_IK_ITERS):
            jac = np.empty((len(r), 6))
            for i in range(6):
                dq = q.copy()
                dq[i] += step
                jac[:, i] = (self._residual(dq, target, want, tool_p,
                                            tool_a, ax2) - r) / step
            # 시작값에서 멀어지는 것에 작은 벌점(라디안 기준 _REG_WEIGHT)
            reg = _REG_WEIGHT * math.radians(1.0)
            jr = np.vstack([jac, reg * np.eye(6)])
            rr = np.concatenate([r, reg * (q - ref)])
            jtj = jr.T @ jr
            g = jr.T @ rr
            while True:
                delta = np.linalg.solve(jtj + lam * np.diag(np.diag(jtj)
                                                            + 1e-12), -g)
                cand = np.clip(q + delta, lo, hi)
                rc = self._residual(cand, target, want, tool_p, tool_a,
                                    ax2)
                c_cost = float(rc @ rc)
                if c_cost < cost:
                    q, r, cost = cand, rc, c_cost
                    lam = max(lam * 0.3, 1e-9)
                    break
                lam *= 10.0
                if lam > 1e6:
                    break
            if lam > 1e6 or cost < 1e-14:
                break
        return q

    def _score(self, q_deg, target, want, tool_p, tool_a, pos_tol,
               axis_tol_deg, ax2=(None, None)) -> IkResult:
        """관절값 하나의 위치·축 오차와 성공 여부."""
        tf = self.flange(q_deg)
        pos_err = float(np.linalg.norm((tf @ tool_p)[:3] - target))
        axis_err = 0.0
        if want is not None:
            d = float(np.clip(np.dot(tf[:3, :3] @ tool_a, want), -1.0, 1.0))
            axis_err = math.degrees(math.acos(d))
        want2, tool_a2 = ax2
        if want2 is not None:
            d = float(np.clip(np.dot(tf[:3, :3] @ tool_a2, want2), -1.0,
                              1.0))
            axis_err = max(axis_err, math.degrees(math.acos(d)))
        ok = (pos_err <= pos_tol and axis_err <= axis_tol_deg
              and self.within_limits(q_deg))
        return IkResult(tuple(round(float(v), 4) for v in q_deg), pos_err,
                        axis_err, ok)
