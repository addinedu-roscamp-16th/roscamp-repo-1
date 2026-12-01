"""양팔 조리 셀의 배치와 기하: 밑동 위치, 웍·화구·접시, 간섭 거리.

config/cook_cell.yaml 을 읽어 셀 좌표계(cook_cell)와 두 팔 밑동 좌표계
사이를 바꾸고, 웍·접시·그리퍼의 위치와 두 팔 사이 최소 간격을 계산합니다.
ROS 없이 동작합니다.

셀 좌표계(휴머노이드형, 기획 3.4절): 원점은 두 밑동의 가운데 밑동
바닥면, +x 정면, +y 왼쪽(웍 팔), +z 위(단위 m). 웍 팔의 웍질은 화구
위치·손잡이 방향에서 팀 크랭크 공식으로 만듦(wok_toss.py. 기본 two_pose
는 크랭크의 두 자세만 씀, [수정 2026-12-01] 작업 지시 24 C: 주석 정정).
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 1단계(시뮬)의 배치·간섭 계산

import json
import math
import os

import numpy as np
import yaml

from frybot_arm.kinematics import ArmModel
from frybot_arm.kinematics import installed_share_file
from frybot_arm.kinematics import rpy_matrix
from frybot_arm.wok_toss import J3_RANGE_DEG
from frybot_arm.wok_toss import TossMaker
from frybot_arm.wok_toss import interpolate_motion

# 웍질 생성 결과 저장(같은 상대 위치면 다시 만들지 않음, sweep 용)
_TOSS_CACHE = {}

# 간섭 검사에서 두 팔 사이에 보는 묶음 쌍(오른팔 쪽, 왼팔 쪽).
# links: 밑동·링크(왼팔은 손목 꽂이 공구 포함), tool: 오른팔 그리퍼와 든
# 접시 / 왼팔의 웍
PAIRS = (('links', 'links'), ('links', 'tool'), ('tool', 'links'),
         ('tool', 'tool'))


def default_config_path() -> str:
    """설치된(없으면 소스의) config/cook_cell.yaml 경로.

    Returns:
        yaml 파일 경로.
    """
    # [수정 2026-12-01] 작업 지시 24 arm B-10: kinematics.installed_share_file
    path = installed_share_file('frybot_arm',
                                os.path.join('config', 'cook_cell.yaml'))
    if path:
        return path
    here = os.path.dirname(os.path.realpath(__file__))
    return os.path.normpath(os.path.join(here, '..', 'config',
                                         'cook_cell.yaml'))


def load_config(path: str | None = None) -> dict:
    """셀 설정 yaml 을 읽는다.

    Args:
        path: yaml 경로. None 이면 default_config_path().

    Returns:
        설정 dict. '_path' 에 읽은 파일 경로(웍 동작 파일을 찾을 때 씀).
    """
    path = path or default_config_path()
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    cfg['_path'] = path
    return cfg


def _yaw_tf(x: float, y: float, yaw_deg: float) -> np.ndarray:
    """수평 위치 (x, y) 와 z 축 회전으로 4x4 변환을 만든다."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    tf = np.eye(4)
    tf[:2, :2] = [[c, -s], [s, c]]
    tf[:2, 3] = [x, y]
    return tf


# [수정 2026-12-01] 작업 지시 24 arm A-1 삭제: 스칼라판 seg_seg_dist(호출 0건,
# 간섭 계산은 seg_seg_dist_many 만 씀)
def seg_seg_dist_many(p0, p1, q0, q1) -> np.ndarray:
    """선분 p0-p1 과 q0-q1 사이 최소 거리(배열, 브로드캐스트, 마지막 축 xyz).

    Args:
        p0: 첫 선분 시작점 배열.
        p1: 첫 선분 끝점 배열.
        q0: 둘째 선분 시작점 배열.
        q1: 둘째 선분 끝점 배열.

    Returns:
        거리 배열(브로드캐스트한 모양에서 마지막 축을 뺀 것).
    """
    d1, d2 = p1 - p0, q1 - q0
    r = p0 - q0
    a = np.sum(d1 * d1, -1)
    e = np.sum(d2 * d2, -1)
    f = np.sum(d2 * r, -1)
    c = np.sum(d1 * r, -1)
    b = np.sum(d1 * d2, -1)
    a_s = np.where(a < 1e-12, 1.0, a)
    e_s = np.where(e < 1e-12, 1.0, e)
    den = a * e - b * b
    s = np.where(den > 1e-12,
                 np.clip((b * f - c * e) / np.where(den > 1e-12, den, 1.0),
                         0.0, 1.0), 0.0)
    s = np.where(a < 1e-12, 0.0, s)
    t = np.where(e < 1e-12, 0.0, (b * s + f) / e_s)
    # t 가 [0, 1] 밖이면 끝점에 고정하고 s 를 다시 구함
    s = np.where(t < 0.0, np.clip(-c / a_s, 0.0, 1.0), s)
    s = np.where(t > 1.0, np.clip((b - c) / a_s, 0.0, 1.0), s)
    s = np.where(a < 1e-12, 0.0, s)
    t = np.clip(t, 0.0, 1.0)
    # 둘째 선분이 점이면 첫 선분 위 가장 가까운 점
    s = np.where(e < 1e-12, np.clip(-c / a_s, 0.0, 1.0), s)
    s = np.where((a < 1e-12), 0.0, s)
    diff = (p0 + d1 * s[..., None]) - (q0 + d2 * t[..., None])
    return np.linalg.norm(diff, axis=-1)


class CookCell:
    """양팔 조리 셀 하나의 배치(밑동·화구·놓는 곳)와 간섭 계산.

    Attributes:
        cfg: 설정 dict(yaml 그대로).
        model: 두 팔이 함께 쓰는 기구학 모델.
        left: 웍 팔(왼팔) id. right: 오른팔 id.
        layout: spacing, burner(x, y), inward, handle_offset.
        left_base, right_base: 밑동 (x, y, yaw 도).
        base: 팔 id → 셀←밑동 4x4 변환.
        handle_deg: 웍 중심 → 소켓 방향(셀 좌표, 도).
        toss: 웍질(wok_toss.Toss, 웍 팔 관절값).
        hold: 화구 위 시작 자세(웍을 화구에 얹음, 도).
        motions: approach(0도 → hold), return(hold → 0도) 관절값 목록.
    """

    def __init__(self, cfg: dict | None = None,
                 model: ArmModel | None = None,
                 layout: dict | None = None) -> None:
        """설정을 읽고 밑동 위치와 웍질을 정한다.

        Args:
            cfg: load_config() 결과. None 이면 기본 파일을 읽음.
            model: 기구학 모델. None 이면 새로 만듦.
            layout: 배치 덮어쓰기(spacing_m, burner_m, inward_deg,
                handle_offset_deg 중 일부). sweep 에서 씀.
        """
        self.cfg = cfg if cfg is not None else load_config()
        self.model = model or ArmModel()
        lay = dict(self.cfg['layout'])
        lay.update(layout or {})
        self.left, self.right = lay['left_arm'], lay['right_arm']
        s = float(lay['spacing_m'])
        w = float(lay['inward_deg'])
        self.layout = dict(spacing=s, burner=tuple(lay['burner_m']),
                           inward=w,
                           handle_offset=float(lay['handle_offset_deg']))
        self.left_base = (0.0, s / 2, -w)
        self.right_base = (0.0, -s / 2, w)
        self.base = {self.left: _yaw_tf(*self.left_base),
                     self.right: _yaw_tf(*self.right_base)}
        wk = self.cfg['wok']
        self.wok_tf_f = np.eye(4)
        self.wok_tf_f[:3, :3] = rpy_matrix(*wk['flange_to_wok_rpy'])
        self.wok_tf_f[:3, 3] = wk['flange_to_wok_xyz']
        bx, by = self.layout['burner']
        self.handle_deg = math.degrees(math.atan2(
            self.left_base[1] - by, self.left_base[0] - bx)) + \
            self.layout['handle_offset']
        self.toss = self._make_toss()
        self.hold = tuple(self.toss.start)
        # 0도 ↔ 화구: 화구 위 approach_lift_m 에 먼저 가서 내려놓음(관절
        # 보간만 하면 웍 팔이 조리대 가까이 지나감)
        wm = self.cfg['wok_motions']
        sec, lift = wm['approach_sec'], wm['approach_lift_m']
        zero = (0.0,) * 6
        self.above = self._lifted(self.hold, lift)
        down = min(2.0, sec / 2)
        self.motions = {
            'approach': interpolate_motion(zero, self.above, sec - down)
            + interpolate_motion(self.above, self.hold, down)[1:],
            'return': interpolate_motion(self.hold, self.above, down)
            + interpolate_motion(self.above, zero, sec - down)[1:]}
        with open(os.path.join(self._config_dir(),
                               self.cfg['gripper']['points_file']),
                  encoding='utf-8') as f:
            gp = yaml.safe_load(f)
        self.grip_pts = np.array(gp['points'], dtype=float)
        self.grip_r = float(gp['point_radius_m'])

    def _config_dir(self) -> str:
        """설정 파일이 있는 폴더."""
        return os.path.dirname(self.cfg.get('_path', '')
                               or default_config_path())

    def _make_toss(self):
        """화구 위치·손잡이 방향(웍 팔 밑동 좌표)으로 웍질을 만든다."""
        b = self.cfg['burner']
        p = self.to_base(self.left, [*self.layout['burner'], 0.0])
        handle = self.handle_deg - self.left_base[2]
        key = (round(p[0], 4), round(p[1], 4), round(handle, 2))
        wm = self.cfg['wok_motions']
        mode = wm.get('toss_mode', 'crank')
        amp = float(wm.get('toss_amplitude', 1.0))
        key = key + (mode, amp)
        if key not in _TOSS_CACHE:
            maker = TossMaker(self.model, b['inner_radius_m'] * 1000,
                              b['outer_radius_m'] * 1000,
                              b['height_m'] * 1000)
            if mode == 'two_pose':
                _TOSS_CACHE[key] = maker.make_simple((p[0], p[1]), handle,
                                                     amp)
            else:
                _TOSS_CACHE[key] = maker.make((p[0], p[1]), handle)
        return _TOSS_CACHE[key]

    def _lifted(self, q, lift: float) -> tuple:
        """웍 팔 자세 q 에서 플랜지를 lift(m) 만큼 들어 올린 자세."""
        tf = self.model.flange(q)
        ranges = [(-180.0, 180.0)] * 6
        ranges[2] = J3_RANGE_DEG  # [수정 2026-12-01] 작업 지시 24 arm B-5
        res = self.model.ik(tf[:3, 3] + [0.0, 0.0, lift], axis=tf[:3, 2],
                            axis2=tf[:3, 0], seeds=[q], ranges=ranges)
        return tuple(res.q_deg) if res.ok else tuple(q)

    def load_team_toss(self) -> list[tuple]:
        """비교용: 팀 확정 동작 2 의 관절값(도) 목록."""
        path = os.path.join(self._config_dir(), 'motions',
                            self.cfg['wok_motions']['team_toss'])
        with open(path, encoding='utf-8') as f:
            pts = json.load(f)['points']
        return [tuple(math.degrees(v) for v in p['positions']) for p in pts]

    # ---- 좌표 변환 ----

    def to_base(self, arm: str, p) -> np.ndarray:
        """셀 좌표의 점을 그 팔의 밑동 좌표로."""
        inv = np.linalg.inv(self.base[arm])
        return (inv @ np.append(np.asarray(p, dtype=float), 1.0))[:3]

    def dir_to_base(self, arm: str, v) -> np.ndarray:
        """셀 좌표의 방향 벡터를 그 팔의 밑동 좌표로."""
        return self.base[arm][:3, :3].T @ np.asarray(v, dtype=float)

    def frames_cell(self, arm: str, q_deg) -> list[np.ndarray]:
        """그 팔 링크 프레임들의 셀 기준 4x4 변환."""
        return [self.base[arm] @ f for f in self.model.frames(q_deg)]

    def flange_cell(self, arm: str, q_deg) -> np.ndarray:
        """그 팔 플랜지의 셀 기준 4x4 변환."""
        return self.base[arm] @ self.model.flange(q_deg)

    def from_right(self, xy, z: float) -> np.ndarray:
        """오른팔 밑동에서 셀 축 방향으로 잰 수평 위치를 셀 좌표로."""
        return np.array([self.right_base[0] + xy[0],
                         self.right_base[1] + xy[1], z])

    # ---- 웍과 놓는 곳 ----

    def wok_frame(self, q_left) -> np.ndarray:
        """웍 좌표계(원점 = 바닥 중심, +z = 위쪽 입구, +x = 소켓)."""
        return self.flange_cell(self.left, q_left) @ self.wok_tf_f

    def wok_rim(self, q_left) -> tuple[np.ndarray, np.ndarray]:
        """웍 테두리 면의 중심과 위쪽 법선(셀 좌표).

        Args:
            q_left: 웍 팔 관절값(도).

        Returns:
            (중심, 단위 법선).
        """
        tf = self.wok_frame(q_left)
        n = tf[:3, 2]
        return tf[:3, 3] + n * self.cfg['wok']['depth_m'], n

    def places(self) -> dict[str, np.ndarray]:
        """놓는 곳과 기준 위치(셀 좌표).

        Returns:
            dict: burner(화구 윗면 중심), plate_stack·handoff(접시 바닥
            중심), stand(거치대의 그리퍼 끝), wait(오른팔 대기 플랜지).
        """
        # [수정 2026-12-01] 작업 지시 24 arm A-6 삭제:
        # wok_rim·pour_plate·pour_dir 키와
        # 그 계산(읽는 곳이 choreography 의 쓰기만 하는 속성뿐. 담는 위치는
        # Choreographer._choose_pour 가 다시 계산함)
        tz = self.cfg['table_z_m']
        b, pl = self.cfg['burner'], self.cfg['places']
        bxy = self.layout['burner']
        wait = pl['wait_m']
        return {
            'burner': np.array([bxy[0], bxy[1], tz + b['height_m']]),
            'plate_stack': self.from_right(pl['plate_stack_m'], tz),
            'handoff': self.from_right(pl['handoff_m'], tz),
            'stand': self.from_right(pl['stand_m'], tz + pl['stand_tip_z_m']),
            'wait': self.from_right(wait[:2], wait[2]),
        }

    # ---- 간섭 ----

    @staticmethod
    def _ring_points(c, n, radius: float, count: int) -> list:
        """중심 c, 법선 n 인 원 위의 점(반지름 3 mm 캡슐)."""
        n = n / np.linalg.norm(n)
        u = np.cross(n, [1.0, 0.0, 0.0])
        if np.linalg.norm(u) < 1e-6:
            u = np.cross(n, [0.0, 1.0, 0.0])
        u /= np.linalg.norm(u)
        v = np.cross(n, u)
        out = []
        for i in range(count):
            a = 2 * math.pi * i / count
            p = c + radius * (math.cos(a) * u + math.sin(a) * v)
            out.append((p, p, 0.003))
        if radius < 1e-9:
            out = [(c, c, 0.003)]
        return out

    def _wok_points(self, q_left) -> list:
        """웍 겉면 점들(테두리, 벽 가운데, 바닥)."""
        w = self.cfg['wok']
        tf = self.wok_frame(q_left)
        o, n = tf[:3, 3], tf[:3, 2]
        d, r0, r1 = w['depth_m'], w['bottom_radius_m'], w['rim_radius_m']
        pts = []
        for k, cnt in ((1.0, 16), (0.5, 12), (0.0, 8)):
            pts += self._ring_points(o + n * d * k, n, r0 + (r1 - r0) * k,
                                     cnt)
        pts += self._ring_points(o, n, 0.0, 1)
        return pts

    def plate_points(self, bottom_c, n) -> list:
        """접시 겉면 점들(바닥 중심 bottom_c, 위쪽 법선 n)."""
        p = self.cfg['plate']
        r, h = p['radius_m'], p['height_m']
        return (self._ring_points(bottom_c + n * h, n, r, 16)
                + self._ring_points(bottom_c, n, r * 0.7, 10)
                + self._ring_points(bottom_c, n, 0.0, 1))

    def plate_in_hand(self, q_right) -> tuple[np.ndarray, np.ndarray]:
        """오른팔이 든 접시의 바닥 중심과 위쪽 법선(셀 좌표)."""
        fl = self.flange_cell(self.right, q_right)
        g = self.cfg['gripper']
        off = np.array(self.cfg['plate']['grip_offset_m']) + [0, 0, g['tip_m']]
        return (fl @ np.append(off, 1.0))[:3], -fl[:3, 2]

    def bodies(self, arm: str, q_deg, held: str | None) -> dict:
        """한 팔의 간섭 모양(셀 좌표).

        Args:
            arm: 팔 id.
            q_deg: 관절값(도).
            held: 오른팔이 든 것('plate' 또는 None). 웍 팔은 늘 웍.

        Returns:
            {'links': [(p0, p1, r)], 'tool': [(p0, p1, r)]}. 점은
            p0 == p1 인 캡슐로 나타냄.
        """
        c = self.cfg['collision']
        fr = self.frames_cell(arm, q_deg)
        p = {n: fr[i][:3, 3] for i, n in enumerate(self.model.links)}
        bottom = self.base[arm][:3, 3].copy()
        bottom[2] += c['base_radius_m']
        fl = fr[-1]
        z_f = fl[:3, 2]
        links = [
            (bottom, p['joint2'], c['base_radius_m']),
            (p['joint3'], p['joint4'], c['link_radius_m']),
            (p['joint4'], p['joint5'], c['link_radius_m']),
            (p['joint5'], p['joint6'], c['wrist_radius_m']),
            (p['joint6'], fl[:3, 3], c['wrist_radius_m']),
        ]
        if arm == self.left:
            w = self.cfg['wok']
            z0, z1 = w['tool_z_m']
            r = w['tool_radius_m']
            # 캡슐 끝이 원통 길이 밖으로 반지름만큼 나가지 않게 줄임
            links.append((fl[:3, 3] + z_f * (z0 + r),
                          fl[:3, 3] + z_f * max(z0 + r, z1 - r), r))
            return {'links': links, 'tool': self._wok_points(q_deg)}
        gp = (fl[:3, :3] @ self.grip_pts.T).T + fl[:3, 3]
        tool = [(p, p, self.grip_r) for p in gp]
        if held == 'plate':
            tool += self.plate_points(*self.plate_in_hand(q_deg))
        return {'links': links, 'tool': tool}

    def burner_points(self) -> list:
        """화구 링 윗면의 점들(바깥·안쪽 원)."""
        b = self.cfg['burner']
        c = self.places()['burner']
        up = np.array([0.0, 0.0, 1.0])
        return (self._ring_points(c, up, b['outer_radius_m'], 16)
                + self._ring_points(c, up, b['inner_radius_m'], 12))

    @staticmethod
    def _group_dist(ga: list, gb: list) -> float:
        """두 캡슐 묶음 사이 최소 표면 거리(겹치면 음수)."""
        p0 = np.array([g[0] for g in ga])[:, None, :]
        p1 = np.array([g[1] for g in ga])[:, None, :]
        q0 = np.array([g[0] for g in gb])[None, :, :]
        q1 = np.array([g[1] for g in gb])[None, :, :]
        ra = np.array([g[2] for g in ga])[:, None]
        rb = np.array([g[2] for g in gb])[None, :]
        return float(np.min(seg_seg_dist_many(p0, p1, q0, q1) - ra - rb))

    def clearance(self, q_right, q_left, held: str | None,
                  exempt=(), burner=None) -> dict:
        """두 팔 사이 최소 간격과 조리대·화구 간격.

        Args:
            q_right: 오른팔 관절값(도).
            q_left: 웍 팔 관절값(도).
            held: 오른팔이 든 것('plate', None).
            exempt: 이번 구간에서 일부러 닿는 쌍(예: ('tool', 'tool')
                = 그리퍼·접시와 웍). 거리는 계산하되 최소값에서 뺌.
            burner: burner_points() 결과(반복 호출 때 넘기면 빠름).

        Returns:
            dict: arm_gap(검사 대상 쌍의 최소), pairs(쌍 이름 → 거리),
            counter_gap(두 팔 링크(밑동 제외)·그리퍼의 조리대 면까지,
            오른팔 링크·그리퍼·든 접시의 화구까지 거리 중 최소). 든 접시는
            놓고 집을 때 조리대에 닿는 것이 정상이라 조리대 면은 보지 않음.
        """
        br = self.bodies(self.right, q_right, held)
        bl = self.bodies(self.left, q_left, None)
        pairs = {}
        for ka, kb in PAIRS:
            pairs[f'{ka}-{kb}'] = self._group_dist(br[ka], bl[kb])
        gap = min((d for k, d in pairs.items()
                   if tuple(k.split('-')) not in exempt), default=math.inf)
        tz = self.cfg['table_z_m']
        counter = math.inf
        grip_only = br['tool'][:len(self.grip_pts)]
        for group in (br['links'][1:], bl['links'][1:], grip_only):
            for p0, p1, r in group:
                counter = min(counter, min(p0[2], p1[2]) - r - tz)
        bp = burner if burner is not None else self.burner_points()
        # 그리퍼·접시가 일부러 웍에 닿는 구간(젓기·붓기)에는 그 사이에 웍
        # 벽이 있어 화구와의 거리는 링크만 봄
        near = br['links'] if ('tool', 'tool') in exempt else (
            br['links'] + br['tool'])
        counter = min(counter, self._group_dist(near, bp))
        return {'arm_gap': gap, 'pairs': pairs, 'counter_gap': counter}
