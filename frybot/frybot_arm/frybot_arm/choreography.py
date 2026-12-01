"""양팔 조리 셀의 안무: 셀 작업 → 구간(phase)별 팔 하위 작업과 키프레임.

Master Controller 가 셀 작업 하나(arm_id = cook_cell)를 받으면 이 모듈로
구간 목록을 만들고, 구간마다 두 팔에 하위 작업을 동시에 보낸 뒤 둘 다
끝나야 다음 구간으로 갑니다(구간 경계가 두 팔을 맞추는 점). 두 팔은 서로
통신하지 않습니다. 키프레임(구간 시작부터의 시각, 관절값 도)은 하위
작업의 params_json 으로 팔에 실려 가고, 팔은 관절 공간 직선 보간으로
재생합니다(interpolate).

셀 작업(기획 4.2절, arm_id = cook_cell):
  STIR_ASSIST    1 stir: 웍 팔 WOK_HOLD(웍질 시작 자세 정지) / 오른팔
                 거치대에서 그리퍼 닫기 → 웍 위 → 한 번 젓기 → 거치대에서
                 그리퍼 열기 → 대기
  PLATE          1 fetch: 웍 팔 WOK_HOLD / 오른팔 빈 접시를 담는 위치로
                 2 pour: 웍 팔 POUR(기울여 붓고 복귀) / 오른팔 접시 들고 정지
  PLACE_HANDOFF  1 place: 웍 팔 WOK_HOLD / 오른팔 접시를 내놓는 곳에 놓고
                 대기
웍 팔 한 대 작업(arm_id = cook_arm_b, 셀 모드의 Master 가 키프레임으로 바꿈):
  STIR_FRY       웍질(wok_toss.py, 기본 two_pose = 크랭크 공식의 두
                 자세를 0.6초씩 왕복)을 작업 시간 동안 반복. 화구 위가
                 아니면 0도에서 화구로 가는 동작을 먼저 함
                 ([수정 2026-12-01] 작업 지시 24 C: 주석 정정)
주걱 실물이 없어 잡음·놓음은 그리퍼 닫힘·열림 상태로만 나타냅니다.

ROS 없이 동작합니다.
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 1단계(시뮬)의 안무

import dataclasses
import math

import numpy as np

from frybot_arm.cook_cell import CookCell

# 셀 작업 이름(관제 → Master, arm_id = cook_cell)
CELL_JOBS = ('STIR_ASSIST', 'PLATE', 'PLACE_HANDOFF')
# 웍 팔 한 대 작업 중 셀 모드에서 확정 동작으로 재생하는 것
WOK_JOBS = ('STIR_FRY',)
# 화구로 가는 구간 키프레임의 점 간격(초). [수정 2026-12-01] 작업 지시 24 C:
# 주석 정정:
# 웍질 키프레임 간격은 wok_toss 의 dt(two_pose 0.6초)
MOTION_DT = 0.05
# 셀 작업의 arm_id
CELL_ID = 'cook_cell'
# [수정 2026-12-01] 작업 지시 24 arm B-9: 장면 상태(/frybot_arm/cell_state)의
# 처음 값을 한 곳에(Master 와 cell_scene 이 같이 씀)
SCENE0 = {'gripper': 'open', 'spatula': 'stand', 'plate': 'stack',
          'food': 'none'}
# 키프레임 이벤트(Master 가 장면 상태 /frybot_arm/cell_state 로 냄)
#   grip:<물건>(그리퍼 닫음), release:<물건>(그리퍼 엶), food:<wok|plate>
# [수정 2026-12-01] 작업 지시 24 arm A-3 삭제: EVENTS 튜플(읽는 곳 0건, 이벤트
# 문자열은 master_controller._apply_event 가 따로 다룸)
# 키프레임 재생 첫 구간의 최소 시간(초)
_FIRST_SEC = 0.3


@dataclasses.dataclass
class Keyframe:
    """키프레임 하나.

    Attributes:
        t: 하위 작업 시작부터의 시각(초).
        q: 관절값(도) 6개.
        label: 이름(피드백 phase 에 '<job>:<label>' 로 실림).
        held: 이 키프레임 뒤 오른팔이 든 것('spatula', 'plate', None).
            주걱은 그리퍼 닫힘으로만 나타내며 간섭 모양은 없음.
        event: 이 키프레임에 닿을 때 일어나는 일(grip:·release:·food: 이벤트
            또는 '').
    """

    t: float
    q: tuple
    label: str
    held: str | None = None
    event: str = ''


@dataclasses.dataclass
class SubJob:
    """한 팔의 하위 작업(한 구간).

    Attributes:
        arm: 팔 id.
        job: 하위 작업 이름(STIR_FRY, WOK_HOLD, POUR, STIR_ASSIST,
            FETCH_BOWL, PLACE_HANDOFF). FETCH_BOWL 은 접시를 가져옴.
        start_q: 이 구간을 시작할 때 팔이 있다고 보는 관절값(도).
        start_held: 시작할 때 오른팔이 든 것.
        keyframes: 키프레임 목록(시각 오름차순).
    """

    arm: str
    job: str
    start_q: tuple
    start_held: str | None
    keyframes: list

    @property
    def duration(self) -> float:
        """마지막 키프레임 시각(초)."""
        return self.keyframes[-1].t if self.keyframes else 0.0

    def to_params(self, cell_job: str, phase: str, **extra) -> dict:
        """팔에 보낼 params_json 내용.

        Args:
            cell_job: 셀 작업 이름.
            phase: 구간 이름.
            **extra: 함께 실을 값(cook_task_id, menu 등).

        Returns:
            {'cell_job', 'phase', 'keyframes': [{'t', 'q', 'label'}], ...}
        """
        out = dict(extra)
        out.update(cell_job=cell_job, phase=phase, keyframes=[
            {'t': round(k.t, 3), 'q': [round(v, 3) for v in k.q],
             'label': k.label} for k in self.keyframes])
        return out


@dataclasses.dataclass
class Phase:
    """두 팔이 함께 시작해 둘 다 끝나야 넘어가는 구간.

    Attributes:
        name: 구간 이름.
        subjobs: 팔 id → SubJob.
        exempt: 이 구간에서 일부러 닿는 쌍(cook_cell.PAIRS 의 원소).
    """

    name: str
    subjobs: dict
    exempt: tuple = ()


@dataclasses.dataclass
class CellPlan:
    """셀 작업 하나의 구간 목록."""

    job: str
    phases: list

    @property
    def duration(self) -> float:
        """구간 길이 합(초)."""
        return sum(max(s.duration for s in p.subjobs.values())
                   for p in self.phases)


def interpolate(start_q, keyframes, t: float) -> list[float]:
    """키프레임 재생: 시각 t 의 관절값(관절 공간 직선 보간).

    Args:
        start_q: 시각 0 의 관절값(도).
        keyframes: (t, q) 를 가진 목록(Keyframe 또는 dict).
        t: 시각(초).

    Returns:
        관절값(도) 6개.
    """
    prev_t, prev_q = 0.0, list(start_q)
    for k in keyframes:
        kt = k['t'] if isinstance(k, dict) else k.t
        kq = k['q'] if isinstance(k, dict) else k.q
        if t < kt:
            span = kt - prev_t
            a = 1.0 if span <= 1e-9 else (t - prev_t) / span
            return [p + (q - p) * a for p, q in zip(prev_q, kq, strict=True)]
        prev_t, prev_q = kt, list(kq)
    return prev_q


def first_segment_sec(start_q, first_q, speed_dps: float) -> float:
    """지금 자세에서 첫 키프레임까지 걸릴 최소 시간.

    팔이 계획과 다른 자세에서 시작할 때(예: 기동 직후) 재생을 늦춤.

    Args:
        start_q: 지금 관절값(도).
        first_q: 첫 키프레임 관절값(도).
        speed_dps: 관절 속도(도/초).

    Returns:
        초.
    """
    delta = max(abs(a - b) for a, b in zip(start_q, first_q, strict=True))
    return max(_FIRST_SEC, delta / speed_dps)


class Choreographer:
    """셀 배치 하나에 대해 자세를 IK 로 미리 구하고 작업을 구간으로 푼다.

    Attributes:
        cell: CookCell.
        poses: 자세 이름 → 관절값(도).
        ik: 자세 이름 → (팔 id, IkResult). IK 로 구한 자세만.
    """

    def __init__(self, cell: CookCell) -> None:
        """자세 표를 만든다(IK).

        Args:
            cell: 셀 배치.
        """
        self.cell = cell
        self.poses = {}
        self.ik = {}
        t = cell.cfg['timing']
        self._speed = t['joint_speed_dps']
        self._min_move = t['min_move_sec']
        self._build()

    @property
    def ok(self) -> bool:
        """모든 IK 자세가 성공했는지."""
        return all(r.ok for _, r in self.ik.values())

    def failed(self) -> list[str]:
        """IK 가 실패한 자세 이름."""
        return [n for n, (_, r) in self.ik.items() if not r.ok]

    # ---- 자세 표 ----

    def _solve(self, name: str, arm: str, pos, axis, tool, seed: str,
               tool_axis=(0.0, 0.0, 1.0), max_starts: int = 0) -> None:
        """셀 좌표 목표로 IK 를 풀어 poses[name] 에 넣는다."""
        c = self.cell
        seeds = [self.poses[seed]] if seed in self.poses else []
        # 팔꿈치 방향을 웍 동작(J3 음수)과 같게 고정해 키프레임 사이에
        # 팔꿈치가 뒤집히지 않게 함
        ranges = [(-180.0, 180.0)] * 6
        ranges[2] = tuple(c.cfg['motion']['ik_j3_range_deg'])
        res = c.model.ik(c.to_base(arm, pos), c.dir_to_base(arm, axis),
                         tool=tool, tool_axis=tool_axis, seeds=seeds,
                         ranges=ranges, max_starts=max_starts)
        self.ik[name] = (arm, res)
        self.poses[name] = tuple(res.q_deg)

    def _build(self) -> None:
        """기획 4.2절 동작에 필요한 자세를 모두 구한다."""
        c = self.cell
        g, m = c.cfg['gripper'], c.cfg['motion']
        pl = c.places()
        up = np.array([0.0, 0.0, 1.0])
        down = -up
        right = c.right
        tip = (0.0, 0.0, g['tip_m'])
        # [수정 2026-12-01] 작업 지시 24 arm A-5 삭제:
        # stir_heading_offset·pour_dir_deg·
        # pour_plate 속성(쓰기만 하고 읽는 곳 0건)
        plate = tuple(np.array(c.cfg['plate']['grip_offset_m'])
                      + [0.0, 0.0, g['tip_m']])
        flange = (0.0, 0.0, 0.0)
        above = up * m['approach_above_m']
        # 오른팔: 대기, 거치대(그리퍼 닫기·열기)
        self._solve('a_wait', right, pl['wait'], down, flange, '')
        self._solve('a_stand_pre', right, pl['stand'] + above, down, tip,
                    'a_wait')
        self._solve('a_stand', right, pl['stand'], down, tip, 'a_stand_pre')
        # 젓기: 그리퍼 끝 기준. 끝이 플랜지보다 h 방향으로 멀게
        # stir_tilt_deg 만큼 눕힘. h 후보 중 IK 가 되고 웍 팔과 가장 먼 것
        rim, _ = c.wok_rim(c.hold)
        rb = c.base[right][:3, 3]
        base_ang = math.atan2(rim[1] - rb[1], rim[0] - rb[0])
        best = None
        for off in m['stir_heading_offsets_deg']:
            names = self._solve_stir(base_ang + math.radians(off), rim, tip)
            if not all(self.ik[n][1].ok for n in names):
                score = -1.0
            else:
                score = min(c.clearance(self.poses[n], c.hold, None,
                                        exempt=(('tool', 'tool'),))
                            ['arm_gap'] for n in names)
            if best is None or score > best[0]:
                best = (score, off, {n: self.poses[n] for n in names},
                        {n: self.ik[n] for n in names})
        self.poses.update(best[2])
        self.ik.update(best[3])
        # 접시: 빈 접시 → 담는 위치(들고 대기) → 내놓는 곳
        self._solve('a_plate_pre', right, pl['plate_stack'] + above, down,
                    plate, 'a_wait')
        self._solve('a_plate', right, pl['plate_stack'], down, plate,
                    'a_plate_pre')
        self._choose_pour(rim, plate, above)
        self._solve('a_hand_pre', right, pl['handoff'] + above, down, plate,
                    'a_pour_pre')
        self._solve('a_hand', right, pl['handoff'], down, plate,
                    'a_hand_pre')

    def _solve_stir(self, heading: float, rim, tip) -> list[str]:
        """젓기 자세들(웍 위, 웍 안, 원 위 점)을 한 방향으로 구한다.

        Args:
            heading: 그리퍼를 눕히는 수평 방향(rad, 셀 좌표).
            rim: 웍 테두리 중심.
            tip: 플랜지 좌표의 그리퍼 끝.

        Returns:
            구한 자세 이름 목록.
        """
        c, m = self.cell, self.cell.cfg['motion']
        right = c.right
        up = np.array([0.0, 0.0, 1.0])
        h = np.array([math.cos(heading), math.sin(heading), 0.0])
        tilt = math.radians(m['stir_tilt_deg'])
        stir_axis = math.cos(tilt) * -up + math.sin(tilt) * h
        sock0 = c.wok_frame(c.hold)[:3, 0]
        sock0 = np.array([sock0[0], sock0[1], 0.0]) / max(
            1e-9, math.hypot(sock0[0], sock0[1]))
        self._solve('a_hover', right, rim + up * m['hover_above_rim_m']
                    - sock0 * m['stir_away_from_socket_m'],
                    stir_axis, tip, 'a_stand_pre', max_starts=3)
        # 젓는 원의 중심을 웍 소켓(웍 팔 손목이 있는 쪽) 반대로 옮김
        # [수정 2026-12-01] 작업 지시 24 arm B-4: 위 sock0 와 같은 계산이라
        # 재사용
        sock = sock0
        bottom = (rim - up * m['stir_depth_m']
                  - sock * m['stir_away_from_socket_m'])
        names = ['a_hover']
        pts = [('a_stir_in', bottom)]
        n = int(m['stir_points'])
        for i in range(n + 1):
            ang = 2 * math.pi * i / n
            pts.append((f'a_stir_{i}', bottom + m['stir_radius_m']
                        * np.array([math.cos(ang), math.sin(ang), 0.0])))
        for name, p in pts:
            if not self.ik[names[-1]][1].ok:
                # 앞 자세가 안 되면 이 방향은 버림(시간 절약)
                self.ik[name] = self.ik[names[-1]]
                self.poses[name] = self.poses[names[-1]]
            else:
                self._solve(name, right, p, stir_axis, tip, names[-1],
                            max_starts=3)
            names.append(name)
        return names

    def _choose_pour(self, rim, plate, above) -> None:
        """접시를 대는 방향을 골라 담기 자세(두 팔)를 구한다.

        웍 → 오른팔 밑동 방향에서 가까운 순서로 30도마다 시도해, 두 팔
        IK 가 되고 담는 위치에 든 접시가 웍(웍질 시작 자세)과
        min_arm_gap 이상 떨어진 첫 방향을 씀. 없으면 마지막 시도를 남김
        (IK 실패로 보고됨).

        Args:
            rim: 웍 테두리 중심(웍질 시작 자세).
            plate: 플랜지 좌표의 접시 바닥 중심.
            above: 위에서 접근하는 높이 벡터.
        """
        c, m = self.cell, self.cell.cfg['motion']
        up = np.array([0.0, 0.0, 1.0])
        rb = c.base[c.right][:3, 3]
        a0 = math.atan2(rb[1] - rim[1], rb[0] - rim[0])
        offs = sorted(range(-180, 180, 30), key=lambda d: (abs(d), d))
        rim_f = c.wok_tf_f @ np.array([0.0, 0.0, c.cfg['wok']['depth_m'],
                                       1.0])
        pt = math.radians(m['pour_tilt_deg'])
        gap_need = c.cfg['collision']['min_arm_gap_m']
        self.poses['b_hold'] = tuple(c.hold)
        fallback = None
        for off in offs:
            ang = a0 + math.radians(off)
            g = np.array([math.cos(ang), math.sin(ang), 0.0])
            spot = rim + g * m['pour_gap_m']
            spot[2] = c.cfg['table_z_m'] + m['pour_plate_z_m']
            target = rim + g * m['pour_shift_m'] + up * m['pour_lift_m']
            n_pour = math.cos(pt) * up + math.sin(pt) * g
            self._solve('b_pour', c.left, target, n_pour, tuple(rim_f[:3]),
                        'b_hold', tool_axis=tuple(c.wok_tf_f[:3, 2]),
                        max_starts=3)
            if self.ik['b_pour'][1].ok:
                self._solve('a_pour_pre', c.right, spot + above, -up, plate,
                            'a_plate_pre', max_starts=3)
            if self.ik['b_pour'][1].ok and self.ik['a_pour_pre'][1].ok:
                self._solve('a_pour', c.right, spot, -up, plate,
                            'a_pour_pre', max_starts=3)
            names = ('b_pour', 'a_pour_pre', 'a_pour')
            if not all(n in self.ik and self.ik[n][1].ok for n in names):
                continue
            keep = (math.degrees(ang), spot.copy(),
                    {n: self.poses[n] for n in names},
                    {n: self.ik[n] for n in names})
            fallback = fallback or keep
            gap = c.clearance(self.poses['a_pour'], c.hold, 'plate')
            if gap['arm_gap'] >= gap_need:
                fallback = keep
                break
        if fallback is None:
            # 어느 방향도 IK 가 안 됨: 실패로 남김(첫 방향 기준)
            for n in ('b_pour', 'a_pour_pre', 'a_pour'):
                self.ik.setdefault(n, self.ik['b_pour'])
                self.poses.setdefault(n, self.poses['b_pour'])
            return
        self.poses.update(fallback[2])
        self.ik.update(fallback[3])

    # ---- 키프레임 만들기 ----

    def _move(self, qa, qb) -> float:
        """두 자세 사이 이동 시간(초)."""
        delta = max(abs(x - y) for x, y in zip(qa, qb, strict=True))
        return max(self._min_move, delta / self._speed)

    def _seq(self, start_q, steps, held=None) -> list:
        """자세 이름 목록으로 키프레임을 만든다.

        Args:
            start_q: 시작 관절값(도).
            steps: (자세 이름, 머무는 시간 또는 None, 바뀐 held 또는
                ...(그대로), event) 튜플 목록. 머무는 시간이 있으면 같은
                자세 키프레임을 하나 더 두고 event·held 는 그 뒤에 적용.
            held: 시작할 때 든 것.

        Returns:
            Keyframe 목록.
        """
        out, t, q = [], 0.0, tuple(start_q)
        used = {}

        def unique(label):
            # 같은 자세를 두 번 지나면 이름 뒤에 #2 를 붙여 이벤트가
            # 키프레임 이름으로 겹치지 않게 함
            used[label] = used.get(label, 0) + 1
            return label if used[label] == 1 else f'{label}#{used[label]}'
        for name, dwell, new_held, event in steps:
            nq = self.poses[name]
            t += self._move(q, nq) if out else max(
                _FIRST_SEC, self._move(q, nq) if q != nq else 0.0)
            if dwell:
                out.append(Keyframe(t, nq, unique(name), held))
                t += dwell
            if new_held is not ...:
                held = new_held
            out.append(Keyframe(t, nq, unique(name + ('_done' if dwell
                                                      else '')),
                                held, event))
            q = nq
        return out

    @staticmethod
    def _hold(arm: str, job: str, q, until: float, held=None) -> SubJob:
        """자세 q 에 until 초 동안 머무는 하위 작업."""
        kfs = [Keyframe(_FIRST_SEC, tuple(q), 'hold', held)]
        if until > _FIRST_SEC:
            kfs.append(Keyframe(until, tuple(q), 'hold_end', held))
        return SubJob(arm, job, tuple(q), held, kfs)

    # [수정 2026-12-01] 작업 지시 24 arm A-10 삭제: start_q 인자(호출 4곳 모두
    # 안 줌)
    def wok_toss(self, duration: float, at_hold: bool = True) -> SubJob:
        """웍 팔 STIR_FRY: 크랭크 웍질(팀 공식, wok_toss.py)의 한 주기 반복.

        Args:
            duration: 원하는 웍질 시간(초). 주기 수 = 반올림(duration /
                1.2), 최소 1.
            at_hold: 웍 팔이 이미 화구 위 시작 자세인지. 아니면 0도에서
                화구로 가는 동작(approach, 5.5초)을 앞에 붙임.

        Returns:
            SubJob(키프레임은 0.05초 간격, 시작 자세에서 끝남).
        """
        c = self.cell
        ramp_in, cycle = c.toss.ramp_in, c.toss.cycle
        ramp_out = c.toss.ramp_out
        dt = c.toss.dt
        n = max(1, round(duration / (len(cycle) * dt)))
        pts = [] if at_hold else list(c.motions['approach'][1:])
        pts += list(ramp_in) + list(cycle) * n + list(ramp_out)
        start = tuple(c.hold if at_hold else c.motions['approach'][0])
        kfs = [Keyframe(_FIRST_SEC, tuple(start), 'start', None, 'food:wok')]
        t = _FIRST_SEC
        n_app = 0 if at_hold else len(c.motions['approach']) - 1
        for i, q in enumerate(pts, start=1):
            t += MOTION_DT if i <= n_app else dt
            kfs.append(Keyframe(t, tuple(q), f'p{i}'))
        kfs[-1].label = 'end'
        return SubJob(c.left, 'STIR_FRY', start, None, kfs)

    # [수정 2026-12-01] 작업 지시 24 arm A-12 삭제: duration 인자(본문에서
    # 버렸음.
    # 구간 길이는 동작에 필요한 시간으로 정해짐)
    def plan(self, job: str) -> CellPlan:
        """셀 작업 하나를 구간 목록으로 푼다.

        Args:
            job: CELL_JOBS 중 하나.

        Returns:
            CellPlan.

        Raises:
            ValueError: 모르는 셀 작업이거나 IK 가 실패한 자세가 있을 때.
        """
        if job not in CELL_JOBS:
            raise ValueError(f'unknown cell job: {job}')
        if not self.ok:
            raise ValueError(f'IK failed: {", ".join(self.failed())}')
        c, p = self.cell, self.poses
        left, right = c.left, c.right
        tm = c.cfg['timing']
        grip = tm['grip_sec']
        if job == 'STIR_ASSIST':
            # [정정 4] 간략화: 거치대에서 그리퍼 닫기 → 웍 위 → 웍 안 한쪽
            # → 반대쪽으로 한 번 쓸기 → 웍 위 → 거치대에서 열기 → 대기
            n = int(c.cfg['motion']['stir_points'])
            kfs = self._seq(p['a_wait'], [
                ('a_stand', grip, 'spatula', 'grip:spatula'),
                ('a_hover', None, ..., ''),
                ('a_stir_0', None, ..., ''),
                (f'a_stir_{n // 2}', None, ..., ''),
                ('a_hover', None, ..., ''),
                ('a_stand', grip, None, 'release:spatula'),
                ('a_wait', None, ..., '')])
            a1 = SubJob(right, 'STIR_ASSIST', p['a_wait'], None, kfs)
            b1 = self._hold(left, 'WOK_HOLD', p['b_hold'], a1.duration)
            return CellPlan(job, [Phase('stir', {right: a1, left: b1},
                                        exempt=(('tool', 'tool'),))])
        if job == 'PLATE':
            # [정정 4] 간략화: 빈 접시 집기 → 낮게 들어 → 담는 위치
            fetch = self._seq(p['a_wait'], [
                ('a_plate', grip, 'plate', 'grip:plate'),
                ('a_pour_pre', None, ..., ''),
                ('a_pour', None, ..., '')])
            a1 = SubJob(right, 'FETCH_BOWL', p['a_wait'], None, fetch)
            b1 = self._hold(left, 'WOK_HOLD', p['b_hold'], a1.duration)
            # 기울이는 시간은 pour_tilt_sec 이상, 관절 속도로도 맞춤
            tilt = max(tm['pour_tilt_sec'],
                       self._move(p['b_hold'], p['b_pour']))
            t1 = _FIRST_SEC + tilt
            t2 = t1 + tm['pour_hold_sec']
            pour = [Keyframe(_FIRST_SEC, p['b_hold'], 'hold'),
                    Keyframe(t1, p['b_pour'], 'tilt'),
                    Keyframe(t2, p['b_pour'], 'tilt_done', None,
                             'food:plate'),
                    Keyframe(t2 + tilt, p['b_hold'], 'hold_end')]
            b2 = SubJob(left, 'POUR', p['b_hold'], None, pour)
            a2 = self._hold(right, 'FETCH_BOWL', p['a_pour'], b2.duration,
                            held='plate')
            return CellPlan(job, [
                Phase('fetch', {right: a1, left: b1}),
                Phase('pour', {right: a2, left: b2},
                      exempt=(('tool', 'tool'),))])
        # [정정 4] 간략화: 들어 올려 내놓는 곳에 놓고 대기
        place = self._seq(p['a_pour'], [
            ('a_pour_pre', None, ..., ''),
            ('a_hand', grip, None, 'release:plate'),
            ('a_wait', None, ..., '')], held='plate')
        a1 = SubJob(right, 'PLACE_HANDOFF', p['a_pour'], 'plate', place)
        b1 = self._hold(left, 'WOK_HOLD', p['b_hold'], a1.duration)
        return CellPlan(job, [Phase('place', {right: a1, left: b1})])


def samples(sub: SubJob, mids: int = 1) -> list[tuple[tuple, str | None]]:
    """하위 작업이 지나는 자세 표본(키프레임과 그 사이 점).

    Args:
        sub: 하위 작업.
        mids: 키프레임 사이에 넣을 점 수.

    Returns:
        (관절값, 그때 든 것) 목록. 같은 표본은 한 번만.
    """
    out, seen = [], set()
    prev_q, prev_held = sub.start_q, sub.start_held

    def add(q, held):
        key = (tuple(round(v, 2) for v in q), held)
        if key not in seen:
            seen.add(key)
            out.append((tuple(q), held))
    add(prev_q, prev_held)
    for k in sub.keyframes:
        for i in range(1, mids + 1):
            a = i / (mids + 1)
            add([p + (q - p) * a for p, q in zip(prev_q, k.q, strict=True)],
                prev_held)
        add(k.q, prev_held)
        add(k.q, k.held)
        prev_q, prev_held = k.q, k.held
    return out
