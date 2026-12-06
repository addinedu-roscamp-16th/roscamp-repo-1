"""팀 동작 파일(jetcobot_tool 형식 JSON)을 읽고 시간 구간으로 자른다.

[수정 2026-12-04] 새 파일: 팀 조리 동작 JSON 적용(작업 지시 2026-12-04).
팀 저장소 roscamp-repo-1 의 tools/jetcobot_tool 이 만든 파일
(format 'trajectory_msgs/JointTrajectory (+ meta)')을 씁니다.
  - points: 주 로봇(robot)의 궤적. 라디안, 0.05초 간격.
  - partner: 협동 동작의 짝 로봇(robot, points, gripper).
  - gripper: [[시각 s, 값 0(닫힘)~100(열림)], ...] (짝 로봇은
    partner.gripper, 주 로봇은 최상위 gripper 가 있을 때).
  - play_hint: 팀 재생기의 speed·lead·hz.
두 로봇은 같이 출발해 각자 자기 시간표대로 움직입니다(팀 협동 재생).

팔 Pi 의 구동부(cook_arm_driver)도 쓰므로 표준 라이브러리만 씁니다.
"""

import dataclasses
import json
import math

# 팀 재생기 기본값(play_hint 가 없을 때,
# tools/jetcobot_tool/tools/motion_lib.py)
DEFAULT_HINT = {'speed': 50, 'lead': 0.12, 'hz': 30}
# 구간을 이어 붙일 때 앞 구간 끝과 뒤 구간 시작 자세의 허용 차이(도)
JOIN_TOL_DEG = 2.0
# 시각 비교 여유(초)
_EPS = 1e-6


@dataclasses.dataclass
class Track:
    """한 로봇의 궤적.

    Attributes:
        robot: 팀 로봇 이름(예: jetcobot_aab4).
        times: 시각(초) 목록.
        angles: 관절값(도) 목록, times 와 같은 길이.
        grips: (시각, 그리퍼 값) 목록.
        hint: play_hint(speed, lead, hz).
    """

    robot: str
    times: list
    angles: list
    grips: list
    hint: dict


@dataclasses.dataclass
class Segment:
    """궤적에서 잘라 이은 구간(시각 0 = 첫 구간의 시작).

    Attributes:
        times: 시각(초).
        angles: 관절값(도).
        grips: (시각, 값) 목록(구간 안에서 일어나는 그리퍼 명령).
        grip0: 구간 시작 때의 그리퍼 값(첫 구간 시작 전 마지막 명령,
            없으면 None).
        windows: 원본 시각 구간 [[시작, 끝], ...].
        hint: play_hint.
    """

    times: list
    angles: list
    grips: list
    grip0: int | None
    windows: list
    hint: dict

    @property
    def duration(self) -> float:
        """구간 길이(초)."""
        return self.times[-1] if self.times else 0.0


def _sec(tfs: dict) -> float:
    return float(tfs.get('sec', 0)) + float(tfs.get('nanosec', 0)) * 1e-9


def _track(robot: str, points: list, grips, hint: dict) -> Track:
    times = [round(_sec(p['time_from_start']), 6) for p in points]
    angles = [[math.degrees(v) for v in p['positions']] for p in points]
    for a in angles:
        if len(a) != 6:
            raise ValueError(f'{robot}: 관절값 6개가 필요합니다: {a}')
    for i in range(1, len(times)):
        if times[i] <= times[i - 1]:
            raise ValueError(f'{robot}: 시각이 늘지 않습니다({i}번 점)')
    g = sorted((float(t), int(v)) for t, v in (grips or []))
    return Track(robot, times, angles, g, hint)


def load_tracks(path: str) -> dict:
    """동작 파일에서 로봇별 궤적을 읽는다.

    Args:
        path: 팀 동작 JSON 경로.

    Returns:
        dict: 로봇 이름 → Track. 주 로봇과(있으면) 짝 로봇.

    Raises:
        OSError: 파일을 읽지 못할 때.
        ValueError: 형식이 맞지 않을 때.
    """
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    try:
        hint = dict(DEFAULT_HINT, **(data.get('play_hint') or {}))
        out = {data['robot']: _track(data['robot'], data['points'],
                                     data.get('gripper'), hint)}
        pa = data.get('partner')
        if pa:
            out[pa['robot']] = _track(pa['robot'], pa['points'],
                                      pa.get('gripper'), hint)
    except (KeyError, TypeError) as e:
        raise ValueError(f'{path}: 팀 동작 형식이 아닙니다: {e}') from e
    return out


def angle_at(times: list, angles: list, t: float) -> list[float]:
    """시각 t 의 관절값(점 사이 직선 보간, 범위 밖은 끝 값).

    Args:
        times: 시각 목록(오름차순).
        angles: 관절값 목록.
        t: 시각(초).

    Returns:
        관절값(도) 6개.
    """
    if t <= times[0]:
        return list(angles[0])
    if t >= times[-1]:
        return list(angles[-1])
    lo, hi = 0, len(times) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if times[mid] <= t:
            lo = mid
        else:
            hi = mid
    span = times[hi] - times[lo]
    a = (t - times[lo]) / span if span > 0 else 1.0
    return [p + (q - p) * a for p, q in zip(angles[lo], angles[hi],
                                            strict=True)]


def _window(track: Track, t0: float, t1: float):
    """원본 시각 [t0, t1] 의 점(끝점은 보간해 넣음)."""
    if not (track.times[0] - _EPS <= t0 < t1 <= track.times[-1] + _EPS):
        raise ValueError(f'{track.robot}: 구간 [{t0}, {t1}] 이 궤적'
                         f' [{track.times[0]}, {track.times[-1]}] 밖입니다')
    ts = [t0]
    qs = [angle_at(track.times, track.angles, t0)]
    for t, q in zip(track.times, track.angles, strict=True):
        if t0 + _EPS < t < t1 - _EPS:
            ts.append(t)
            qs.append(list(q))
    ts.append(t1)
    qs.append(angle_at(track.times, track.angles, t1))
    return ts, qs


def cut(track: Track, windows: list,
        join_tol: float = JOIN_TOL_DEG) -> Segment:
    """궤적에서 원본 시각 구간들을 잘라 차례로 잇는다.

    뒤 구간은 앞 구간 끝에 바로 이어 붙입니다(사이 시간은 버림). 그래서
    이음매의 두 자세가 join_tol 안에서 같아야 합니다(팔이 멈춰 있는 시각에
    자르면 됨). 구간 사이에 있던 그리퍼 명령은 이음매 시각에 냅니다.

    Args:
        track: 로봇 궤적.
        windows: [[시작, 끝], ...] 원본 시각(초), 시간 순서.
        join_tol: 이음매 자세 차이 허용(도).

    Returns:
        Segment.

    Raises:
        ValueError: 구간이 궤적 밖이거나 순서가 틀리거나 이음매가 맞지
            않을 때.
    """
    if not windows:
        raise ValueError(f'{track.robot}: 구간이 없습니다')
    times, angles, grips = [], [], []
    prev_end = None
    for w in windows:
        t0, t1 = float(w[0]), float(w[1])
        if prev_end is not None and t0 < prev_end - _EPS:
            raise ValueError(f'{track.robot}: 구간 {w} 이 앞 구간과 겹칩니다')
        ts, qs = _window(track, t0, t1)
        shift = (times[-1] if times else 0.0) - t0
        if angles:
            gap = max(abs(a - b) for a, b in zip(angles[-1], qs[0],
                                                 strict=True))
            if gap > join_tol:
                raise ValueError(
                    f'{track.robot}: 이음매 {prev_end:g}→{t0:g} s 자세 차이'
                    f' {gap:.2f}도 > {join_tol}도')
            ts, qs = ts[1:], qs[1:]
        times += [round(t + shift, 6) for t in ts]
        angles += qs
        lo = prev_end if prev_end is not None else None
        for gt, gv in track.grips:
            if t0 - _EPS <= gt <= t1 + _EPS or (
                    lo is not None and lo < gt < t0):
                grips.append((round(max(gt, t0) + shift, 6), gv))
        prev_end = t1
    first = float(windows[0][0])
    before = [gv for gt, gv in track.grips if gt < first - _EPS]
    return Segment(times, angles, grips, before[-1] if before else None,
                   [[float(a), float(b)] for a, b in windows],
                   dict(track.hint))


def max_joint_speed(times: list, angles: list) -> tuple:
    """점 사이 관절 속도의 최대값.

    Args:
        times: 시각(초).
        angles: 관절값(도).

    Returns:
        (관절별 최대 속도 도/초 6개, 전체 최대 도/초, 그 시각 초).
    """
    best = [0.0] * 6
    top, at = 0.0, 0.0
    for i in range(1, len(times)):
        dt = times[i] - times[i - 1]
        if dt <= 0:
            continue
        for j in range(6):
            v = abs(angles[i][j] - angles[i - 1][j]) / dt
            if v > best[j]:
                best[j] = v
            if v > top:
                top, at = v, times[i - 1]
    return best, top, at
