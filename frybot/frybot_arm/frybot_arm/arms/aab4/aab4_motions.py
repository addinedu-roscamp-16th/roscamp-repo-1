"""왼팔 aab4. J1~J6 단위는 도.

[수정 2026-12-14] 실행 규칙은 aa85_motions.py 머리말과 같음(첫 이동 속도 20 이하,
시작 자세 검사 없음, 움직이기 전 관절 한계·J6 경계·오류 코드 검사).
[수정 2026-12-18] aab4 혼자 하는 웍질(궤적 재생, TRACKS)도 이 파일에 둔다(사용자 요청:
aab4_wok.py 를 합침). 양팔 웍질(WOK_COOP)은 아래 wok_toss.
"""
from functools import lru_cache
from hashlib import sha256
import json
import os
import time
from pathlib import Path

import yaml

try:
    from frybot_arm import team_motion as _tm
    from frybot_arm.core import joint_motion as _jm
except ImportError:   # 파일로 직접 실행(python3 aab4_motions.py)
    # [수정 2026-12-19] 패키지 정리: 패키지 루트를 경로에 넣고 패키지 모듈을 씀(옆 폴더에 옛 파일 없음)
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
    from frybot_arm import team_motion as _tm
    from frybot_arm.core import joint_motion as _jm

POSE_1 = [0, 0, 0, 0, 0, 0]
POSE_2 = [-4.88, -33.21, -107.44, 50.68, 0.01, 5.10]  # 초기 준비
WOK_STANDBY = [-74.76, -33.26, -107.45, 50.71, 0.1, 5.03]  # 볶음밥 22 대기
POSE_55 = [-26.98, -48.33, -63.28, 30.84, 6.24, -97.29]
POSE_56 = [-53.78, -58.09, -52.03, 51.15, 37.79, -131.13]
POSE_61 = [-34.18, -15.82, -86.74, 17.22, 9.84, -99.66]

# [수정 2026-12-19] 치킨 담기 자세 CHICKEN_1~4 와 plate_chicken 삭제(사용자 결정).
# 실제 공정은 관제가 팀 원본 config/motions/chicken_plate_2.json 을 재생한다.


# [수정 2026-12-14] 신규: 어느 자세에서든 준비 자세(POSE_2, 구동부 base)로.
# 1) J1·J6 그대로 J2~J5 를 접고 2) 전체. 웍·접시 간섭은 현장 확인 필요
# ros2 action send_goal /cook_arm_b/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_b, job: MOTION_HOME}" --feedback
def home(robot):
    robot.moveJ(POSE_2, only=(2, 3, 4, 5))  # 팔 접기(J1·J6 유지)
    robot.moveJ(POSE_2)


# ros2 action send_goal /cook_arm_b/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_b, job: MOTION_WOK_READY}" --feedback
def wok_ready(robot):
    robot.moveJ(POSE_2)


# ros2 action send_goal /cook_arm_b/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_b, job: MOTION_WOK_STANDBY}" --feedback
def wok_standby(robot):
    robot.moveJ(WOK_STANDBY)


# ros2 action send_goal /cook_arm_b/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_b, job: MOTION_WOK_TO_PLATE}" --feedback
def wok_to_plate(robot):
    robot.moveJ(WOK_STANDBY)
    robot.moveJ(POSE_55)  # 접시 접근
    robot.moveJ(POSE_56)  # 웍 기울이기


# ros2 action send_goal /cook_arm_b/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_b, job: MOTION_WOK_RETURN}" --feedback
def wok_return(robot):
    robot.moveJ(POSE_61)
    robot.moveJ(WOK_STANDBY)


# 동작 이름 → 실행 함수. ros2 의 job 이름은 MOTION_ + 대문자
# [수정 2026-12-14] '허용하는 시작 자세' 칸 삭제(3° 시작 검사 폐지), home 추가
JOBS = {
    'home': home,
    'wok_ready': wok_ready,
    'wok_standby': wok_standby,
    'wok_to_plate': wok_to_plate,
    'wok_return': wok_return,
}


# ── aab4 혼자 하는 웍질(궤적 재생) ──────────────────────────────────────────
# [신규 2026-12-17] 사용자 요청(aab4 탭). [수정 2026-12-18] aab4_wok.py 에서 이 파일로 옮김.
# moveJ 로는 웍질의 연속 흔들기를 못 내므로 wok_9.json 의 cook_arm_b 궤적 중 첫 웍질
# 구간(0~4.95초, 원본 100줄)을 숫자 그대로 잘라 팀 드라이버의 궤적 재생(JobRunner._play:
# lead 0.12초, 30 Hz, fresh mode 1, stream_angles)으로 보낸다. aa85 는 움직이지 않는다.
# 그래서 JOBS(moveJ 단계)와 따로 TRACKS 에 두고, 실행 함수는 (runner, canceled, feedback, speed)
# 를 받는다.
#   - 시작: WOK_STANDBY 에서 tolerance_deg(3°) 밖이면 움직이지 않고 ENTRY_MISMATCH.
#     끝 자세도 WOK_STANDBY(원본 4.95초 줄).
#   - repeat: 같은 구간을 끊지 않고 이어서 몇 번(끝 줄 = 다음 시작 줄이라 둘째부터 첫 줄을
#     빼고 붙임). slow: 시간 늘이기 배수(관절 경로는 같음).
#   - [수정 2026-12-18] 끝: _play 는 끝 자세 3° 안에 들면 바로 끝나 팔이 아직 움직일 수 있다.
#     볶음밥(Master)의 다음 단계가 ARM_MOVING 으로 거절되지 않게 끝 자세로 _settle 한 뒤
#     END_DWELL(0.5초, 팀 STEP_DWELL 과 같음) 머문다.
#   - [수정 2026-12-18] 오류 코드 읽기: 팀 _play 는 0.5초마다 읽은 값이 한 번만 응답 없음(-1)
#     이어도 멈춘다(서비스로 3배속 6번 때 한 번 -1 로 멈췄음). 웍질 재생 중과 마지막 확인에서만,
#     응답 없음이면 한 번 더 읽는다(팀 _settle 의 READ_FAIL_MAX 2 와 같은 규칙). 0 이 아닌
#     오류 코드는 그대로 바로 멈춘다.
#   - [수정 2026-12-18] 속도(배속)·반복 횟수는 웍질 설정 파일에서 부를 때마다 읽는다(빌드·서비스
#     재시작 필요 없음). 찾는 순서: $FRYBOT_WOK_DIR/wok_toss.yaml → ~/frybot_wok/wok_toss.yaml
#     → 설치본 config/aab4_wok.yaml. 안전 한도(3배속, 6번, 궤적 해시·관절 검사)는 이 코드에 고정.
#     한도 밖 값이나 해시가 다른 궤적이면 움직이지 않고 BAD_WOK_SETTINGS.
#     지금 값: 웍질(SOLO) 2배속 1번, 연속 웍질(SOLO_TWICE) 3배속 6번(사용자 결정 2026-12-18).

# wok_sync.DIGEST 와 같은 값(같은 파일). 파일이 바뀌면 재생하지 않는다.
DIGEST = '5d063274ab47844913495e87f2be06db6fb7b98ca2c6321542a81b67d1408dad'
ARM = 'cook_arm_b'
TOSS_END = 4.95          # 원본 첫 웍질 구간 끝(초), wok_sync.wok_toss 의 wok_toss_1
STANDBY_TOL = 1.0        # 구간 시작·끝 줄과 WOK_STANDBY 의 차이 상한(도)
ROW_STEP_MAX = 3.0       # 원본 한 줄(0.05초) 사이 관절 변화 상한(도)
REPEAT_MAX = 6           # [수정 2026-12-18] 4 → 6(사용자 요청, 3배속 6회 실물 OK)
END_DWELL = 0.5          # [수정 2026-12-18] cook_arm_driver.STEP_DWELL 과 같음(끝 자세에서 머무름)
# 1 미만 = 원본보다 빠르게. 2배(0.5)까지 사용자 허락(2026-12-17),
# [수정 2026-12-18] 3배(1/3)까지 사용자 허락(실물 3배속 6회 OK). 더 빠르게는 허락 없이 금지
SLOW_RANGE = (0.33, 4.0)
# [수정 2026-12-18] 설정 파일의 speed(배속) 한도: 1/SLOW_RANGE. 3배속 넘게는 허락 없이 금지
SPEED_RANGE = (0.25, 3.0)
SETTINGS_NAME = 'wok_toss.yaml'
WOK_DIR_ENV = 'FRYBOT_WOK_DIR'


# 오류 번호가 안 읽힐 때(보드 응답 없음) 다시 읽는 한도와, 재생을 멈춰 세우는 기준(초)
READ_AGAIN_SEC, READ_AGAIN_MAX = 8.0, 6
PLAY_HOLD_SEC = 0.1


def _share(rel: str) -> Path:
    """설치본 share/frybot_arm/<rel>, 없으면 소스 옆 파일."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory('frybot_arm'))/rel
        if p.exists():
            return p
    except Exception:   # noqa: BLE001  설치본이 없으면 소스 옆 파일
        pass
    # [수정 2026-12-19] 패키지 정리: arms/aab4/ 로 옮겨져 패키지 루트는 세 단계 위
    return Path(__file__).resolve().parents[3]/rel


def toss_segment(slow: float = 1.0, path=None, repeat: int = 1,
                 digest: str = DIGEST) -> '_tm.Segment':
    """첫 웍질 구간을 재생 구간으로 만든다(숫자는 원본 그대로, 시각만 slow 배, repeat 번 연속).

    Raises:
        ValueError: 파일 해시, 관절 한계, J6 경계, 줄 사이 변화, 시작·끝 자세 검사 실패.
    """
    if not SLOW_RANGE[0] <= slow <= SLOW_RANGE[1]:
        raise ValueError(f'BAD_SLOW {slow}')
    if type(repeat) is not int or not 1 <= repeat <= REPEAT_MAX:
        raise ValueError(f'BAD_REPEAT {repeat}')
    data = Path(path or _share('config/motions/wok_9.json')).read_bytes()
    if sha256(data).hexdigest() != digest:
        raise ValueError('WOK_DATA_MISMATCH')
    doc = json.loads(data)
    dt = float(doc['dt'])
    rows = doc['tracks'][ARM]
    n = int(round(TOSS_END/dt)) + 1
    angles = [list(map(float, q)) for q in rows[:n]]
    for q in angles:
        _jm.check_angles(q)
    issue = _jm.j6_path_error(((i, q[5]) for i, q in enumerate(angles)), continuous=True)
    if issue:
        raise ValueError(issue)
    jump = max(max(abs(a - b) for a, b in zip(p, q)) for p, q in zip(angles, angles[1:]))
    if jump > ROW_STEP_MAX:
        raise ValueError(f'ROW_JUMP {jump:.2f}')
    for label, q in (('START', angles[0]), ('END', angles[-1])):
        d = max(abs(a - b) for a, b in zip(q, WOK_STANDBY))
        if d > STANDBY_TOL:
            raise ValueError(f'{label}_NOT_STANDBY {d:.2f}')
    seam = max(abs(a - b) for a, b in zip(angles[-1], angles[0]))
    if repeat > 1 and seam > ROW_STEP_MAX:
        raise ValueError(f'SEAM_JUMP {seam:.2f}')
    angles = angles + [list(q) for _ in range(repeat - 1) for q in angles[1:]]
    times = [round(i*dt*slow, 4) for i in range(len(angles))]
    return _tm.Segment(times=times, angles=angles, grips=[], grip0=None,
                       windows=[[0.0, TOSS_END]]*repeat, hint=dict(_tm.DEFAULT_HINT))


def settings_path() -> Path:
    """웍질 설정 파일 위치(위 설명의 찾는 순서)."""
    for d in (os.environ.get(WOK_DIR_ENV), Path.home()/'frybot_wok'):
        if d and (Path(d)/SETTINGS_NAME).is_file():
            return Path(d)/SETTINGS_NAME
    return _share('config/aab4_wok.yaml')


def motion_settings(name: str, path=None) -> dict:
    """설정 파일에서 동작 하나의 값을 읽고 한도를 확인한다.

    Returns:
        {'source', 'speed', 'slow', 'repeat', 'trajectory', 'sha256'}.

    Raises:
        ValueError: 파일·형식·한도 문제.
    """
    src = Path(path) if path else settings_path()
    try:
        doc = yaml.safe_load(src.read_text(encoding='utf-8')) or {}
    except (OSError, yaml.YAMLError) as e:
        raise ValueError(f'{src}: {e}') from e
    m = (doc.get('motions') or {}).get(name)
    if not isinstance(m, dict):
        raise ValueError(f'{src}: {name} 없음')
    speed, repeat = m.get('speed'), m.get('repeat')
    if isinstance(speed, bool) or not isinstance(speed, (int, float)) \
            or not SPEED_RANGE[0] <= speed <= SPEED_RANGE[1]:
        raise ValueError(f'{name} speed {speed!r}: {SPEED_RANGE[0]}~{SPEED_RANGE[1]} 배속만')
    if type(repeat) is not int or not 1 <= repeat <= REPEAT_MAX:
        raise ValueError(f'{name} repeat {repeat!r}: 1~{REPEAT_MAX} 번만')
    traj = Path(str(doc.get('trajectory') or 'wok_9.json'))
    if not traj.is_absolute():
        traj = src.parent/traj if (src.parent/traj).is_file() \
            else _share('config/motions/wok_9.json')
    digest = str(doc.get('sha256') or DIGEST)
    return {'source': str(src), 'speed': float(speed), 'slow': max(SLOW_RANGE[0], 1.0/speed),
            'repeat': repeat, 'trajectory': str(traj), 'sha256': digest}


def _read_again(read, canceled, note=None):
    """응답 없음(정수 아님·음수)일 때만 정해진 시간 안에서 다시 읽게 감싼다.

    읽힌 오류 번호는 첫 번에 그대로 돌려준다. SDK 가 한 번에 3회(약 1.5초) 묻는다.
    READ_AGAIN_SEC 안에 안 읽히거나 취소되면 마지막 값(-1)을 돌려줘 실패하게 한다.
    """
    def wrapped():
        began, count, code = time.monotonic(), 1, read()
        while type(code) is not int or code < 0:
            if (count >= READ_AGAIN_MAX or canceled()
                    or time.monotonic() - began >= READ_AGAIN_SEC):
                break
            code, count = read(), count + 1
        if count > 1 and note is not None:
            note(count=count, seconds=round(time.monotonic() - began, 3), code=code)
        return code
    return wrapped


def toss_play(runner, canceled, feedback, seg) -> str:
    """WOK_STANDBY 에서 웍질 구간 seg 를 재생하고 WOK_STANDBY 로 끝낸다.

    Returns:
        'OK', 'CANCELED', 'ENTRY_MISMATCH ...' 또는 팀 드라이버의 실패 사유.
    """
    if canceled():
        return 'CANCELED'
    feedback('check', 0.0)
    if hasattr(runner, 'motion_angles'):
        start, why = runner.motion_angles(runner.record_stage('entry'), 'wok_toss_solo', canceled)
        if why:
            return why
    else:   # 12-16 배포본 JobRunner 에는 motion_angles 가 없다
        start = runner.read_angles()
        if start is None:
            return 'ARM_OFFLINE'
    try:
        _jm.check_angles(start)
    except ValueError as e:
        return str(e)
    off = max(abs(a - b) for a, b in zip(start, seg.angles[0]))
    if off >= runner.cfg['tolerance_deg']:
        return f'ENTRY_MISMATCH {off:.2f}deg: 먼저 wok_standby'
    why = _jm.check_ready(runner)
    if why:
        return why
    with runner.lock:
        if canceled():
            return 'CANCELED'
        runner.record_stage('focus', sdk=runner.b.focus_all_servos())
    # [수정 2026-12-23] 움직이기 전에 단계를 적음(멈춘 뒤 recover 가 씀)
    why = _mark(runner, 'toss')
    if why:
        return why
    reason = _stream(runner, canceled, feedback, seg)
    return (_unmark(runner) or 'OK') if reason == 'OK' else reason


def _stream(runner, canceled, feedback, seg) -> str:
    """궤적을 재생하고 끝 자세에서 멈춘 것까지 확인한다(웍질·붓기·복귀 공용)."""
    # [수정 2026-12-22] 12-22 21:24 웍질 중 보드가 몇 초 답하지 않아 실패. 다시 읽는 동안
    # 새 자세를 보내지 않고(팔은 마지막 자세 유지), 읽히면 멈춘 곳에서 이어 감(play_hold)
    b, hold = runner.b, getattr(runner, 'play_hold', 0.0)
    read = b.get_error_information
    b.get_error_information = _read_again(
        read, canceled, lambda **kw: runner.record_stage('error_read_again', **kw))
    runner.play_hold = PLAY_HOLD_SEC
    try:
        reason = runner._play(seg, canceled, feedback)
        if reason == 'OK':   # 끝 자세에 닿고 멈출 때까지 + 머무름(팀 자세 단계와 같게)
            reason = runner._settle(list(seg.angles[-1]), canceled, runner.cfg['speed'])
        if reason == 'OK' and runner._pause(END_DWELL, canceled):
            reason = 'CANCELED'
        if reason == 'OK':
            reason = _jm.error_reason(_jm.read_error(runner)) or 'OK'
    finally:
        b.get_error_information = read
        runner.play_hold = hold
    if reason.startswith('STATE_UNCONFIRMED error=') and canceled():
        return 'CANCELED'    # 다시 읽던 중 취소(팔은 이미 세움)
    return reason


def play_named(runner, canceled, feedback, name: str) -> str:
    """설정 파일의 그 동작 값(배속·반복)으로 웍질한다. 설정 문제면 움직이지 않음."""
    try:
        st = motion_settings(name)
        seg = toss_segment(st['slow'], st['trajectory'], st['repeat'], st['sha256'])
    except ValueError as e:
        return f'BAD_WOK_SETTINGS {e}'
    runner.record_stage('wok_settings', **st, duration=round(seg.duration, 2))
    return toss_play(runner, canceled, feedback, seg)


# ros2 action send_goal /cook_arm_b/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_b, job: MOTION_WOK_TOSS_SOLO}" --feedback
# 웍질(설정 파일의 MOTION_WOK_TOSS_SOLO)
def wok_toss_solo(runner, canceled, feedback, speed=None):
    return play_named(runner, canceled, feedback, 'MOTION_WOK_TOSS_SOLO')


# ros2 action send_goal /cook_arm_b/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_b, job: MOTION_WOK_TOSS_SOLO_TWICE}" --feedback
# 연속 웍질(설정 파일의 MOTION_WOK_TOSS_SOLO_TWICE). 이름은 볶음밥(fried_rice_22_wok.json)이 부르는 그대로
def wok_toss_solo_twice(runner, canceled, feedback, speed=None):
    return play_named(runner, canceled, feedback, 'MOTION_WOK_TOSS_SOLO_TWICE')


# ── 붓기·복귀: 가운데 자세를 멈추지 않고 지나감 ───────────────────────────────
# [신규 2026-12-22] 사용자: 붓는 속도가 빠름, 가운데 자세(POSE_55·POSE_61)를 경유점으로.
# 자세는 위 JOBS 의 wok_to_plate·wok_return 과 같고(대조 시험용으로 남김), 실행은 이쪽이 함.
# 경유점은 정확히 찍지 않고 모든 관절이 5도 안에서 둥글게 지나감(aa85_smooth.blend).
# 속도(도/초)는 config/aab4_wok.yaml 의 paths. 로봇의 ~/frybot_wok/wok_toss.yaml 에
# paths 가 있으면 그것을 씀(없으면 팀 설정 파일).
PATH_DPS_RANGE = (5.0, 45.0)


def path_speeds(name: str, path=None) -> list:
    """경유점 동작의 구간별 속도(도/초) 2개를 설정에서 읽는다.

    Raises:
        ValueError: 파일·형식·한도 문제.
    """
    for src in ([Path(path)] if path else [settings_path(), _share('config/aab4_wok.yaml')]):
        try:
            doc = yaml.safe_load(src.read_text(encoding='utf-8')) or {}
        except (OSError, yaml.YAMLError) as e:
            raise ValueError(f'{src}: {e}') from e
        if not isinstance(doc, dict) or not isinstance(doc.get('paths', {}), dict):
            raise ValueError(f'{src}: paths 는 동작 이름 → [도/초, 도/초] 여야 함')
        if name not in doc.get('paths', {}):
            continue            # 적혀 있지 않을 때만 팀 설정으로(적힌 값이 틀리면 움직이지 않음)
        v = doc['paths'][name]
        lo, hi = PATH_DPS_RANGE
        if (not isinstance(v, list) or len(v) != 2 or any(
                isinstance(x, bool) or not isinstance(x, (int, float)) or not lo <= x <= hi
                for x in v)):
            raise ValueError(f'{src}: {name} {v!r}: {lo:g}~{hi:g} 도/초 2개')
        return [float(x) for x in v]
    raise ValueError(f'{name} 속도(paths) 없음')


def _overlap(points, speeds) -> tuple:
    """[신규 2026-12-24] 세 자세를 두 구간이 겹치게 이어 간다. Returns (times, angles).

    사용자: 붓기가 중간에 멈추지 않고 한 동작으로. 접시로 가는 움직임이 다 줄기 전에 기울이기를
    시작한다. aa85_smooth.blend 와 같은 식(최소저크 속도 변화)이고 시작·끝도 같다. 가운데의
    속도 변화만 가속 한도가 아니라 경유점에서 벗어나도 되는 각도(BLEND_DEG 5도)까지 길게 한다.
    걸리는 시간과 구간 속도(speeds)는 blend 와 같다.
    """
    import numpy as np
    from frybot_arm.arms.aa85 import aa85_smooth as sm
    p = [np.asarray(q, float) for q in points]
    sec = [max(sm.TMIN, float(np.abs(b - a).max()) / v) for a, b, v in zip(p, p[1:], speeds)]
    vel = [np.zeros(6), (p[1] - p[0]) / sec[0], (p[2] - p[1]) / sec[1], np.zeros(6)]
    jump = [float(np.abs(b - a).max()) for a, b in zip(vel, vel[1:])]
    turn = [max(1.875 * j / sm.APEAK, 0.2) for j in jump]
    wide = min(sm.BLEND_DEG / (0.078125 * jump[1]), 2 * sec[0] - turn[0], 2 * sec[1] - turn[2])
    if wide < turn[1]:              # 구간이 짧아 넓힐 자리가 없음
        return sm.blend(points, speeds=speeds)
    turn[1] = wide
    mid = [turn[0] / 2, turn[0] / 2 + sec[0], turn[0] / 2 + sec[0] + sec[1]]
    end = mid[2] + turn[2] / 2
    t = np.linspace(0, end, int(np.ceil(end / 0.002)) + 1)
    v = sum(np.outer(sm._ease(np.clip((t - (m - w / 2)) / w, 0, 1)), b - a)
            for m, w, a, b in zip(mid, turn, vel, vel[1:]))
    pos = p[0] + np.vstack([np.zeros(6), np.cumsum((v[1:] + v[:-1]) / 2 * (t[1] - t[0]), axis=0)])
    pos += np.outer(t / end, p[2] - pos[-1])     # 적분 오차를 끝점에 맞춤
    ts = np.linspace(0, end, max(2, int(np.ceil(end / sm.DT))) + 1)
    out = np.array([np.interp(ts, t, pos[:, j]) for j in range(6)]).T
    return [round(float(x), 4) for x in ts], out.round(3).tolist()


def path_segment(points, speeds, overlap: bool = False) -> '_tm.Segment':
    """출발 자세 → 경유점 → 끝 자세를 재생 구간으로 만든다.

    overlap: [추가 2026-12-24] 붓기(세 자세)는 두 구간을 겹쳐 이어 감(_overlap).

    Raises:
        ValueError: 관절 한계, J6 경계 검사 실패.
    """
    from frybot_arm.arms.aa85 import aa85_smooth   # numpy 는 이 동작에서만 씀
    for q in points:
        _jm.check_angles(q)
    for a, b in zip(points, points[1:]):
        issue = _jm.j6_problem(a[5], b[5])
        if issue:
            raise ValueError(issue)
    times, angles = (_overlap(points, speeds) if overlap and len(points) == 3
                     else aa85_smooth.blend(points, speeds=speeds))
    for q in angles:
        _jm.check_angles(q)
    issue = _jm.j6_path_error([(f'{t:.2f}s', q[5]) for t, q in zip(times, angles)], continuous=True)
    if issue:                   # 두 구간을 이어서 한 방향으로 너무 많이 도는 경우
        raise ValueError(issue)
    return _tm.Segment(times=times, angles=angles, grips=[], grip0=None,
                       windows=[[0.0, times[-1]]], hint=dict(_tm.DEFAULT_HINT))


LIFT_TILT_MIN = 10.0     # 출발과 끝의 웍 기울기 차이가 이보다 크면(도) 기운 웍으로 보고 먼저 들어 올림


def lift_mm(name: str) -> float:
    """먼저 수직으로 들어 올릴 높이(mm). 로봇 설정에 없으면 팀 설정, 둘 다 없으면 0."""
    for src in (settings_path(), _share('config/aab4_wok.yaml')):
        try:
            doc = yaml.safe_load(src.read_text(encoding='utf-8')) or {}
        except (OSError, yaml.YAMLError) as e:
            raise ValueError(f'{src}: {e}') from e
        v = (doc.get('lift_mm') or {}).get(name) if isinstance(doc, dict) else None
        if v is not None:
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not 0 <= v <= 70:
                raise ValueError(f'{src}: lift_mm {name} {v!r}: 0~70')
            return float(v)
    return 0.0


def lift_pose(start, end, mm: float) -> list:
    """[신규 2026-12-23] 기운 웍을 그대로 든 채 수직으로 mm 올린 관절값(지금 자세에서 매번 계산). 안 기울었으면 빈 목록.

    사용자: 웍 복귀가 그릇을 침(12-23 13:51). 예전 길은 처음 0.6초에 3 mm 만 오르며 기울기를 되돌렸음.

    Raises:
        ValueError: 올린 자세를 못 풂.
    """
    import numpy as np
    from frybot_arm.kinematics.team_kinematics import ArmModel
    arm = ArmModel(str(Path(__file__).resolve().parents[2] / 'kinematics' / 'flange_chain.urdf'))
    t = np.array(arm.flange(list(start)), float)
    tilt = np.degrees(np.arccos(np.clip(t[:3, 2] @ np.array(arm.flange(list(end)), float)[:3, 2], -1, 1)))
    if not mm or tilt < LIFT_TILT_MIN:
        return []
    r = arm.ik(t[:3, 3] + [0.0, 0.0, mm / 1000], axis=t[:3, 2], axis2=t[:3, 0], tool_axis2=(1, 0, 0),
               seeds=[list(start)])
    if not r.ok:
        raise ValueError(f'WOK_LIFT_IK {mm:g} mm')
    return [[round(float(v), 2) for v in r.q_deg]]


def _via(runner, canceled, feedback, speed, name, via, end, first=None) -> str:
    """지금 자세(first 가 있으면 그 자세에 맞춘 뒤) → via(멈추지 않음) → end.

    speed: 요청 속도. 팔 기본 속도(cfg speed)보다 작으면 그 비율만큼 느리게(빠르게는 안 함).
    """
    if canceled():
        return 'CANCELED'
    feedback('check', 0.0)
    try:
        rate = min(1.0, speed / runner.cfg['speed']) if speed else 1.0
        speeds = [round(v * rate, 2) for v in path_speeds(name)]
        up = lift_mm(name)
    except ValueError as e:
        return f'BAD_WOK_SETTINGS {e}'
    start, why = runner.motion_angles(runner.record_stage('entry'), name, canceled)
    why = why or _jm.check_ready(runner)
    if why:
        return why
    try:
        _jm.check_angles(start)
        issue = _jm.j6_problem(start[5], first[5]) if first else ''
        if issue:
            return issue
        lift = lift_pose(first or start, end, up)          # [수정 2026-12-23] 기운 웍은 먼저 수직으로
        path_segment([first or start, *lift, via, end], speeds[:1] * len(lift) + speeds, bool(first))   # 움직이기 전에 전체 검사
    except ValueError as e:
        return str(e)
    # [수정 2026-12-23] 기운 웍을 곧바로 웍 대기 자세로 보내지 않음. 단계는 움직이기 전에 적음
    why = guard(runner, name, start) if first else ''
    why = why or _mark(runner, 'pour' if first else 'return',
                       points=[list(map(float, q)) for q in (first or start, *lift, via, end)],
                       speeds=speeds[:1] * len(lift) + speeds)
    if why:
        return why
    with runner.lock:
        if canceled():
            return 'CANCELED'
        runner.record_stage('focus', sdk=runner.b.focus_all_servos())
    if first and max(abs(a - b) for a, b in zip(start, first)) >= runner.cfg['tolerance_deg']:
        feedback('to_start', 0.0)
        reason = runner._settle(list(first), canceled, _jm.FIRST_SPEED)
        if reason != 'OK':
            return _stopped(runner, reason)
        start, why = runner.motion_angles(runner.record_stage('start'), name, canceled)
        if why:
            return why
    try:
        lift = lift_pose(start, end, up)
        seg = path_segment([start, *lift, via, end], speeds[:1] * len(lift) + speeds, bool(first))
    except ValueError as e:
        return str(e)
    runner.record_stage('path', name=name, speeds_dps=speeds, duration=round(seg.duration, 2))
    reason = _stopped(runner, _stream(runner, canceled, feedback, seg))
    if reason == 'OK':   # [수정 2026-12-23] 붓기 끝 = 기운 채, 복귀 끝 = 웍 대기 자세
        reason = (_mark(runner, 'tilted') if first else _unmark(runner)) or 'OK'
    return reason


def _stopped(runner, reason: str) -> str:
    """실패면 팔을 세우고 정말 멈췄는지 확인한 결과를 붙인다(joint_motion.execute 와 같게)."""
    return reason if reason in ('OK', 'CANCELED') else reason + _jm._stop_check(runner)


def wok_to_plate_path(runner, canceled, feedback, speed=None):
    """붓기: 웍 대기 → POSE_55(지나감) → POSE_56(기울임)."""
    return _via(runner, canceled, feedback, speed, 'MOTION_WOK_TO_PLATE', POSE_55, POSE_56, WOK_STANDBY)


def wok_return_path(runner, canceled, feedback, speed=None):
    """복귀: 지금 자세(기운 웍) → 그대로 수직으로 들어 올림 → POSE_61(지나감) → 웍 대기."""
    return _via(runner, canceled, feedback, speed, 'MOTION_WOK_RETURN', POSE_61, WOK_STANDBY)


TRACKS = {
    'wok_toss_solo': wok_toss_solo,
    'wok_toss_solo_twice': wok_toss_solo_twice,
    'wok_to_plate': wok_to_plate_path,   # [수정 2026-12-22] JOBS 의 같은 이름보다 먼저 쓰임
    'wok_return': wok_return_path,
}


# ── 멈춘 뒤 돌아가기(RECOVER) ────────────────────────────────────────────────
# [신규 2026-12-23] 사용자 결정 7. 움직이기 전에 적어 둔 단계(runner.held)와 지금 관절값을 함께
# 보고 돌아갈 길을 정한다. 둘이 맞지 않으면 움직이지 않고 NEED_PERSON.
#   대기 자세(WOK_STANDBY·POSE_2)      그대로
#   그 둘 사이(J1 만 다름), 웍질 중       천천히 WOK_STANDBY
#   붓기, POSE_55 앞(기울이기 전)        온 길을 거꾸로 WOK_STANDBY
#   붓기, POSE_55 뒤·기운 채            그대로 수직으로 올린 뒤 POSE_61 → WOK_STANDBY
#   기록 없음, 웍 기울기 11도 이하      천천히 base(사람이 눌렀을 때만)
#   웍 복귀 중                        남은 길(올림 → POSE_61 → WOK_STANDBY)을 이어 감
# 기운 웍을 POSE_2·WOK_STANDBY 로 바로 보내지 않음(12-18 받침 링에 부딪힘).
# 단계 이름: toss(웍질) pour(붓기) tilted(기운 채) return(복귀) back(기울지 않은 웍을 되돌리는 중)
RECOVER = 'RECOVER'      # config/aab4_wok.yaml 의 paths·lift_mm 에서 쓰는 이름
TILT_STAGES = ('pour', 'tilted', 'return')
MATCH_TOL = 3.0          # recover_plan 용. 실행은 cfg tolerance_deg(같은 3도, 웍질 시작 허용)


# NEED_PERSON 끝에 붙이는 사람이 할 일
DO_RETURN = '할 일: 웍 둘레를 치우고 MOTION_WOK_RETURN'
DO_HOME = '할 일: 0 자세면 둘레를 보고 MOTION_HOME, 접시·받침 링 쪽이면 MOTION_WOK_RETURN'


def _arm():
    """기구학 모델."""
    from frybot_arm.kinematics.team_kinematics import ArmModel
    return ArmModel(str(Path(__file__).resolve().parents[2] / 'kinematics' / 'flange_chain.urdf'))


def _tilts(poses) -> list:
    """자세마다 웍이 웍 대기 자세보다 기운 각도(도)."""
    import numpy as np
    arm = _arm()
    flat = arm.flange(list(WOK_STANDBY))[:3, 2]
    return [float(np.degrees(np.arccos(np.clip(arm.flange(list(q))[:3, 2] @ flat, -1, 1)))) for q in poses]


@lru_cache(maxsize=1)
def level_limit() -> float:
    """정상 동작이 기울지 않은 것으로 지나는 가장 큰 기울기(POSE_55·POSE_61, 약 11도)."""
    return max(_tilts([POSE_55, POSE_61]))


def base_tilt(q) -> float:
    """q 에서 base 까지 관절 직선으로 가는 동안 웍의 가장 큰 기울기(도)."""
    return max(_tilts(_line(q, POSE_2)))


def release_at_rest(state) -> bool:
    """[신규 2026-12-23] 쉬는 자세인데 기록이 남아 있거나 깨졌으면 True(지워도 됨).

    aab4 의 기록은 웍이 어디쯤인지만 뜻하고, 웍은 손목에 고정이라 관절값이 쉬는 자세면 이미
    기울지 않은 것이 확인된다. 놓치거나 떨어뜨릴 물건이 없으므로 기록을 지워도 안전하다.
    """
    q = state.get('angles')
    return (q is not None and bool(state.get('stage') or state.get('holding'))
            and min(_off(q, p) for p in (WOK_STANDBY, POSE_2)) < MATCH_TOL)


def rest_poses() -> list:
    """[신규 2026-12-23] base 말고 더 있는 쉬는 자세. 볶음밥은 WOK_STANDBY 에서 끝난다."""
    return [list(map(float, WOK_STANDBY))]


def _state(runner) -> dict:
    """저장된 단계(기록기가 없으면 빈 값)."""
    held = getattr(runner, 'held', None)
    return (held.get() if held is not None else None) or {}


def _mark(runner, stage: str, **data) -> str:
    """단계를 저장한다. 저장하지 못하면 사유를 돌려줘 움직이지 않게 한다."""
    held = getattr(runner, 'held', None)
    if held is not None:
        try:
            held.set(stage=stage, **data)
        except (OSError, TypeError, ValueError) as e:
            return f'HELD_SAVE_FAILED {type(e).__name__}'
    return ''


def _unmark(runner) -> str:
    """웍 대기 자세나 base 에 닿았으므로 기록을 지운다."""
    held = getattr(runner, 'held', None)
    if held is not None:
        try:
            held.clear()
        except OSError as e:
            return f'HELD_SAVE_FAILED {type(e).__name__}'
    return ''


def _off(a, b) -> float:
    return max(abs(x - y) for x, y in zip(a, b))


def _line(a, b) -> list:
    """두 자세를 잇는 관절 직선을 1도 아래 간격으로 나눈 자세들."""
    n = max(1, int(_off(a, b)) + 1)
    return [[x + (y - x) * i / n for x, y in zip(a, b)] for i in range(n + 1)]


@lru_cache(maxsize=8)
def _lift_curve(low: tuple, high: tuple) -> tuple:
    """low 에서 high 높이까지 수직으로 올릴 때의 자세들. 관절 직선과 가운데에서 2도쯤 다르다."""
    try:
        return tuple(map(tuple, lift_segment(low, _height(high) - _height(low), 1.0).angles[::10]))
    except ValueError:
        return ()


def _where(q, points, speeds=None, lift=None, overlap=False) -> tuple:
    """경로에서 q 에 가장 가까운 곳.

    둥글게 지나간 실제 경로와 점을 이은 직선을 함께 본다(점에서 최대 5도 다름). speeds 가 없으면 직선만.
    lift: 수직으로 올리는 구간의 번호. 그 구간은 수직 길(recover)도 함께 본다.

    Returns:
        (관절 차이의 최대값(도), 몇 번째 구간인지 0 부터).
    """
    legs = [(p, k) for k, (a, b) in enumerate(zip(points, points[1:])) for p in _line(a, b)]
    if lift is not None and lift + 1 < len(points):
        up = _lift_curve(tuple(points[lift]), tuple(points[lift + 1]))
        legs += [(p, lift) for a, b in zip(up, up[1:]) for p in _line(a, b)]
    curve = path_segment(points, speeds, overlap).angles if speeds is not None else []
    off, near = min(((_off(q, p), p) for p in [p for p, _ in legs] + curve), key=lambda x: x[0])
    # 점 근처에서 두 구간이 비슷하면 뒤 구간으로 봄(기운 쪽, 먼저 들어 올림)
    best = min(_off(near, p) for p, _ in legs)
    return off, max(k for p, k in legs if _off(near, p) <= best + 0.5)


@lru_cache(maxsize=4)
def _lifted(mm: float) -> tuple:
    """POSE_56 에서 수직으로 mm 올린 자세."""
    return tuple(lift_pose(POSE_56, WOK_STANDBY, mm)[0])


def tilted_at(q, tol: float = MATCH_TOL) -> tuple:
    """단계 기록 없이 관절값만으로 웍이 기운 구간에 있는지 본다.

    구간: POSE_55 → POSE_56 → 수직으로 올린 자세 → POSE_61. 양 끝(POSE_55·POSE_61)의 tol 안은 뺀다.
    거기는 붓기 전후로 거의 기울지 않은 웍도 지나는 자리다(약 11도).

    Returns:
        decide 와 같은 (종류, 남은 자세). 기운 구간이 아니면 ('', []).
    """
    points = [POSE_55, POSE_56]
    try:
        points += [list(_lifted(lift_mm(RECOVER))), POSE_61]
    except (ValueError, IndexError):   # 높이 설정이 틀려도 기운 자세는 막아야 함
        pass
    off, leg = _where(q, points, lift=1)
    if off >= tol or min(_off(q, POSE_55), _off(q, POSE_61)) < tol:
        return '', []
    return ('lift', 'lift', 'return')[leg], [] if leg == 0 else [*points[leg + 1:], WOK_STANDBY]


def decide(state, q, tol: float = MATCH_TOL) -> tuple:
    """지금 관절값과 저장된 단계로 돌아갈 방법을 정한다(움직이지 않음).

    Returns:
        ('rest', []) 그대로, ('back', [자세...]) 기울지 않은 웍을 천천히,
        ('lift', []) 먼저 수직으로 올림, ('lift', [올린 자세, ...]) 그 높이까지 마저 올림,
        ('return', [남은 자세...]) 복귀를 이어 감,
        ('level', []) 기록은 없지만 웍이 기울지 않아 base 로 갈 수 있음,
        ('person', 이유와 사람이 할 일) 움직이지 않음.
    """
    state = state or {}
    if min(_off(q, p) for p in (WOK_STANDBY, POSE_2)) < tol:   # 기록과 달라도 웍은 손목 고정이라 관절이 답
        return 'rest', []
    if state.get('holding') == 'unknown':
        return 'person', f'저장된 단계를 읽을 수 없음. {DO_RETURN}'
    if min(_off(q, p) for p in _line(POSE_2, WOK_STANDBY)) < tol:
        return 'back', [WOK_STANDBY]
    stage, data = state.get('stage') or '', state.get('data') or {}
    try:
        if stage == 'toss':
            off = min(_off(q, p) for p in toss_segment().angles)
            go = 'back', [WOK_STANDBY]
        elif stage in (*TILT_STAGES, 'back'):
            points, speeds = data['points'], data['speeds']
            off, leg = _where(q, points, speeds,
                              0 if stage == 'return' and len(points) == 4 else None,
                              stage in ('pour', 'tilted'))   # [수정 2026-12-24] 붓기의 실제 길
            if stage == 'back':
                go = 'back', [WOK_STANDBY]
            elif stage == 'return':
                # 네 점이면 첫 구간이 올림. 올리다 멈췄으면 남은 높이를 마저 수직으로
                go = ('lift' if leg == 0 and len(points) == 4 else 'return',
                      [list(p) for p in points[leg + 1:]])
            else:
                go = ('back', [WOK_STANDBY]) if leg == 0 else ('lift', [])
        elif not stage and tilted_at(q, tol)[0]:
            # 웍은 손목에 고정이라 여섯 관절이 모두 맞으면 기운 자세인 것이 분명하고, 사람이 부르는
            # MOTION_WOK_RETURN 과 같은 길이다. 다른 팔이 어디인지는 모르므로 auto 는 False(recover_plan).
            # 다른 단계가 적혀 있거나 기록이 깨졌으면 여기로 오지 않음(서로 어긋나므로 사람이 봄)
            return tilted_at(q, tol)
        elif not stage:
            most, limit = base_tilt(q), level_limit()
            if most <= limit:
                return 'level', []
            return 'person', (f'웍 단계 기록이 없고 base 로 가는 길에 웍이 {most:.0f}도 기울어 있음'
                              f'(허용 {limit:.0f}). {DO_HOME}')
        else:
            return 'person', f'모르는 웍 단계 {stage}. {DO_RETURN}'
    except (KeyError, IndexError, TypeError, ValueError, OSError) as e:
        return 'person', f'{stage} 기록을 쓸 수 없음({type(e).__name__}). {DO_RETURN}'
    if off >= tol:
        return 'person', f'{stage} 경로에서 {off:.1f}도 벗어남(허용 {tol:g}). {DO_RETURN}'
    return go


def guard(runner, name: str, q) -> str:
    """기운 웍을 든 채 시작하면 안 되는 이동이면 거절 사유를 돌려준다(움직이지 않음).

    웍 복귀(MOTION_WOK_RETURN) 말고는 모두 막는다. 기록이 없거나 깨졌어도 지금 관절값이 기운
    구간이면 막고, 기록이 붓기·복귀인데 기울지 않은 것이 확인되지 않아도 막는다. 기록이 없고
    0 자세 등 다른 곳이면 전과 같이 움직인다.

    Args:
        runner: JobRunner.
        name: 작업 이름.
        q: 지금 관절값(도).
    """
    if name.lower().replace('motion_', '') == 'wok_return':
        return ''
    tol, state = runner.cfg['tolerance_deg'], _state(runner)
    if tilted_at(q, tol)[0] or (state.get('stage') in TILT_STAGES
                                and decide(state, q, tol)[0] not in ('rest', 'back')):
        return 'WOK_TILTED: 웍 복귀(MOTION_WOK_RETURN)부터'
    return ''


def _height(q) -> float:
    """플랜지 높이(밑동 기준, mm)."""
    return float(_arm().flange(list(q))[2, 3]) * 1000


def lift_segment(q, mm: float, dps: float) -> '_tm.Segment':
    """웍 기울기를 그대로 두고 수직으로 mm 올리는 재생 구간.

    기구학(cartesian.Planner)이 2 mm 마다 풀며 관절 한계 여유, 해의 연속성, 특이 자세, 직선에서
    벗어난 정도를 검사한다. 시간은 최소저크(가장 많이 도는 관절의 최고 속도 dps).

    Raises:
        ValueError: 풀이나 검사 실패.
    """
    from frybot_arm.arms.aa85 import aa85_smooth
    from frybot_arm.kinematics.cartesian import Planner
    if not mm > 0:
        raise ValueError(f'lift_mm {RECOVER} {mm!r}')
    knots = [[float(v) for v in p]
             for p in Planner(approach=[0, 0, 1], jaw=[1, 0, 0]).z(list(q), mm).joints]
    for p in knots:
        _jm.check_angles(p)
    issue = _jm.j6_path_error([(f'lift{i}', p[5]) for i, p in enumerate(knots)], continuous=True)
    if issue:
        raise ValueError(issue)
    n = len(knots) - 1
    most = max(_off(a, b) for a, b in zip(knots, knots[1:])) * n
    total = max(aa85_smooth.TMIN, 1.875 * most / dps)   # 최소저크 최고 속도 = 1.875 x 평균
    m = max(2, int(total / aa85_smooth.DT) + 1)
    times, angles = [], []
    for i in range(m + 1):
        x = n * float(aa85_smooth._ease(i / m))
        k = min(n - 1, int(x))
        times.append(round(total * i / m, 4))
        angles.append([a + (b - a) * (x - k) for a, b in zip(knots[k], knots[k + 1])])
    return _tm.Segment(times=times, angles=angles, grips=[], grip0=None,
                       windows=[[0.0, times[-1]]], hint=dict(_tm.DEFAULT_HINT))


def recover_plan(state) -> dict:
    """멈춘 웍을 어떻게 되돌릴지(움직이지 않음).

    Args:
        state: HeldState.get() 값 + 'angles'(지금 관절값, 못 읽으면 없음). 없으면 단계만 보고
            붓기·복귀 중이면 기운 것으로 친다(실행 때 recover 가 관절값을 꼭 확인).

    Returns:
        {'parts', 'auto', 'need_person'}. 끝낸 part 는 빠진다. 기운 웍은 auto 가 False(결정 4).
    """
    q = state.get('angles')
    if q is None:
        return {'parts': ['wok', 'base'], 'auto': (state.get('stage') or '') not in TILT_STAGES,
                'need_person': ''}
    kind, why = decide(state, q)
    if kind == 'person':
        return {'parts': [], 'auto': False, 'need_person': why}
    if kind == 'level':   # 전의 RECOVER 처럼 base 로. 어디 있었는지 모르므로 사람이 눌렀을 때만
        return {'parts': ['base'], 'auto': False, 'need_person': ''}
    # base 에 있어도 옛 기록이 남았으면 'base' 로 지움(움직이지 않음)
    done = _off(q, POSE_2) < MATCH_TOL and not release_at_rest(state)
    parts = ['wok', 'base'] if kind != 'rest' else [] if done else ['base']
    return {'parts': parts, 'auto': kind in ('rest', 'back'), 'need_person': ''}


def recover(robot, part: str) -> str:
    """멈춘 웍을 되돌린다. 'wok' = 웍 대기 자세까지, 'base' = 웍 대기 자세 → base(POSE_2).

    Args:
        robot: joint_motion.RecoverRobot(runner, canceled, feedback 을 씀).
        part: 'wok' 또는 'base'.

    Returns:
        'OK', 'CANCELED', 'NEED_PERSON <이유>' 또는 실패 사유.
    """
    if part not in ('wok', 'base'):
        return f'BAD_PART {part!r}'
    runner, canceled, feedback = robot.runner, robot.canceled, robot.feedback
    if canceled():
        return 'CANCELED'
    # 움직이는 중의 값이 아니라 멈춘 것을 확인한 뒤 읽은 값으로 정함
    why = runner.verify_stationary(canceled)
    if why:
        return why
    q, why = runner.motion_angles(runner.record_stage('entry'), 'recover', canceled)
    if why:
        return why
    kind, go = decide(_state(runner), q, runner.cfg['tolerance_deg'])
    runner.record_stage('recover', part=part, kind=kind, angles=list(q))
    if kind == 'person':
        return f'NEED_PERSON {go}'
    if part == 'base':
        if kind == 'rest' and _off(q, runner.cfg['base']) < runner.cfg['tolerance_deg']:
            return _unmark(runner) or 'OK'
        # level 도 곧바로 base. home 처럼 J2~J5 를 먼저 접으면 접시 위에서 웍이 내려감
        return _to_base(robot) if kind in ('rest', 'level') else 'WOK_NOT_AT_STANDBY: wok 먼저'
    if kind == 'level':
        return "BAD_PART 'wok': base 만"
    if kind == 'rest':
        return _unmark(runner) or 'OK'
    lift = None
    try:   # 움직이기 전에 끝까지 풀고 검사
        slow = path_speeds(RECOVER)
        up = lift_mm(RECOVER)
        if kind == 'lift' and go:   # 앞서 올리던 높이까지 남은 만큼
            up = _height(go[0]) - _height(q)
            kind = 'lift' if up > 0 else 'return'
        if kind == 'lift':
            lift = lift_segment(q, up, slow[0])
            go = [lift.angles[-1], POSE_61, WOK_STANDBY]
        points = [list(map(float, p)) for p in (q, *go)]
        speeds = [slow[0]] * (len(points) - 2) + [slow[1]]
        seg = path_segment(points, speeds)
    except ValueError as e:
        return f'NEED_PERSON {e}'
    why = _focus(runner, canceled) or _mark(runner, 'back' if kind == 'back' else 'return',
                                            points=points, speeds=speeds)
    if why:
        return why
    if lift is not None:
        feedback('lift', 0.0)
        reason = _stream(runner, canceled, feedback, lift)
        if reason != 'OK':
            return _stopped(runner, reason)
        q, why = runner.motion_angles(runner.record_stage('lifted'), 'recover', canceled)
        if why:
            return why
        try:
            seg = path_segment([list(q), *points[2:]], speeds[1:])
        except ValueError as e:
            return f'NEED_PERSON {e}'
    feedback('to_standby', 0.0)
    reason = _stopped(runner, _stream(runner, canceled, feedback, seg))
    return (_unmark(runner) or 'OK') if reason == 'OK' else reason


def _focus(runner, canceled) -> str:
    """움직여도 되는지 보고 토크를 켠다. 안 되면 사유."""
    why = _jm.check_ready(runner)
    if why:
        return why
    with runner.lock:
        if canceled():
            return 'CANCELED'
        runner.record_stage('focus', sdk=runner.b.focus_all_servos())
    return ''


def _to_base(robot) -> str:
    """base 로(전의 RECOVER 와 같은 이동). 웍이 기울지 않았는지는 부르는 쪽이 확인함."""
    runner = robot.runner
    why = _focus(runner, robot.canceled)
    if why:
        return why
    robot.feedback('to_base', 0.0)
    # FIRST_SPEED = 구동부 RECOVER_SPEED(20)
    reason = runner._settle(list(map(float, runner.cfg['base'])), robot.canceled, _jm.FIRST_SPEED,
                            recover=True)
    return (_unmark(runner) or 'OK') if reason == 'OK' else _stopped(runner, reason)


# ── 양팔 웍질(WOK_COOP, wok_sync.py) ──────────────────────────────────────────
def wok_toss(times, angles, elapsed, offset=0.):
    """9번 시각에 맞춘 동작 이름과 관절 목표. 양팔 모두 팀 도구의 0.12초 선행값 사용."""
    from frybot_arm.team_motion import angle_at
    t = elapsed - offset
    label = 'wok_toss_1' if t < 4.95 else 'wok_toss_2' if 25.4 <= t < 30.35 else 'wok'
    return (label if 0 <= t <= 30.8 else 'sim_join',
            angle_at(times, angles, elapsed + .12))


if __name__ == '__main__':
    if __package__:
        from frybot_arm.core.joint_motion import run
    else:   # [수정 2026-12-19] 파일로 직접 실행: 패키지 루트를 경로에 넣고 패키지 모듈을 씀
        import sys
        from pathlib import Path
        sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
        from frybot_arm.core.joint_motion import run
    run('aab4', JOBS, default='wok_ready')
