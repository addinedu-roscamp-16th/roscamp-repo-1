"""왼팔 aab4. J1~J6 단위는 도.

[수정 2026-12-14] 실행 규칙은 aa85_motions.py 머리말과 같음(첫 이동 속도 20 이하,
시작 자세 검사 없음, 움직이기 전 관절 한계·J6 경계·오류 코드 검사).
[수정 2026-12-18] aab4 혼자 하는 웍질(궤적 재생, TRACKS)도 이 파일에 둔다(사용자 요청:
aab4_wok.py 를 합침). 양팔 웍질(WOK_COOP)은 아래 wok_toss.
"""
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
    return _stream(runner, canceled, feedback, seg)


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


def path_segment(points, speeds) -> '_tm.Segment':
    """출발 자세 → 경유점 → 끝 자세를 재생 구간으로 만든다.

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
    times, angles = aa85_smooth.blend(points, speeds=speeds)
    for q in angles:
        _jm.check_angles(q)
    issue = _jm.j6_path_error([(f'{t:.2f}s', q[5]) for t, q in zip(times, angles)], continuous=True)
    if issue:                   # 두 구간을 이어서 한 방향으로 너무 많이 도는 경우
        raise ValueError(issue)
    return _tm.Segment(times=times, angles=angles, grips=[], grip0=None,
                       windows=[[0.0, times[-1]]], hint=dict(_tm.DEFAULT_HINT))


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
        path_segment([first or start, via, end], speeds)   # 움직이기 전에 전체 검사
    except ValueError as e:
        return str(e)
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
        seg = path_segment([start, via, end], speeds)
    except ValueError as e:
        return str(e)
    runner.record_stage('path', name=name, speeds_dps=speeds, duration=round(seg.duration, 2))
    return _stopped(runner, _stream(runner, canceled, feedback, seg))


def _stopped(runner, reason: str) -> str:
    """실패면 팔을 세우고 정말 멈췄는지 확인한 결과를 붙인다(joint_motion.execute 와 같게)."""
    return reason if reason in ('OK', 'CANCELED') else reason + _jm._stop_check(runner)


def wok_to_plate_path(runner, canceled, feedback, speed=None):
    """붓기: 웍 대기 → POSE_55(지나감) → POSE_56(기울임)."""
    return _via(runner, canceled, feedback, speed, 'MOTION_WOK_TO_PLATE', POSE_55, POSE_56, WOK_STANDBY)


def wok_return_path(runner, canceled, feedback, speed=None):
    """복귀: 지금 자세(기운 웍) → POSE_61(지나감) → 웍 대기."""
    return _via(runner, canceled, feedback, speed, 'MOTION_WOK_RETURN', POSE_61, WOK_STANDBY)


TRACKS = {
    'wok_toss_solo': wok_toss_solo,
    'wok_toss_solo_twice': wok_toss_solo_twice,
    'wok_to_plate': wok_to_plate_path,   # [수정 2026-12-22] JOBS 의 같은 이름보다 먼저 쓰임
    'wok_return': wok_return_path,
}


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
