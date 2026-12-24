"""이름 동작(MOTION_*) 실행과 PC 쪽 ArmJob 클라이언트.

[수정 2026-12-14] 젯코봇 도구에서 검증된 방식으로 다시 씀(검토:
~/Desktop/jetcobot_plate_grasp_lab/CLAUDE_ARM_REVIEW.md). 자체 보간·경로
추종(joint_path, follow)과 시작 자세 3° 검사(check_entry), 0.5° 도착 기준을
지우고, cook_arm_driver 의 JobRunner(자세 단위 재생과 같은 _settle)를 씀.

동작 파일(aa85_motions.py, aab4_motions.py)의 함수는 이렇게 적는다::

    def place_plate(robot):
        robot.moveJ(POSE_8)        # 관절 이동
        robot.gripper_open()       # 그리퍼

실행 순서(execute):
  1) 함수를 Commands 로 한 번 '읽어' 단계 목록을 만든다(로봇은 안 움직임).
  2) plan: 관절 한계, 이어지는 두 자세의 J6 차이 180° 이하(±180° 경계를
     넘어 반대로 크게 도는 것 금지), 그리퍼 없는 팔의 그리퍼 단계 거부.
  3) 시작 검사(check_ready): 전원 1, 관절 연결 1, 정지(is_moving 0),
     오류 코드 0. 충돌 보호(16~19) 등 오류가 있으면 움직이지 않는다.
  4) focus_all_servos() 1번 뒤 단계마다:
     moveJ   send_angles(목표, 속도, _async=True) 1번 → 닿거나 멈출 때까지
             JobRunner._settle. 관절값이 멈췄을 때(0.3° 이하 변화가 이어짐)
             오차가 tolerance_deg 미만이고 팀 도구의 reached 또는 settled
             판정도 충족하면 닿음. 이동 중
             is_moving 은 보지 않고(젯코봇 도구와 같음) 오류 코드는 0.5초마다
             읽어 0 이 아니면 바로 멈춤. 첫 이동은 속도 20 이하(도구와 같음)
     gripper set_gripper_value 1번 + 1초(젯코봇 도구 STEP_GRIP)
     hold    취소를 보며 기다림
     이동마다 끝에 오류 코드를 다시 읽어 0 이 아니면 멈추고 실패.

SDK 반환값: 이 장비 펌웨어는 release/focus/stop/send_angles(동기) 등에
응답을 보내지 않아 pymycobot 이 0.5초씩 3번 같은 명령을 다시 보낸 뒤 -1 을
돌려준다(명령은 실행됨). 그래서 반환값으로 성공을 판단하지 않고
관절값(get_angles)과 오류 코드(get_error_information)로 판단한다.
is_all_servo_enable() 은 '관절 통신 연결' 확인이지 토크 상태가 아니다.
"""
import argparse
import math
import subprocess
import time
from pathlib import Path

from frybot_arm.core.held_state import HeldState, UNKNOWN

# 프로젝트와 MyCobot280 SDK 4.0.7의 허용 범위 교집합(도).
LIMITS_DEG = ((-168, 168), (-135, 135), (-150, 150), (-145, 145),
              (-155, 160), (-180, 180))
# [추가 2026-12-24] 읽은 값만 이만큼 넘는 것을 봐줌(J1~J5). 보내는 목표는 늘 LIMITS_DEG 안
READ_OVER_DEG = 2.0
FIRST_SPEED = 20      # 동작의 첫 이동 속도 상한(젯코봇 도구 '첫 자세는 20')
# [수정 2026-12-22] 사용자: aa85 이동 1.7배(첫 이동 상한도 함께). 표에 없는 팔은 그대로.
# 궤적 동작(aa85_live)은 이 값을 읽어 따로 곱함
# [수정 2026-12-24] 사용자: 전체 속도 1.5배(aa85 1.7 -> 2.55, aab4 1.0 -> 1.5). 잡기·놓기·꽂기·붓기·쓸어 담기는 그대로
JOB_SPEED_X = {'cook_arm_a': 2.55, 'cook_arm_b': 1.5}
# [수정 2026-12-23] 동작별 배수 표(MOTION_SPEED_X)는 팔 모듈의 segment_speeds(이동 하나마다 배수)로 바꿈(speeds_for).
# 건너뛰기 팔 목록(SKIP_ARRIVED_ARMS)은 자세 파일의 skip_arrived 로, 첫 조회 지연은 삭제(결정 11)
# [수정 2026-12-21] 모든 관절이 출발 자세에서 이만큼(도)도 안 움직였으면 '출발 안 함'(보드가 명령을 놓침).
# 구동부(cook_arm_driver._settle)와 aa1f 이송(aa1f_transfer.settle)이 같은 값을 씀
NO_START_DEG = 0.5
J6_MAX_STEP = 180.0   # 한 번 이동의 J6 변화 상한(넘으면 경계를 넘어 반대로 돎)
HOLD_MAX = 10.0       # hold 최대 시간(초)
GRIP_SEC = 1.0        # 그리퍼 명령 뒤 기다림(초), 젯코봇 도구 STEP_GRIP
GRIP_OPEN, GRIP_CLOSED = 100, 0
STILL_CHECK_SEC = 0.3  # 실패 후 정지 확인 간격(초)
STILL_CHECK_DEG = 1.0  # 그 사이 이보다 많이 움직이면 STILL_MOVING
CLEAR_CHECK_SEC = 0.5  # 오류 지운 뒤 다시 읽는 간격(초), 2번 읽음

# 조리 셀과 주방 모델은 두 팔만 사용한다. AMR 위 접시 팔은 직접 요청만 받는다.
ARM_IDS = {'aa85': 'cook_arm_a', 'aab4': 'cook_arm_b'}
TRANSFER_ARM = 'jetcobot_aa1f'
DEVICE_IDS = {**ARM_IDS, 'aa1f': TRANSFER_ARM}
DEVICE_MAC = {'cook_arm_a': '2c:cf:67:e5:aa:85', 'cook_arm_b': '2c:cf:67:e5:aa:b4',
              TRANSFER_ARM: '2c:cf:67:e5:aa:1f'}
PREFIX = 'MOTION_'
READY_JOB = 'MOTION_CHECK_READY'
READY_OK = 'OK READY'
# 동작 파일과 무관한 직접 작업(MOTION_READ_STATE 등)
DIRECT_JOBS = ('read_state', 'servo_release', 'servo_focus', 'clear_error')


def error_text(code) -> str:
    """get_error_information() 값의 뜻(pymycobot MyCobot280 문서 기준).

    Args:
        code: SDK 가 돌려준 값.

    Returns:
        짧은 설명.
    """
    if code == 0:
        return '오류 없음'
    if isinstance(code, int) and 1 <= code <= 6:
        return f'J{code} 관절 한계 초과'
    if code in (16, 17, 18, 19):
        return '충돌 보호(Collision protection)'
    if code == 32:
        return '역기구학 해 없음'
    if code in (33, 34):
        return '직선 이동 인접 해 없음'
    return '알 수 없음(응답 없음 포함)'


def error_reason(code) -> str:
    """오류 코드로 작업 결과 사유를 만든다(0 이면 빈 문자열)."""
    if type(code) is not int or code < 0:
        return f'STATE_UNCONFIRMED error={code!r}: 오류 코드를 읽지 못함'
    if code == 0:
        return ''
    if code in (16, 17, 18, 19):
        return (f'COLLISION_PROTECTION error={code}: 원인 확인 뒤 '
                'MOTION_CLEAR_ERROR')
    if isinstance(code, int) and 1 <= code <= 6:
        return f'JOINT_LIMIT error={code}: J{code} 을 한계 안으로'
    return f'ROBOT_ERROR error={code} ({error_text(code)})'


def check_angles(q) -> None:
    """관절값 6개가 숫자이고 한계 안인지 확인한다.

    Raises:
        ValueError: 형식이 틀리거나 한계 밖일 때.
    """
    if not isinstance(q, (list, tuple)) or len(q) != 6:
        raise ValueError(f'INVALID_ANGLES {q!r}')
    for j, (v, limit) in enumerate(zip(q, LIMITS_DEG), 1):
        if isinstance(v, bool) or not isinstance(v, (int, float)) \
                or not math.isfinite(v) or not limit[0] <= v <= limit[1]:
            raise ValueError(f'JOINT_LIMIT J{j}={v!r} (허용 {limit})')


def check_read(q) -> None:
    """읽은 관절값을 확인한다. J1~J5 는 한계를 READ_OVER_DEG 까지 넘어 선 것을 허용한다.

    [추가 2026-12-24] aa85 튀김에서 J4 가 목표 143 도를 지나 146.25 도에 섰고, 읽은 값 검사에 막혀
    되돌아오는 이동도 못 했다. 목표는 check_angles 가 그대로 막으므로 한계 안으로 가는 이동만 된다.

    Raises:
        ValueError: 형식이 틀리거나 허용값보다 더 넘었을 때.
    """
    try:
        check_angles(q)
    except ValueError:
        near = into_limits(q)
        if near is None or max(abs(a - b) for a, b in zip(q, near)) > READ_OVER_DEG:
            raise


def into_limits(q):
    """읽은 관절값에서 한계를 넘은 J1~J5 만 한계로 당긴 값(형식이 틀리거나 J6 가 넘으면 None)."""
    if not isinstance(q, (list, tuple)) or len(q) != 6 or any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in q):
        return None
    if not LIMITS_DEG[5][0] <= q[5] <= LIMITS_DEG[5][1]:
        return None
    return [min(max(float(v), lo), hi) for v, (lo, hi) in zip(q, LIMITS_DEG)]


def j6_problem(start, target, source='current', dest='target'):
    """최단 변화는 진단용이다. 제한 관절의 절대 목표를 자동으로 바꾸지 않는다."""
    for label, angle in ((source, start), (dest, target)):
        if (isinstance(angle, bool) or not isinstance(angle, (int, float))
                or not math.isfinite(angle) or not LIMITS_DEG[5][0] <= angle <= LIMITS_DEG[5][1]):
            return f'JOINT_LIMIT J6 {label}={angle!r}'
    delta = target - start
    if abs(delta) <= J6_MAX_STEP:
        return ''
    shortest = delta - math.copysign(360.0, delta)
    equivalent = start + shortest
    return (f'J6_BOUNDARY {source}->{dest} {start:.2f}->{target:.2f}deg'
            f' delta={delta:+.2f} shortest={shortest:+.2f}'
            f' equivalent={equivalent:+.2f} limit=[-180,180]')


def j6_path_error(points, *, continuous=False):
    """(단계, J6 도) 목록 검사. 연속 궤적은 잘게 나눈 같은 방향 회전도 검사한다."""
    issues = []
    previous = origin = None
    direction = 0
    for label, angle in points:
        if previous is None:
            problem = j6_problem(angle, angle, label, label)
            if problem:
                return problem
            previous = origin = (label, angle)
            continue
        name, last = previous
        problem = j6_problem(last, angle, name, label)
        if problem.startswith('JOINT_LIMIT'):
            return problem
        if problem:
            issues.append(problem)
        if continuous:
            if (angle - last) * direction < 0:
                origin = previous
            if angle != last:
                direction = 1 if angle > last else -1
            span = j6_problem(origin[1], angle, origin[0], label)
            if span:
                return span
        previous = (label, angle)
    return ' | '.join(issues)


class Commands:
    """동작 함수를 실행하지 않고 단계 목록으로 읽는 기록기.

    동작 파일의 함수가 받는 `robot` 이 이 객체다.
    """

    def __init__(self, held=None) -> None:
        self.steps = []
        # [수정 2026-12-23] robot.held: set·clear 는 단계로 남아 앞 단계가 끝난 뒤 실행됨. get 은 읽는 때의 기록
        self.held = _HeldSteps(self.steps, held or HeldState())

    def moveJ(self, goal, only=None) -> None:
        """관절 이동.

        Args:
            goal: 목표 관절값 6개(도).
            only: 움직일 관절 번호(1~6). 예: only=(2, 3, 4, 5) 면 J1·J6 은
                지금 값 그대로 두고 나머지만 goal 값으로 움직임.
        """
        joints = tuple(only) if only else (1, 2, 3, 4, 5, 6)
        if not set(joints) <= {1, 2, 3, 4, 5, 6}:
            raise ValueError(f'only 는 1~6: {only!r}')
        self.steps.append(('moveJ', (list(goal), joints)))

    def hold(self, seconds) -> None:
        """그 자리에서 seconds 초 기다림."""
        self.steps.append(('hold', float(seconds)))

    def gripper_open(self) -> None:
        """그리퍼 열기(값 100)."""
        self.steps.append(('gripper', GRIP_OPEN))

    def gripper_close(self) -> None:
        """그리퍼 닫기(값 0). 닫힘이 파지 성공을 뜻하지는 않음."""
        self.steps.append(('gripper', GRIP_CLOSED))


class _HeldSteps:
    """Commands 의 held: 기록 바꾸기를 단계 목록에 넣는다."""

    def __init__(self, steps, held) -> None:
        self._steps, self.get = steps, held.get

    def set(self, *args, **kwargs) -> None:
        """HeldState.set 과 같은 인자. 앞 단계가 끝난 뒤 저장된다."""
        self._steps.append(('held', ('set', args, kwargs)))

    def clear(self) -> None:
        """앞 단계가 끝난 뒤 기록을 지운다."""
        self._steps.append(('held', ('clear', (), {})))


def record(action, held=None) -> list:
    """동작 함수를 단계 목록으로 읽는다(로봇은 안 움직임)."""
    commands = Commands(held)
    action(commands)
    if not commands.steps:
        raise ValueError('EMPTY_JOB')
    return commands.steps


def plan(steps, start, has_gripper: bool) -> list:
    """단계 목록을 지금 자세에서 시작하는 실행 계획으로 바꾸고 검사한다.

    Args:
        steps: record() 결과.
        start: 지금 관절값(도).
        has_gripper: 그리퍼가 있는 팔인지.

    Returns:
        [('moveJ', 관절값 6개), ('gripper', 값), ('hold', 초), ('held', 기록 바꾸기)].

    Raises:
        ValueError: 관절 한계·J6 경계·그리퍼·hold 값이 잘못됐을 때.
    """
    check_read(start)
    last = into_limits(start)      # 일부 관절만 움직여도 목표가 한계를 넘지 않게
    out = []
    for i, (kind, value) in enumerate(steps, 1):
        if kind == 'moveJ':
            goal, joints = value
            check_angles(goal)
            target = [float(goal[j]) if j + 1 in joints else last[j]
                      for j in range(6)]
            out.append(('moveJ', target))
            last = target
        elif kind == 'gripper':
            if not has_gripper:
                raise ValueError(f'NO_GRIPPER step {i}')
            out.append((kind, int(value)))
        elif kind == 'hold':
            if not 0 < value <= HOLD_MAX:
                raise ValueError(f'BAD_HOLD step {i}: {value}')
            out.append((kind, value))
        elif kind == 'held':   # [수정 2026-12-23] 들고 있는 것 기록(움직이지 않음)
            out.append((kind, value))
        else:
            raise ValueError(f'UNKNOWN_STEP step {i}: {kind}')
    path = [('current', start[5])]
    path.extend((f'step{i}', q[5]) for i, (kind, q) in enumerate(out, 1)
                if kind == 'moveJ')
    problem = j6_path_error(path)
    if problem:
        raise ValueError(problem)
    return out


def check_ready(runner) -> str:
    """움직여도 되는 상태인지 SDK 조회로 확인한다(각 값이 확인돼야 함).

    Returns:
        '' 이면 준비됨, 아니면 실패 사유.
    """
    b = runner.b
    with runner.lock:
        power = b.is_power_on()
        link = b.is_all_servo_enable()
        moving = b.is_moving()
        code = b.get_error_information()
    runner.record_stage('ready', power=power, link=link, moving=moving, error=code)
    if type(power) is not int or power != 1:
        return f'POWER_UNCONFIRMED power={power!r}'
    if type(link) is not int or link != 1:
        return f'SERVO_LINK_UNCONFIRMED link={link!r}: 관절 통신 연결 확인'
    if type(moving) is not int or moving != 0:
        return f'ARM_MOVING moving={moving!r}'
    return error_reason(code)


def read_error(runner):
    """오류 코드 한 번 읽기."""
    with runner.lock:
        return runner.b.get_error_information()


def _stop_check(runner) -> str:
    """팔을 세우고, 정말 멈췄는지 관절값 두 번으로 확인한다.

    stop() 의 반환값(이 장비는 늘 -1)은 보지 않는다.

    Returns:
        멈췄으면 '', 아직 움직이면 ' | STILL_MOVING ...'.
    """
    runner._halt()
    a = runner.read_angles()
    time.sleep(STILL_CHECK_SEC)
    b = runner.read_angles()
    if a is None or b is None:
        return ' | STOP_UNVERIFIED angles=None'
    moved = max(abs(x - y) for x, y in zip(a, b))
    return f' | STILL_MOVING {moved:.1f}deg' if moved > STILL_CHECK_DEG else ''


# [수정 2026-12-17] 그 팔의 동작 모듈만 불러옴. 전에는 세 모듈을 한꺼번에
# import 해서 aa85 실기기 임시 패키지에도 aa1f_motions.py 가 있어야 했음
# (aa1f 는 모바일 서빙 쪽 별도 팔, 조리 셀과 무관)
# [수정 2026-12-19] 패키지 정리: 동작 모듈이 arms/<팔>/ 로 옮겨져 전체 모듈 경로로 적음
MOTION_MODULES = {TRANSFER_ARM: 'frybot_arm.arms.aa1f.aa1f_motions',
                  'cook_arm_a': 'frybot_arm.arms.aa85.aa85_motions',
                  'cook_arm_b': 'frybot_arm.arms.aab4.aab4_motions'}


def jobs_for(arm_id: str) -> dict:
    """팔의 동작 표(동작 이름 → 함수).

    Raises:
        KeyError: 등록되지 않은 팔.
    """
    import importlib
    return importlib.import_module(MOTION_MODULES[arm_id]).JOBS  # [수정 2026-12-19] 전체 경로


# [수정 2026-12-17] aab4 탭: 궤적 재생 동작(동작 모듈의 TRACKS). moveJ 기록(record)을
# 거치지 않고 그 함수(runner, canceled, feedback, speed)가 직접 재생한다. 지금은 aab4 웍질만.
def tracks_for(arm_id: str) -> dict:
    """팔의 궤적 재생 동작 표(동작 이름 → 함수, 없으면 빈 표)."""
    import importlib
    # [수정 2026-12-19] 패키지 정리: 같은 표(MOTION_MODULES)를 씀(전에는 같은 내용을 따로 적음)
    return getattr(importlib.import_module(MOTION_MODULES[arm_id]), 'TRACKS', {})


# [추가 2026-12-23] 결정 8: 이동 하나마다 속도 배수
def speeds_for(arm_id: str, name: str):
    """팔 모듈 segment_speeds(name): moveJ 순서대로의 배수(1.0 = 받은 속도 그대로), 없으면 None."""
    import importlib
    fn = getattr(importlib.import_module(MOTION_MODULES[arm_id]), 'segment_speeds', None)
    return fn(name) if fn else None


def guard_for(arm_id: str):
    """[추가 2026-12-23] 팔 모듈의 guard(runner, name, start) -> '' 또는 거절 사유. 없으면 None.

    구동부(CookArmDriver._guard)가 팔을 움직이는 모든 작업 앞에서 한 번 부른다.
    """
    import importlib
    if arm_id not in MOTION_MODULES:
        return None
    return getattr(importlib.import_module(MOTION_MODULES[arm_id]), 'guard', None)


# [추가 2026-12-23] 결정 3·5·7: 든 물건을 떨어뜨리지 않는 대기 자세 복귀
NEED_PERSON = 'NEED_PERSON'


def recover_module(arm_id: str):
    """recover 와 recover_plan 을 모두 내놓는 팔 동작 모듈, 없으면 None."""
    import importlib
    module = importlib.import_module(MOTION_MODULES[arm_id])
    return module if hasattr(module, 'recover') and hasattr(module, 'recover_plan') else None


def recover_state(runner) -> dict:
    """들고 있는 것의 기록에 지금 관절값(angles, 못 읽으면 키 없음)을 더한다."""
    state = runner.held.get()
    angles = runner.read_angles()
    try:
        check_read(angles)
        state['angles'] = [float(v) for v in angles]
    except ValueError:
        pass
    return state


def at_rest(state: dict, cfg: dict, module=None) -> bool:
    """관절이 base 또는 팔 모듈의 rest_poses() 중 하나와 tolerance_deg 안인지(못 읽으면 False)."""
    if 'angles' not in state:
        return False
    poses = [cfg['base'], *(module.rest_poses() if hasattr(module, 'rest_poses') else [])]
    return any(max(abs(a - b) for a, b in zip(state['angles'], q, strict=True))
               < cfg['tolerance_deg'] for q in poses)


def recover_plan(state: dict, module=None) -> dict:
    """복귀 계획을 만든다(움직이지 않음).

    Args:
        state: HeldState.get() 또는 recover_state() 결과.
        module: recover_module() 결과. None 이면 전의 RECOVER(그리퍼 열고 base)만 쓴다.

    Returns:
        {'holding', 'stage', 'auto', 'parts', 'need_person', 'skip', 'notice'}. 기록을 믿을 수 없거나
        든 물건을 놓을 방법이 없으면 parts 가 비고 need_person 에 이유가 있다.
    """
    out = {'holding': state['holding'], 'stage': state['stage'], 'auto': False,
           'parts': [], 'need_person': '',
           'skip': [], 'notice': ''}
    if state['holding'] == UNKNOWN:
        # 사람이 할 일은 팔마다 다르므로 팔 모듈의 UNKNOWN_HELP(없어도 됨)를 붙임
        out['need_person'] = ('무엇을 들고 있는지 기록을 믿을 수 없음'
                              + getattr(module, 'UNKNOWN_HELP', ''))
    elif module is not None:
        out.update(module.recover_plan(state))
        if out['need_person']:
            out.update(auto=False, parts=[])
    elif state['holding'] is not None:
        out['need_person'] = f"{state['holding']} 을(를) 들고 있음"
    else:
        out['parts'] = ['base']
    return out


class RecoverRobot:
    """팔 모듈의 recover(robot, part) 가 받는 객체.

    held(HeldState, 바로 저장됨), runner(JobRunner), canceled(), feedback(이름, 0~1),
    speed(SDK 속도)를 읽고, 이동은 run 또는 track 으로만 한다. 둘 다 'OK' 또는 실패 사유를
    돌려주며, 실패하면 팔은 이미 서 있다.
    """

    def __init__(self, runner, arm_id, canceled, feedback, speed) -> None:
        self.runner, self.arm_id, self.held = runner, arm_id, runner.held
        self.canceled, self.feedback, self.speed = canceled, feedback, speed

    def run(self, action, speed=None, speeds=None) -> str:
        """JOBS 와 같은 동작 함수(moveJ·gripper_open·hold)를 이름 동작과 같은 검사로 실행한다.

        Args:
            action: 함수(robot).
            speed: SDK 속도. 기본은 self.speed. 첫 이동은 FIRST_SPEED 이하.
            speeds: moveJ 마다의 배수. 기본은 모두 1.0.
        """
        return execute(self.runner, self.arm_id, getattr(action, '__name__', 'recover'),
                       self.canceled, self.feedback, speed or self.speed,
                       action=action, speeds=speeds)

    def track(self, fn, speed=None) -> str:
        """TRACKS 와 같은 함수(runner, canceled, feedback, speed)를 실행한다."""
        if self.canceled():
            return 'CANCELED'
        return fn(self.runner, self.canceled, self.feedback, speed or self.speed)


def recover(runner, arm_id: str, module, part, canceled, feedback, speed: int) -> str:
    """팔 모듈의 복귀를 계획 순서대로 실행한다.

    Args:
        runner: JobRunner.
        arm_id: 팔 이름.
        module: recover_module() 결과.
        part: 할 부분 하나. None 이면 남은 것을 모두. 순서를 건너뛰지 못한다.
        canceled: 멈춰야 하면 True 를 돌려주는 함수.
        feedback: (단계 이름, 진행률) 을 받는 함수.
        speed: SDK 속도.

    Returns:
        'OK', 'CANCELED', 'NEED_PERSON <이유>', 'BAD_PART ...' 또는 실패 사유.
    """
    todo = recover_plan(recover_state(runner), module)
    if todo['need_person']:
        return f"{NEED_PERSON} {todo['need_person']}"
    parts = todo['parts']
    # skip: 팔 혼자 해도 되는지 모르는 부분(예: 웍이 이미 부었을 수 있는 접시 되돌리기).
    # 부르는 쪽(마스터)이 그 이름을 적어 보낸 때만 하고, 아니면 건너뜀
    parts = [p for p in parts if p == part or p not in todo['skip']]
    if part is not None and parts:
        if part != parts[0]:
            return f'BAD_PART {part!r} parts={parts}'
        parts = parts[:1]
    robot = RecoverRobot(runner, arm_id, canceled, feedback, speed)
    for name in parts:
        if canceled():
            return 'CANCELED'
        feedback(name, 0.0)
        reason = module.recover(robot, name)
        if reason != 'OK':
            return reason or f'RECOVER_FAILED {name}'
    return 'OK'


def execute(runner, arm_id: str, name: str, canceled, feedback,
            speed: int, expected_start=None, *, action=None, speeds=None) -> str:
    """이름 동작 하나를 실행한다.

    Args:
        runner: cook_arm_driver.JobRunner(백엔드·잠금·설정).
        arm_id: cook_arm_a | cook_arm_b | jetcobot_aa1f.
        name: 동작 이름(jobs_for 의 키, 예: 'home').
        canceled: 멈춰야 하면 True 를 돌려주는 함수(취소·관제 정지·종료).
        feedback: (단계 이름, 진행률 0~1) 을 받는 함수.
        speed: send_angles 속도(1~100). 첫 이동은 FIRST_SPEED 이하.
        expected_start: 있으면 지금 관절값이 이 값의 0.5도 안이어야 한다.
        action: [수정 2026-12-23] name 표 대신 실행할 동작 함수(복귀용). 팔 기본 배수를 쓰지 않는다.
        speeds: action 의 moveJ 마다의 배수.

    Returns:
        'OK', 'CANCELED', 'ARM_TIMEOUT', 'ARM_OFFLINE' 또는 검사 실패 사유.
    """
    if canceled():
        return 'CANCELED'
    track = tracks_for(arm_id).get(name) if action is None else None   # [수정 2026-12-17] 궤적 재생 동작
    if track is not None:
        if expected_start is not None:   # [수정 2026-12-22] 궤적 동작도 명시한 출발 자세를 지킴
            here, why = runner.motion_angles(runner.record_stage('entry'), 'named', canceled)
            if why:
                return why
            try:
                check_angles(expected_start)
                if max(abs(a-b) for a, b in zip(here, expected_start, strict=True)) > .5:
                    return 'START_CHANGED'
            except ValueError as e:
                return str(e)
        return track(runner, canceled, feedback, speed)
    feedback('check', 0.0)
    try:
        steps = record(action or jobs_for(arm_id)[name], runner.held)
    except ValueError as e:
        return f'BAD_MOTION {e}'
    # [수정 2026-12-23] 이동마다의 배수. 개수가 다르면 움직이지 않음
    default_x = JOB_SPEED_X.get(arm_id, 1.0) if action is None else 1.0
    xs = speeds if action is not None else speeds_for(arm_id, name)
    moves = sum(kind == 'moveJ' for kind, _ in steps)
    if xs is not None and len(xs) != moves:
        return f'BAD_MOTION SPEEDS {len(xs)} != moveJ {moves}'
    start, why = runner.motion_angles(runner.record_stage('entry'), 'named', canceled)
    if why:
        return why
    try:
        if expected_start is not None:
            check_angles(expected_start)
            if max(abs(a-b) for a, b in zip(start, expected_start, strict=True)) > .5:
                return 'START_CHANGED'
        todo = plan(steps, start, runner.cfg['gripper'])
    except ValueError as e:
        return str(e)
    why = check_ready(runner)
    if why:
        return why
    # 토크를 켜는 명령(반환값은 보지 않음). 실제로 힘이 들어갔는지는 아래
    # 이동이 목표로 가는지(_settle)로 확인됨: 안 움직이면 ARM_TIMEOUT
    with runner.lock:
        if canceled():
            return 'CANCELED'
        runner.record_stage('focus', sdk=runner.b.focus_all_servos())
    if canceled():
        runner._halt()
        return 'CANCELED'
    first = True
    move = -1
    n = len(todo)
    for i, (kind, value) in enumerate(todo):
        label = f'{i + 1}/{n}:{kind}'
        feedback(label, i / n)
        if canceled():
            runner._halt()
            return 'CANCELED'
        if kind == 'moveJ':
            move += 1
            # [수정 2026-12-18] aab4: 이미 목표의 도착 허용 오차(tolerance_deg) 안이면 명령을 보내지 않고
            # 도착으로 처리한 뒤 다음 단계로(사용자 결정). 팔이 이미 있는 자리로 send_angles 를 보내면
            # 팔은 안 움직이고, 그 직후 보낸 다음 이동이 간헐적으로 실행되지 않았음(서비스 4/6, 직접 1/10;
            # 실제로 움직인 단계 뒤에는 실패 0). 기록: experiments/aab4/RCA_CODEX_20261218_*.md.
            # 첫 이동 속도 상한(FIRST_SPEED)은 실제로 보낸 첫 이동에 적용.
            if runner.cfg.get('skip_arrived'):   # [수정 2026-12-23] 자세 파일 설정
                here = runner.read_angles()
                if here is not None and len(here) == 6:
                    off = max(abs(a - b) for a, b in zip(here, value))
                    if off < runner.cfg['tolerance_deg']:
                        runner.record_stage('moveJ_skip', target_deg=list(value),
                                            actual_deg=list(here), max_error_deg=round(off, 2))
                        feedback(label, (i + 1) / n)
                        continue
            x = default_x if xs is None else xs[move]
            sp = max(1, min(100, round((min(speed, FIRST_SPEED) if first else speed) * x)))
            first = False
            reason = runner._settle(value, canceled, sp)
            if reason == 'ARM_TIMEOUT':
                code = read_error(runner)
                if code != 0:
                    reason += f' error={code!r} ({error_text(code)})'
            if reason == 'OK':
                code = read_error(runner)
                runner.record_stage('after_move', error=code)
                reason = error_reason(code)
        elif kind == 'gripper':
            reason = runner.grip_step(value, GRIP_SEC, canceled)
        elif kind == 'held':   # [수정 2026-12-23] 저장 실패(OSError)는 구동부가 팔을 세우고 사유로 끝냄
            op, args, kwargs = value
            getattr(runner.held, op)(*args, **kwargs)
            reason = 'OK'
        else:
            reason = 'CANCELED' if runner._pause(value, canceled) else 'OK'
        if reason == 'CANCELED':
            # _settle, _pause 및 grip_step이 진행 중 취소를 처리했다.
            return reason
        if reason and reason != 'OK':
            return reason + _stop_check(runner)
        feedback(label, (i + 1) / n)
    return 'OK'


# ── 직접 작업(MOTION_READ_STATE, SERVO_RELEASE, SERVO_FOCUS, CLEAR_ERROR) ──
def gripper_state(runner, canceled=lambda: False) -> dict:
    """같은 구동부의 SDK로만 조회한다. 실패한 위치를 닫힘(0)으로 바꾸지 않는다."""
    sample = dict(value=None, moving=None, valid=False)
    try:
        with runner.lock:
            if canceled():
                return sample
            value = runner.b.get_gripper_value()
        if type(value) is not int or not 0 <= value <= 100:
            sample['invalid_value'] = repr(value)
            return sample
        sample['value'] = value
        with runner.lock:
            if canceled():
                return sample
            moving = runner.b.is_gripper_moving()
        if type(moving) is not int or moving not in (0, 1):
            sample['invalid_moving'] = repr(moving)
            return sample
        sample.update(moving=moving, valid=True)
    except Exception as exc:  # 통신 예외를 진단 결과로 남기고 동작 성공 판정을 막는다.
        sample['exception'] = type(exc).__name__
    return sample


def read_state(runner) -> dict:
    """진단용 상태 읽기(값은 SDK 가 돌려준 그대로, -1 은 응답 없음).

    servo_link 는 관절 통신 연결(토크 상태 아님).
    """
    b = runner.b
    with runner.lock:
        angles = b.get_angles()
        out = {'angles_deg': angles, 'power': b.is_power_on(),
               'moving': b.is_moving(), 'servo_link': b.is_all_servo_enable(),
               'error': b.get_error_information(),
               'servo_status': b.get_servo_status(),
               'servo_voltages': b.get_servo_voltages(),
               'servo_temps': b.get_servo_temps(),
               'fresh_mode': b.get_fresh_mode()}
        # [수정 2026-12-14 2차] 관절별 통신·서보 이상(0 정상, 1 끊김, 2 불안정,
        # 3 서보 이상)과 자유 모드. 읽기 전용 조회
        for key, fn in (('joint_errors', 'read_next_error'),
                        ('free_mode', 'is_free_mode')):
            try:
                out[key] = getattr(b, fn)()
            except Exception as e:   # noqa: BLE001  펌웨어가 모르는 명령
                out[key] = f'{type(e).__name__}'
    if runner.cfg.get('gripper_readback_tolerance') is not None:
        out['gripper'] = gripper_state(runner)
    out['error_text'] = error_text(out['error'])
    return out


def servo_release(runner) -> str:
    """서보 토크 해제 명령을 한 번 보낸다(팔을 손으로 받친 상태에서만).

    움직이는 중이면 보내지 않는다. 반환값은 참고용으로만 결과에 남긴다.
    """
    with runner.lock:
        moving = runner.b.is_moving()
    if type(moving) is not int or moving != 0:
        return f'ARM_MOVING moving={moving!r}'
    with runner.lock:
        sdk = runner.b.release_all_servos()
    return f'OK RELEASE_SENT sdk={sdk!r} torque=unverified'


def servo_focus(runner) -> str:
    """서보 토크 켜기 명령을 한 번 보낸다(반환값은 참고용)."""
    with runner.lock:
        sdk = runner.b.focus_all_servos()
    return f'OK FOCUS_SENT sdk={sdk!r} torque=unverified'


def clear_error(runner, canceled=lambda: False) -> str:
    """clear_error_information() 뒤 오류 코드를 다시 읽어 0 인지 확인한다.

    Returns:
        0 이 되면 'OK ...', 아니면 'ERROR_NOT_CLEARED ...'(전원 재투입 안내).
    """
    with runner.lock:
        # [수정 2026-12-14] 이동 플래그가 0이어도 관절이 변하면 초기화하지 않는다.
        a = runner.b.get_angles()
        if runner.b.is_moving() != 0:
            return 'ARM_MOVING'
        time.sleep(STILL_CHECK_SEC)
        b = runner.b.get_angles()
        try:
            check_angles(a)
            check_angles(b)
        except ValueError:
            return 'STATE_UNCONFIRMED'
        if max(abs(x-y) for x, y in zip(a, b, strict=True)) > 0.2:
            return 'ARM_MOVING'
        before = runner.b.get_error_information()
        if type(before) is not int or before < 0:
            return 'STATE_UNCONFIRMED'
        if runner.b.is_moving() != 0:
            return 'ARM_MOVING'
        if canceled():
            return 'CANCELED'
        if before == 0:
            return 'OK NO_ERROR'
        sdk = runner.b.clear_error_information()
    # [수정 2026-12-14 2차] 두 번(0.5초 간격) 읽어 둘 다 0 이어야 지워짐.
    # 원인이 남아 곧 다시 걸리는 경우(재발)를 '지워짐'으로 보지 않음
    after = []
    for _ in range(2):
        time.sleep(CLEAR_CHECK_SEC)
        after.append(read_error(runner))
    msg = (f'before={before!r} clear_sdk={sdk!r} after={after[0]!r}'
           f' recheck={after[1]!r}')
    if after == [0, 0]:
        return 'OK ERROR_CLEARED ' + msg
    return ('ERROR_NOT_CLEARED ' + msg + ' (원인 확인 뒤 로봇 전원을 껐다 켜고'
            ' MOTION_READ_STATE 로 다시 확인)')


def _wok_port(dev=Path('/dev'), tty=Path('/sys/class/tty')):
    """웍 팔의 udev 별칭과 유일한 CH340 장치가 일치해야 한다.

    [수정 2026-12-24] aab4 로봇에만 있던 수정을 저장소로 옮김: USB 를 다시 꽂아 ttyUSB 번호가 바뀌어도 찾음.
    """
    target = (dev / 'ttyJETCOBOT').resolve(strict=True)
    candidates = []
    for entry in tty.glob('ttyUSB[0-9]*'):
        usb = (entry / 'device').resolve(strict=True).parents[1]
        if ((usb / 'idVendor').read_text().strip() == '1a86'
                and (usb / 'idProduct').read_text().strip() == '7523'):
            candidates.append(dev / entry.name)
    if candidates != [target]:
        raise RuntimeError(f'Port mismatch: {target}, CH340 devices: {candidates}')
    return target


def verify_device(arm_id: str, port: str) -> None:
    """실물 구동부를 켤 때 장비(MAC)와 시리얼 점유를 먼저 확인한다.

    fuser 는 sudo 없이 돈다: 팀 도구(agent.py)와 이 구동부는 같은 jetcobot
    사용자로 돌기 때문에 서로 보인다. [수정 2026-12-14] 오류 문구 보강

    Raises:
        RuntimeError: 다른 로봇이거나, 포트가 다르거나, 점유 중일 때.
    """
    if arm_id not in DEVICE_MAC:
        raise RuntimeError(f'{arm_id}: no verified physical device, fake backend only')
    mac = Path('/sys/class/net/eth0/address').read_text().strip()
    if mac != DEVICE_MAC[arm_id]:
        raise RuntimeError(f'Robot mismatch: eth0 {mac} != {DEVICE_MAC[arm_id]}'
                           f' ({arm_id})')
    expected = _wok_port() if arm_id == 'cook_arm_b' else Path('/dev/ttyUSB0')
    if Path(port).resolve(strict=True) != expected:
        raise RuntimeError(f'Port mismatch: {port} -> {Path(port).resolve()}')
    p = subprocess.run(['fuser', port], capture_output=True, text=True,
                       timeout=3)
    if p.returncode != 1 or p.stdout.strip() or p.stderr.strip():
        raise RuntimeError(f'Serial busy: {port} 를 쓰는 프로그램(PID'
                           f' {p.stdout.strip()} {p.stderr.strip()})이 있음.'
                           ' 젯코봇 도구 연결을 끊은 뒤 다시 시작')


def run(arm: str, jobs: dict, default=None) -> None:
    """개발 PC에서 실행: 동작 이름만 ArmJob 으로 보낸다(서버 없으면 끝냄).

    python3 -m frybot_arm.arms.aa85.aa85_motions home --speed 20
    """
    import signal
    import uuid
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions
    from action_msgs.msg import GoalStatus
    from frybot_interfaces.action import ArmJob

    parser = argparse.ArgumentParser(description='ROS 2 ArmJob 단일 동작')
    names = (*jobs, *DIRECT_JOBS)
    if default:
        parser.add_argument('job', choices=names, nargs='?', default=default)
    else:
        parser.add_argument('job', choices=names)
    parser.add_argument('--master', action='store_true', help='Master Controller 경유')
    parser.add_argument('--speed', type=int, help='send_angles 속도 1~100')
    args = parser.parse_args()
    if args.master and arm not in ARM_IDS:
        parser.error('접시 이송 팔은 조리 Master를 거치지 않습니다.')
    if args.master and args.job in DIRECT_JOBS:
        parser.error('상태 조회와 서보 작업은 해당 팔에 직접 전송하세요.')
    if args.speed is not None and not 1 <= args.speed <= 100:
        parser.error('--speed 는 1~100')
    arm_id = DEVICE_IDS[arm]
    endpoint = '/frybot_arm/arm_job' if args.master else f'/{arm_id}/arm_job'
    task_id = uuid.uuid4().hex
    params = '{}' if args.speed is None else f'{{"speed": {args.speed}}}'
    goal = ArmJob.Goal(task_id=task_id, arm_id=arm_id,
                       job=PREFIX + args.job.upper(), params_json=params)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('motion_client_' + task_id[:10])
    client = ActionClient(node, ArmJob, endpoint)
    interrupted = False

    def interrupt(*_):
        nonlocal interrupted
        interrupted = True

    def report(msg):
        fb = msg.feedback
        print(f'{fb.progress:6.1%} {fb.phase}', flush=True)

    def wait(future, timeout):
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not future.done():
            raise SystemExit('응답 시간 초과. 실제 팔 상태 확인 필요. 자동 재전송 없음.')
        return future.result()

    previous = signal.signal(signal.SIGINT, interrupt)
    try:
        print(endpoint, goal.job, params, task_id, flush=True)
        if not client.wait_for_server(timeout_sec=5):
            raise SystemExit('Action 서버 없음. 명령을 보내지 않았습니다.')
        if interrupted:
            raise SystemExit('전송 전 취소')
        handle = wait(client.send_goal_async(goal, feedback_callback=report), 10)
        if not handle.accepted:
            raise SystemExit('Goal 거절. 드라이버 설정, 동작명, 점유 및 관제 상태 확인')
        result = handle.get_result_async()
        deadline = time.monotonic() + 300
        while not result.done():
            if interrupted or time.monotonic() >= deadline:
                print('취소 요청 전송. 결과 대기 중', flush=True)
                handle.cancel_goal_async()
                break
            rclpy.spin_once(node, timeout_sec=.1)
        reply = wait(result, 10)
        print('Result', reply.result.success, reply.result.reason)
        if reply.status != GoalStatus.STATUS_SUCCEEDED or not reply.result.success:
            raise SystemExit(1)
    finally:
        signal.signal(signal.SIGINT, previous)
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
