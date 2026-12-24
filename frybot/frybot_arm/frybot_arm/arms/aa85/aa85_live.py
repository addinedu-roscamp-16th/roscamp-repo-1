"""aa85 이름 동작 실행기: 동작 파일의 robot.moveJ(...) 를 한 줄씩 부드럽게(최소저크·경유점) 실행.

[신규 2026-12-18] aa85 탭: PC 실험에서 사용자가 확인한 이동 방식(2026-12-17 '부드럽게', 'x2 속도',
'경유점에서 멈추지 않게', 놓기 전 0.5 초 멈춤, 2026-12-18 털기 2 배·9→20 0.7 배)을 팀 구동부에서 쓰게 함.
공용 joint_motion.execute(한 자세씩 보내고 멈춤 확인)는 다른 팔도 쓰므로 그대로 두고, aa85 동작은
모두 이 실행기(aa85_motions.TRACKS)로 돈다.

동작 파일에서 쓰는 것(robot = Live 또는 aa85_basket.Basket):
  robot.moveJ(goal, only=None, via=False, speed=1.0, near=False, line=False)
      via=True: 이 자세에서 멈추지 않고 다음 moveJ 로 이어 감(모서리 둥글게, aa85_smooth.blend).
      speed: 속도 배수(1.0 = 기본, 2.0 = 두 배, 0.7 = 0.7 배). near=True: 0.5 배 이하(손잡이 근처 등).
      only: 움직일 관절 번호, 나머지는 지금 값.
      line=True: [2026-12-18] 그리퍼 끝(TCP)이 지금 자리에서 goal 까지 직선으로 감(방향은 고르게 바뀜).
        PC 실물 확인(접시 든 채 25 -> 26, 27 -> 28, 사용자 OK). 5 mm·2 도마다 IK(aa85_basket._ik).
      final=이름: [추가 2026-12-23] calib.json speed 의 최종 배율. MOVE_X 를 곱하지 않음(결정 8)
  robot.hold(초), robot.gripper_open(), robot.gripper_close()
  robot.held: [추가 2026-12-23] 들고 있는 것·단계 기록(core/held_state). set 은 부른 즉시 저장됨(명령 전에 적음)
속도: 동작 요청의 speed(params_json, 없으면 구동부 speed 40)가 40 일 때 기본(최고 20 도/초, 40 도/초^2).
  요청 speed 를 20 으로 주면 모든 이동이 0.5 배. 동작의 첫 이동은 0.5 배 이하(팀 규칙 '첫 이동 속도 20').
재생: cook_arm_driver.JobRunner._play(팀 궤적 재생, fresh mode 1, 20 Hz, 0.12 초 선행, SDK 속도 50) —
  PC 실험 서버(experiments/moveit_traj/armd.sh traj)와 같은 값.
검사(joint_motion.execute 와 같음): 움직이기 전에 전체 경로의 관절 한계·J6 경계, 준비 상태(오류 코드·전원·
  서보 연결), 이동 뒤 오류 코드. 그리퍼 닫기: [수정 2026-12-22] 구동부가 확인 없이 OK 를 줌. 전에는 실물 닫기를 늘 GRIPPER_UNCONFIRMED 로
  돌려줌(빈 닫힘과 파지를 구분할 근거 없음) → 닫힌 값을 읽어 기록하고, held=(하한, 상한)을 주면 그 범위일
  때만 계속(아니면 NOT_HELD).
기록: FRYBOT_AA85_STATE(기본 ~/.local/state/frybot/aa85)의 motion.jsonl.
"""
import json
import os
from pathlib import Path
import time

import numpy as np

from frybot_arm.arms.aa85 import aa85_smooth
from frybot_arm.core import joint_motion
from frybot_arm.core.held_state import HeldState
from frybot_arm import team_motion

STATE = Path(os.environ.get('FRYBOT_AA85_STATE', str(Path.home() / '.local/state/frybot/aa85')))
BASE_SPEED = 40          # 요청 speed 가 이 값이면 속도 배수 1.0
FIRST_SCALE = 0.5        # 동작의 첫 이동 상한(팀 규칙: 첫 이동 SDK 속도 20 = 40 의 절반)
NEAR_SCALE = 0.5
# [수정 2026-12-22] 사용자: 접시·주걱을 잡거나 놓는 순간(slow=True)만 빼고 모든 이동을 1.7배로.
# 첫 이동 상한도 이 이동들은 0.5 x 1.7 = 0.85. 1.7배를 곱해 속도 한도(aa85_smooth.SCALE_RANGE)를 넘는 이동(털기 2배)은 그대로
MOVE_X = joint_motion.JOB_SPEED_X['cook_arm_a']
PLAY_HINT = {'speed': 50, 'lead': 0.12, 'hz': 20}
FOLLOW_MIN_SCALE = 0.8   # [추가 2026-12-23] 이 배수 이상인 공중 이동만 속도를 맞춘 재생(_play follow)
LINE_STEP_MM, LINE_STEP_DEG = 5.0, 2.0   # 직선 이동 IK 점 간격
LINE_TOL_MM, LINE_TOL_DEG = 1.0, 1.0     # 직선 위 점의 IK 허용 오차


# [추가 2026-12-21, 옮김 2026-12-23] 주걱을 잡은 손끝 자세 기록 파일
TURNER_GRASP = 'turner_grasp.json'


def forget_turner_grasp() -> None:
    """[추가 2026-12-23] 주걱을 잡은 기록을 지운다(결정 6)."""
    (STATE / TURNER_GRASP).unlink(missing_ok=True)


def speed_of(name):
    """[추가 2026-12-23] calib.json speed 의 구간 배율(최종값. 1.0 = 요청 speed 40 그대로). 결정 8."""
    from frybot_arm.vision import arm_vision
    return arm_vision.calib('cook_arm_a')['speed'][name]


class Stop(Exception):
    """순서를 멈추는 이유(작업 결과의 reason)."""


class Live:
    """한 번의 실행. 동작 함수의 robot. moveJ 는 via 가 아니면 바로 움직인다."""

    LOG = 'motion.jsonl'

    def __init__(self, runner, canceled, feedback, speed, name=''):
        self.r = runner
        self.canceled = canceled
        self.fb = feedback
        self.held = getattr(runner, 'held', None) or HeldState()   # [추가 2026-12-23]
        self.name = name
        self.scale = float(speed or BASE_SPEED) / BASE_SPEED
        self.pending = []        # [(관절값, 배수, 이름, slow, 최종 배율인지)] via 로 모아 둔 자세
        self.first = True
        self.move_x = MOVE_X     # [추가 2026-12-23] 되돌아가기(aa85_recover)는 1.0
        self.last = None
        self.n = 0
        self.run_id = time.strftime('%Y%m%d_%H%M%S')
        self.t0 = time.monotonic()
        STATE.mkdir(parents=True, exist_ok=True)
        self._log = open(STATE / self.LOG, 'a', encoding='utf-8')

    # ---- 기록·공용 ----
    def log(self, **k):
        k = dict(run=self.run_id, motion=self.name, t=round(time.monotonic() - self.t0, 2), **k)
        self._log.write(json.dumps(k, ensure_ascii=False,
                                   default=lambda o: np.round(o, 2).tolist()) + '\n')
        self._log.flush()

    def close(self):
        self._log.close()

    def _check(self):
        if self.canceled():
            self.r._halt()
            raise Stop('CANCELED')

    def _read(self):
        cur = self.r.read_angles()
        if cur is None:
            raise Stop('ARM_OFFLINE')
        return [float(v) for v in cur]

    def _seed(self):
        """다음 자세 계산의 시작값(모아 둔 via 의 마지막, 없으면 지금 자세)."""
        if self.pending:
            return list(self.pending[-1][0])
        if self.last is None:
            self.last = self._read()
        return list(self.last)

    # ---- 자세 계산(Basket 이 바꿈) ----
    def target(self, goal, only=None, back=0.0, up=0.0):
        """moveJ 목표 관절값과 기록 이름."""
        if back or up:
            raise Stop('BAD_MOTION: back/up 은 바구니 동작(cook_fried_chicken)에서만')
        q = [float(v) for v in goal]
        if only:
            if not set(only) <= {1, 2, 3, 4, 5, 6}:
                raise Stop(f'BAD_MOTION: only 는 1~6: {only!r}')
            base = self._seed()
            q = [q[j] if j + 1 in only else base[j] for j in range(6)]
        return q, 'moveJ'

    # ---- 동작 파일에서 부르는 것 ----
    def moveJ(self, goal, only=None, via=False, speed=1.0, near=False, back=0.0, up=0.0, line=False, slow=False,
              final=''):
        """관절 이동(위 모듈 설명). slow=True: MOVE_X 를 곱하지 않음(접시·주걱을 잡거나 놓는 순간).

        final: [추가 2026-12-23] calib.json speed 의 이름. 그 값이 최종 배율(MOVE_X·speed·near 를 곱하지 않음).
        """
        self._check()
        q, name = self.target(goal, only, back, up)
        sc = speed_of(final) if final else float(speed) * (NEAR_SCALE if near else 1.0)
        if line:
            if via or final:
                raise Stop('BAD_MOTION: line 과 via·final 을 같이 쓸 수 없음')
            self.flush()
            return self._line([round(float(v), 2) for v in q], sc, name, slow)
        self.pending.append(([round(float(v), 2) for v in q], sc, name, slow, bool(final)))
        if not via:
            self.flush()

    def _line(self, goal, sc, name, slow=False, ramp=None):
        """지금 자리 -> goal 을 TCP 직선으로(moveJ line=True). ramp: aa85_smooth.ramp_line 의 속도 모양."""
        from frybot_arm.arms.aa85 import aa85_basket as ab   # aa85_basket 이 이 모듈을 씀(순환 방지)
        cur = self._read()
        tool = np.array(ab._cal()['tool_offset_flange_mm'], float)
        A, B = ab.tcp(cur, tool), ab.tcp(goal, tool)
        dist = float(np.linalg.norm(B[:3, 3] - A[:3, 3]))
        dR = B[:3, :3] @ A[:3, :3].T
        ang = float(np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1))))
        n = max(2, int(np.ceil(max(dist / LINE_STEP_MM, ang / LINE_STEP_DEG))))
        # 방향: A 에서 B 로 같은 축·고른 각도(회전 벡터를 s 배)
        w = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]])
        axis = w / np.linalg.norm(w) if np.linalg.norm(w) > 1e-9 else np.array([0, 0, 1.0])
        K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        knots, q, worst = [list(cur)], np.array(cur, float), (0.0, 0.0)
        for k in range(1, n):
            s = k / n
            th = np.radians(ang) * s
            R = (np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K) @ A[:3, :3]
            p = A[:3, 3] + s * (B[:3, 3] - A[:3, 3])
            q = ab._ik(p, R, q, tool, 60.0)
            pe, re = ab._err(q, p, R, tool)
            worst = (max(worst[0], pe), max(worst[1], re))
            knots.append([float(v) for v in q])
        knots.append(list(goal))
        if worst[0] > LINE_TOL_MM or worst[1] > LINE_TOL_DEG:
            raise Stop(f'LINE_IK {name} {worst[0]:.1f}mm {worst[1]:.1f}deg')
        self._go(knots, sc, f'line:{name}', along=True, slow=slow, ramp=ramp and (dist, ramp))

    def _go(self, pts, sc, names, along=False, slow=False, ramp=None, fixed=False):
        """지금 자리에서 pts(관절값 목록)를 지나 끝에서 정지. along=True: 촘촘한 점을 그대로 따라감(직선).

        ramp: (직선 길이 mm, 속도 모양). [추가 2026-12-23]
        fixed: sc 가 최종 배율이라 MOVE_X 를 곱하지 않음. [추가 2026-12-23]
        """
        self._check()
        cur = joint_motion.into_limits(self._read())   # [수정 2026-12-24] 넘어 섰으면 한계에서 출발
        if cur is None:
            raise Stop(f'INVALID_ANGLES ({names})')
        if not along:
            pts = [cur] + [list(p) for p in pts]
        elif np.abs(np.array(pts[0]) - cur).max() > 1.5:
            raise Stop(f'START_CHANGED ({names})')
        # [수정 2026-12-22] 이동 1.7배(잡는·놓는 순간과, 곱하면 한도를 넘는 이동은 그대로)
        x = 1.0 if slow or fixed or sc * self.move_x > aa85_smooth.SCALE_RANGE[1] else self.move_x
        scale = self.scale * sc * x
        if self.first:
            scale = min(scale, FIRST_SCALE * x)
        prev = pts[0]
        for q in pts[1:]:
            try:
                joint_motion.check_angles(q)
            except ValueError as e:
                raise Stop(f'{e} ({names})') from None
            why = joint_motion.j6_problem(prev[5], q[5])
            if why:
                raise Stop(f'{why} ({names})')
            prev = q
        # [추가 2026-12-23] ramp: 천천히 출발해 점점 빠르게. 거리가 짧아 못 쓰면 예전 along
        shaped = aa85_smooth.ramp_line(pts, *ramp) if ramp else None
        times, angles = shaped or (aa85_smooth.along(pts, scale) if along else aa85_smooth.plan(pts, scale))
        self.first = False
        self.n += 1
        label = f'{self.n}:{names}'
        self.fb(label, 0.0)
        t_start = time.monotonic()
        if len(times) < 2:
            reason = 'OK'
        else:
            seg = team_motion.Segment(times=times, angles=angles, grips=[], grip0=None,
                                      windows=[[0.0, times[-1]]],
                                      # [수정 2026-12-23] 공중 이동만 속도를 맞춰 보냄. 직선(along)·잡기·
                                      # 놓기(slow)와 느린 꽂기(FOLLOW_MIN_SCALE 아래)는 예전 그대로
                                      hint=dict(PLAY_HINT, follow=(not along and not slow
                                                                   and scale >= FOLLOW_MIN_SCALE),
                                                # [추가 2026-12-23] 읽기에 막히면 홈 안에서 건너뛰지 않고 이어 감
                                                hold=shaped is not None))
            reason = self.r._play(seg, self.canceled,
                                  lambda _stage, p: self.fb(label, float(p)))
        if reason == 'OK':
            code = joint_motion.read_error(self.r)
            self.r.record_stage('after_move', error=code)
            reason = joint_motion.error_reason(code) or 'OK'
        elif reason == 'ARM_TIMEOUT':
            code = joint_motion.read_error(self.r)
            if code != 0:
                reason += f' error={code!r} ({joint_motion.error_text(code)})'
        self.log(step='move', name=names, to=pts[-1], scale=round(scale, 2),
                 plan_s=round(times[-1], 2), took=round(time.monotonic() - t_start, 2), reason=reason)
        if reason != 'OK':
            raise Stop(reason if reason == 'CANCELED' else f'{reason} ({names})')
        self.last = list(pts[-1])

    def flush(self):
        """모아 둔 자세들을 한 번에(멈추지 않고) 감. 끝 자세에서 정지."""
        if not self.pending:
            return
        pend, self.pending = self.pending, []
        fixed = {'fixed': True} if any(p[4] for p in pend) else {}
        self._go([p[0] for p in pend], min(p[1] for p in pend), '>'.join(p[2] for p in pend),
                 slow=any(p[3] for p in pend), **fixed)

    def wait_stopped(self):
        """[추가 2026-12-23] 동작 끝에서 보드가 '안 움직임'(is_moving 0)이라고 할 때까지 기다림.

        재생(_play)은 끝 자세 3도 안에 들면 바로 끝나 팔이 아직 움직일 수 있음. 가상 시험에서 볶음밥
        PICK_PLATE 가 끝나고 6 ms 뒤 PLACE_PLATE 가 'ARM_MOVING moving=1' 로 거절됨(접시를 든 채 멈춤).
        move_timeout 안에 0 이 안 되면 기록만 남김: 다음 동작의 준비 확인(check_ready)이 그대로 막음.
        """
        t0 = time.monotonic()
        while True:
            self._check()
            with self.r.lock:
                moving = self.r.b.is_moving()
            took = time.monotonic() - t0
            if (type(moving) is int and moving == 0) or took >= self.r.cfg['move_timeout']:
                break
            if self.r._pause(1.0 / PLAY_HINT['hz'], self.canceled):
                raise Stop('CANCELED')
        self.log(step='stopped', moving=moving, took=round(took, 2))

    def hold(self, seconds):
        """그 자리에서 seconds 초(앞의 via 는 먼저 끝까지 감)."""
        self.flush()
        self._check()
        if not 0 < float(seconds) <= joint_motion.HOLD_MAX:
            raise Stop(f'BAD_HOLD {seconds}')
        if self.r._pause(float(seconds), self.canceled):
            raise Stop('CANCELED')

    def gripper_open(self):
        self.flush()
        self._grip(joint_motion.GRIP_OPEN)

    def gripper_close(self, held=None):
        """닫기. held=(하한, 상한)이면 닫힌 값이 그 범위일 때만 계속. Returns 닫힌 값(못 읽으면 None)."""
        self.flush()
        return self._grip(joint_motion.GRIP_CLOSED, held)

    def _grip(self, value, held=None):
        self._check()
        self.n += 1
        self.fb(f'{self.n}:gripper', 0.0)
        reason = self.r.grip_step(value, joint_motion.GRIP_SEC, self.canceled)
        g = None
        # [수정 2026-12-22] 닫기는 구동부가 확인 없이 OK 를 줌(사용자 결정). 읽은 값은 기록하고, held 를 준 닫기만 봄
        if value != joint_motion.GRIP_OPEN and reason == 'OK':
            s = joint_motion.gripper_state(self.r, self.canceled)
            g = s.get('value') if s.get('valid') else None
            if held is not None and g is None:
                reason = 'GRIPPER_UNREADABLE'
            elif held is not None and not held[0] <= g <= held[1]:
                reason = f'NOT_HELD gripper={g}'
            else:
                reason = 'OK'
        self.log(step='grip', value=value, read=g, reason=reason)
        # [추가 2026-12-23] 결정 6: 그리퍼를 열면 주걱을 잡은 기록도 지움(놓은 주걱의 기록으로 꽂지 않게)
        if value == joint_motion.GRIP_OPEN and reason == 'OK':
            forget_turner_grasp()
        if reason != 'OK':
            raise Stop(reason)
        return g


class _Dry:
    """움직이기 전 전체 경로 검사용 기록기(고정값을 그대로 모음, 카메라·그리퍼 단계는 건너뜀)."""

    def __init__(self):
        self.goals = []
        self.held = HeldState()   # 기록은 메모리에만(파일을 바꾸지 않음)
        self.calls = 0          # 그리퍼·카메라 등 자세 아닌 단계 수(그리퍼만 있는 동작도 빈 동작이 아님)

    def moveJ(self, goal, only=None, **_):
        self.goals.append((list(goal), only))

    def basket_in(self, goal, **_):
        """[추가 2026-12-24] 바구니 넣기(Basket.basket_in)의 끝 자세."""
        self.moveJ(goal)

    def __getattr__(self, name):
        def step(*a, **k):
            self.calls += 1
        return step


def preflight(steps, start) -> str:
    """joint_motion.execute 처럼 움직이기 전에 관절 한계·J6 경계를 전체 경로로 검사('' = 통과)."""
    dry = _Dry()
    steps(dry)
    if not dry.goals and not dry.calls:
        return 'BAD_MOTION EMPTY_JOB'
    last = [float(v) for v in start]
    path = [('current', last[5])]
    for i, (goal, only) in enumerate(dry.goals, 1):
        q = [goal[j] if not only or j + 1 in only else last[j] for j in range(6)]
        try:
            joint_motion.check_angles(q)
        except ValueError as e:
            return f'{e} step{i}'
        path.append((f'step{i}', q[5]))
        last = q
    return joint_motion.j6_path_error(path) or ''


def run(runner, canceled, feedback, speed, steps, make=Live, name='') -> str:
    """실행 틀: 시작 자세·전체 경로·준비 확인 → 서보 켜기 → steps(robot) → 'OK' 또는 멈춘 이유."""
    if canceled():
        return 'CANCELED'
    feedback('check', 0.0)
    start = runner.read_angles()
    if start is None:
        return 'ARM_OFFLINE'
    try:
        joint_motion.check_read(start)
    except ValueError as e:
        return str(e)
    why = preflight(steps, start) or joint_motion.check_ready(runner)
    if why:
        return why
    with runner.lock:
        if canceled():
            return 'CANCELED'
        runner.record_stage('focus', sdk=runner.b.focus_all_servos(), motion=name)
    if canceled():
        runner._halt()
        return 'CANCELED'
    job = make(runner, canceled, feedback, speed or runner.cfg['speed'], name)
    try:
        steps(job)
        job.flush()
        job.wait_stopped()
        job.log(step='done', total_s=round(time.monotonic() - job.t0, 1))
        return 'OK'
    except Stop as s:
        job.log(step='stop', why=str(s))
        return str(s) + (joint_motion._stop_check(runner) if not str(s).startswith('CANCELED') else '')
    finally:
        job.close()
