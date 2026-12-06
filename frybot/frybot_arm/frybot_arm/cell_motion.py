"""양팔 조리 셀: 팀 동작 구간(cook_arm_poses.yaml)으로 셀 작업을 구간으로 푼다.

[수정 2026-12-04] 새 파일: 팀 조리 동작 JSON 적용(작업 지시 2026-12-04).
Master Controller(cell_plan:=motion)가 씁니다. choreography.Choreographer
(IK 배치)를 대신해, 구동부와 같은 자세 파일(config/cook_arm_poses.yaml)의
작업 값으로 하위 작업과 키프레임을 만듭니다.
  - 궤적 작업(motion·windows): 원본 궤적 점(0.05초 간격)을 그대로 키프레임
    으로 실어 보냄(대역 arm_controller 가 재생). 실물 구동부는 키프레임을
    쓰지 않고 같은 작업 값을 자기가 재생합니다.
  - 자세 목록 작업(steps): 지금 자세에서 자세마다 관절 속도 _STEP_DPS 로
    잡은 시간의 키프레임(대역 표시용 추정, 실물 시간과 다름).
  - 정지 작업(hold): 같은 구간의 다른 팔 작업이 끝날 때까지 그 자리.
셀 작업 → 구간 → 팔별 하위 작업의 짝은 CELL_PHASES 에 있습니다(관제와
팔 사이의 ArmJob 작업 이름·순서는 그대로).

[수정 2026-12-04] 정정 1·3(사용자 결정): 자세 파일의 cell_timelines 에 있는
셀 작업(정정 3: 젓기 STIR_ASSIST)은 구간으로 나누지 않고 시간표로 풉니다.
timeline() 이 (출발 시각, 한 팔 구간) 목록을 만들고, TimelineRun 이 셀
작업 시작부터 잰 시각에 팔마다 차례로 보냅니다(두 팔이 원본처럼 겹침).
"""

# [수정 2026-12-04] 정정 1: 시간표 실행(TimelineRun)용
from collections.abc import Callable
import time

import yaml

from frybot_arm.choreography import CELL_JOBS
from frybot_arm.choreography import CellPlan
from frybot_arm.choreography import Keyframe
from frybot_arm.choreography import Phase
from frybot_arm.choreography import SubJob
from frybot_arm.cook_arm_driver import find_spec
from frybot_arm.cook_arm_driver import load_arm_config

# 셀 작업 → [(구간 이름, {역할: 하위 작업})]. 역할 wok = 웍 팔(왼팔),
# helper = 오른팔. 같은 구간의 하위 작업은 함께 시작하고(Master 가 동시에
# 보냄) 둘 다 끝나야 다음 구간. 젓기는 9번에서 오른팔이 주걱을 잡는
# 동안(grab) 웍 팔이 화구로 가고 있었으나, 웍질은 웍 팔 혼자 하는 작업이라
# 잡기를 젓기 작업 앞 구간으로 옮김
CELL_PHASES = {
    'STIR_ASSIST': [('grab', {'helper': 'STIR_ASSIST', 'wok': 'WOK_HOLD'}),
                    ('stir', {'helper': 'STIR_ASSIST', 'wok': 'WOK_HOLD'})],
    'PLATE': [('fetch', {'helper': 'FETCH_BOWL', 'wok': 'WOK_HOLD'}),
              ('pour', {'helper': 'FETCH_BOWL', 'wok': 'POUR'})],
    'PLACE_HANDOFF': [('place', {'helper': 'PLACE_HANDOFF',
                                 'wok': 'WOK_HOLD'})],
}
# 웍 팔 STIR_FRY 의 구간: 화구에 없으면 toss1(준비 자세 → 화구 → 웍질),
# 있으면 toss2(웍질 → 준비 자세로 복귀)
WOK_PHASES = ('toss1', 'toss2')
# 그리퍼 이벤트의 물건(장면 상태용)
_GRIP_OBJECT = {'STIR_ASSIST': 'spatula', 'FETCH_BOWL': 'plate',
                'PLACE_HANDOFF': 'plate'}
# 첫 키프레임 시각(초, choreography._FIRST_SEC 와 같은 값)
_FIRST_SEC = 0.3
# [수정 2026-12-04] 정정 1: 시간표 하위 작업의 첫 키프레임 시각(초). 같은
# 팔의 앞 작업 끝 = 다음 작업 시작인 곳(웍질 1 → 젓기)에서 0.3 s 씩 밀리지
# 않게 한 표본(0.05 s)만 둠. 대역은 시작 자세가 멀면 스스로 늘림
_TIMELINE_FIRST_SEC = 0.05
# 자세 목록 작업의 대역 표시용 관절 속도(도/초)와 그리퍼 시간(초)
_STEP_DPS = 30.0
_GRIP_SEC = 0.5


# [수정 2026-12-04] 정정 1: 시간표의 팔 역할
_ROLES = ('wok', 'helper')


def load_timelines(path: str) -> dict:
    """자세 파일의 cell_timelines 를 읽는다.

    Args:
        path: config/cook_arm_poses.yaml 경로.

    Returns:
        셀 작업 이름 → [{arm, job, phase, at}] (at 순서). 절이 없으면 {}.

    Raises:
        OSError: 파일을 읽지 못할 때.
        ValueError: 역할·시각이 잘못됐을 때.
    """
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    out = {}
    for job, rows in (data.get('cell_timelines') or {}).items():
        items = []
        for r in rows:
            if r.get('arm') not in _ROLES or not r.get('job'):
                raise ValueError(f'cell_timelines.{job}: bad row {r}')
            at = float(r.get('at', 0.0))
            if at < 0.0:
                raise ValueError(f'cell_timelines.{job}: at < 0 ({r})')
            items.append(dict(arm=r['arm'], job=str(r['job']),
                              phase=str(r.get('phase', '')), at=at))
        out[job] = sorted(items, key=lambda r: r['at'])
    return out


class TimelineRun:
    """셀 작업 시간표를 실행한다(ROS 와 무관, Master 가 씀).

    팔마다 하위 작업을 시간표 순서로 하나씩 보낸다. 출발 시각(셀 작업
    시작부터 잰 초)이 되고 그 팔의 앞 하위 작업이 끝났으면 보냄. 앞
    작업이 늦게 끝났으면 끝난 직후 보내고 밀린 시간을 경고함(건너뛰지
    않음). 하위 작업 하나가 실패하거나 셀 작업이 취소되면 나머지 팔의
    하위 작업을 모두 취소하고 그 사유로 끝냄.

    Attributes:
        started: (팔, 구간 이름, 계획 시각, 실제 시각) 보낸 순서.
        finished: (팔, 구간 이름, 끝난 시각, 사유) 끝난 순서.
    """

    def __init__(self, items: list, start: Callable, *,
                 clock: Callable = time.monotonic, late_sec: float = 0.2,
                 log: Callable | None = None,
                 on_done: Callable | None = None) -> None:
        """실행 준비.

        Args:
            items: [(출발 시각 초, Phase)]. Phase 에는 팔 하나만.
            start: start(at, phase, arm) → 하위 작업 객체. 객체는
                poll() → None(진행 중) | (성공 여부, 사유), cancel() 을 가짐.
            clock: 초 단위 시계.
            late_sec: 이보다 늦게 보내면 경고(초).
            log: 경고·정보 문자열을 받는 함수(level, 문자열).
            on_done: on_done(arm, phase) 하위 작업이 성공으로 끝날 때.
        """
        self.items = sorted(items, key=lambda it: it[0])
        self._start, self._clock = start, clock
        self._late, self._log = late_sec, log or (lambda lv, s: None)
        self._on_done = on_done or (lambda a, p: None)
        self.queues = {}
        for at, ph in self.items:
            (arm,) = ph.subjobs
            self.queues.setdefault(arm, []).append((at, ph))
        self.cur = {a: None for a in self.queues}
        self.started, self.finished = [], []
        self.t0 = None

    @property
    def duration(self) -> float:
        """계획 전체 길이(초) = 가장 늦게 끝나는 하위 작업."""
        return max((at + max(s.duration for s in ph.subjobs.values())
                    for at, ph in self.items), default=0.0)

    def step(self, cancel_requested: bool) -> str | None:
        """한 번 확인한다.

        Args:
            cancel_requested: 셀 작업 취소 요청이 왔는지.

        Returns:
            None(진행 중), 'OK', 'CANCELED' 또는 실패 사유.
        """
        if self.t0 is None:
            self.t0 = self._clock()
        if cancel_requested:
            self._abort()
            return 'CANCELED'
        el = self._clock() - self.t0
        for arm, q in self.queues.items():
            cur = self.cur[arm]
            if cur is not None:
                res = cur[2].poll()
                if res is None:
                    continue
                ok, reason = res
                self.finished.append((arm, cur[1].name, round(el, 3),
                                      reason if not ok else 'OK'))
                self.cur[arm] = None
                if not ok:
                    self._log('warn', f'{arm} {cur[1].name}: {reason} '
                              '- cancel other sub-jobs')
                    self._abort()
                    return reason or 'ARM_FAIL'
                self._on_done(arm, cur[1])
            if q and el >= q[0][0]:
                at, ph = q.pop(0)
                lag = el - at
                if lag > self._late:
                    self._log('warn', f'{arm} {ph.name} late by {lag:.2f} s '
                              f'(planned +{at:.2f} s)')
                self.started.append((arm, ph.name, at, round(el, 3)))
                self._log('info', f'{arm} {ph.name} start +{el:.2f} s '
                          f'(planned +{at:.2f} s)')
                self.cur[arm] = (at, ph, self._start(at, ph, arm))
        if any(self.queues.values()) or any(self.cur.values()):
            return None
        return 'OK'

    def _abort(self, wait_sec: float = 2.0) -> None:
        """진행 중인 하위 작업을 모두 취소하고 끝나기를 잠깐 기다린다."""
        live = [c for c in self.cur.values() if c is not None]
        for c in live:
            c[2].cancel()
        t_end = self._clock() + wait_sec
        while live and self._clock() < t_end:
            live = [c for c in live if c[2].poll() is None]
            time.sleep(0.02)
        self.cur = {a: None for a in self.cur}
        for q in self.queues.values():
            q.clear()

    def run(self, cancel_requested: Callable, poll_sec: float = 0.02) -> str:
        """끝날 때까지 step() 을 되풀이한다.

        Args:
            cancel_requested: 취소 요청이 왔는지 돌려주는 함수.
            poll_sec: 확인 간격(초).

        Returns:
            'OK', 'CANCELED' 또는 실패 사유.
        """
        while True:
            res = self.step(cancel_requested())
            if res is not None:
                return res
            time.sleep(poll_sec)


class MotionChoreographer:
    """자세 파일의 작업 값으로 셀 작업을 구간으로 푼다.

    Attributes:
        left: 웍 팔 id.
        right: 오른팔 id.
        cfg: 팔 id → load_arm_config() 결과.
        q: 팔 id → 마지막으로 끝낸 자세(도, 추정).
        wok_at_burner: 웍 팔이 화구 위에 있다고 보는지(toss1 뒤 True,
            toss2 뒤 False).
    """

    def __init__(self, poses_path: str, left: str, right: str) -> None:
        """두 팔의 작업 값을 읽는다.

        Args:
            poses_path: config/cook_arm_poses.yaml 경로.
            left: 웍 팔 id.
            right: 오른팔 id.

        Raises:
            OSError: 파일을 읽지 못할 때.
            ValueError: 팔 구역이 없거나 값이 잘못됐을 때.
        """
        self.left, self.right = left, right
        self.cfg = {a: load_arm_config(poses_path, a) for a in (left, right)}
        self.q = {a: tuple(c['base']) for a, c in self.cfg.items()}
        self.wok_at_burner = False
        # [수정 2026-12-04] 정정 1: 셀 작업 시간표(cell_timelines)
        self.timelines = load_timelines(poses_path)
        for job, rows in self.timelines.items():
            for r in rows:
                arm = self.left if r['arm'] == 'wok' else self.right
                if self.spec(arm, r['job'], r['phase']) is None:
                    raise ValueError(f'cell_timelines.{job}: {arm} has no '
                                     f'{r["job"]}@{r["phase"]}')

    def spec(self, arm: str, job: str, phase: str = '', menu: str = ''):
        """구동부와 같은 순서로 찾은 작업 값(없으면 None)."""
        return find_spec(self.cfg[arm]['jobs'], job, phase, menu)

    def _subjob(self, arm: str, job: str, phase: str, menu: str,
                until: float = 0.0) -> SubJob:
        """작업 값 하나를 하위 작업(키프레임)으로 만든다.

        Raises:
            ValueError: 그 팔에 작업 값이 없을 때(구동부는 NO_POSE).
        """
        spec = self.spec(arm, job, phase, menu)
        if spec is None:
            raise ValueError(f'{arm}: no pose for {job}@{phase}/{menu}')
        q0 = self.q[arm]
        obj = _GRIP_OBJECT.get(job)
        grip = self.cfg[arm]['gripper']
        if spec.get('traj') is not None:
            seg = spec['traj']
            kfs = [Keyframe(_FIRST_SEC + t, tuple(q), f'p{i}')
                   for i, (t, q) in enumerate(zip(seg.times, seg.angles,
                                                  strict=True))]
            for gt, gv in seg.grips if grip and obj else ():
                k = next((k for k in kfs if k.t >= _FIRST_SEC + gt),
                         kfs[-1])
                k.event = f'{"grip" if gv < 50 else "release"}:{obj}'
            kfs[-1].label = 'end'
            return SubJob(arm, job, q0, None, kfs)
        if spec['hold'] or not spec['steps']:
            kfs = [Keyframe(_FIRST_SEC, q0, 'hold')]
            if until > _FIRST_SEC:
                kfs.append(Keyframe(until, q0, 'hold_end'))
            return SubJob(arm, job, q0, None, kfs)
        kfs, t, q = [], _FIRST_SEC, q0
        for i, (kind, val) in enumerate(spec['steps']):
            if kind == 'gripper':
                if not grip:
                    continue
                t += _GRIP_SEC
                ev = (f'{"grip" if val < 50 else "release"}:{obj}'
                      if obj else '')
                kfs.append(Keyframe(t, q, f'step{i + 1}', None, ev))
                continue
            d = max(abs(a - b) for a, b in zip(q, val, strict=True))
            t += max(_GRIP_SEC, d / _STEP_DPS)
            q = tuple(val)
            kfs.append(Keyframe(t, q, f'step{i + 1}'))
        return SubJob(arm, job, q0, None, kfs)

    def _phase(self, name: str, jobs: dict, menu: str) -> Phase:
        """구간 하나: 움직이는 작업을 먼저 만들고 정지 작업 시간을 맞춘다."""
        arms = {'wok': self.left, 'helper': self.right}
        subs, holds = {}, []
        for role, job in jobs.items():
            arm = arms[role]
            spec = self.spec(arm, job, name, menu)
            if spec is not None and spec['hold']:
                holds.append((arm, job))
                continue
            subs[arm] = self._subjob(arm, job, name, menu)
        until = max([s.duration for s in subs.values()] + [_FIRST_SEC])
        for arm, job in holds:
            subs[arm] = self._subjob(arm, job, name, menu, until)
        return Phase(name, subs)

    def plan(self, job: str, menu: str = '') -> CellPlan:
        """셀 작업 하나를 구간 목록으로 푼다.

        구간마다 앞 구간이 끝났을 때의 자세를 이어 씀(계획 안에서만,
        실제로 끝난 뒤 commit() 으로 확정).

        Args:
            job: CELL_JOBS 중 하나.
            menu: 메뉴(params_json 의 menu).

        Returns:
            CellPlan.

        Raises:
            ValueError: 모르는 셀 작업이거나 작업 값이 없을 때.
        """
        if job not in CELL_JOBS:
            raise ValueError(f'unknown cell job: {job}')
        saved = dict(self.q)
        try:
            phases = []
            for name, jobs in CELL_PHASES[job]:
                ph = self._phase(name, jobs, menu)
                pour = ph.subjobs.get(self.left)
                if pour is not None and pour.job == 'POUR' \
                        and pour.keyframes:
                    pour.keyframes[-1].event = 'food:plate'
                phases.append(ph)
                self._advance(ph.subjobs.values())
        finally:
            self.q = saved
        return CellPlan(job, phases)

    # [수정 2026-12-04] 정정 1: 셀 작업 시간표
    def timeline(self, job: str, menu: str = '') -> list:
        """시간표가 있는 셀 작업을 (출발 시각, 한 팔 구간) 목록으로 푼다.

        Args:
            job: cell_timelines 의 셀 작업 이름(예: STIR_ASSIST).
            menu: 메뉴(params_json 의 menu).

        Returns:
            [(출발 시각 초, Phase)] 시각 순서. 웍 팔의 첫 STIR_FRY 첫
            키프레임에 food:wok 이벤트.

        Raises:
            ValueError: 시간표가 없거나 작업 값이 없을 때.
        """
        rows = self.timelines.get(job)
        if not rows:
            raise ValueError(f'no cell timeline: {job}')
        saved = dict(self.q)
        out, wok_food = [], False
        try:
            for r in rows:
                arm = self.left if r['arm'] == 'wok' else self.right
                sub = self._subjob(arm, r['job'], r['phase'], menu)
                for k in sub.keyframes:
                    k.t -= _FIRST_SEC - _TIMELINE_FIRST_SEC
                if (arm == self.left and r['job'] == 'STIR_FRY'
                        and not wok_food and sub.keyframes):
                    sub.keyframes[0].event = 'food:wok'
                    wok_food = True
                if sub.keyframes:
                    self.q[arm] = tuple(sub.keyframes[-1].q)
                out.append((r['at'], Phase(r['phase'] or r['job'],
                                           {arm: sub})))
        finally:
            self.q = saved
        return out

    def wok(self, menu: str = '') -> Phase:
        """웍 팔 STIR_FRY 한 번(toss1 또는 toss2)의 구간."""
        name = WOK_PHASES[1] if self.wok_at_burner else WOK_PHASES[0]
        sub = self._subjob(self.left, 'STIR_FRY', name, menu)
        if sub.keyframes:
            sub.keyframes[0].event = 'food:wok'
        return Phase(name, {self.left: sub})

    def single(self, arm: str, job: str, menu: str = '') -> Phase | None:
        """한 팔 작업 중 궤적 작업이면 그 구간(아니면 None)."""
        spec = self.spec(arm, job, '', menu) if arm in self.cfg else None
        if spec is None or spec.get('traj') is None:
            return None
        return Phase('single', {arm: self._subjob(arm, job, '', menu)})

    def _advance(self, subjobs) -> None:
        for s in subjobs:
            if s.keyframes:
                self.q[s.arm] = tuple(s.keyframes[-1].q)

    def commit(self, phases) -> None:
        """끝난 구간들의 끝 자세를 지금 자세로 삼는다(웍 위치 포함).

        Args:
            phases: 끝까지 성공한 Phase 목록.
        """
        for ph in phases:
            self._advance(ph.subjobs.values())
            if ph.name == WOK_PHASES[0]:
                self.wok_at_burner = True
            # [수정 2026-12-04] 정정 3: toss2_full 삭제로 다시 이름 일치만
            elif ph.name == WOK_PHASES[1]:
                self.wok_at_burner = False

    def reset_wok(self) -> None:
        """웍질이 중간에 끝나면(취소·실패) 다음은 toss1 부터."""
        self.wok_at_burner = False
