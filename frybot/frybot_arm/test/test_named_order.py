"""[수정 2026-12-19] 통합 3단계 1차: 볶음밥 이름 동작 순서(마스터 작업 배정).

실물·ROS 그래프 없이 마스터 메서드만 부른다. 하위 작업 전송(_dispatch)을 가짜로
바꿔 보낸 순서·시각·params 를 기록한다. 대기 2초는 시험 시간 때문에 줄여서 본다
(설정값 2.0 은 test_config_is_confirmed_order 에서 따로 확인).
"""
from pathlib import Path
import threading
import time
from types import SimpleNamespace

import pytest

from frybot_arm import tool_motion
from frybot_arm.core import joint_motion
from frybot_arm.core.cook_order import CookOrder
from frybot_arm.master_controller import ArmMasterController

CONFIG = Path(__file__).resolve().parents[1] / 'config'
A, B, F = 'cook_arm_a', 'cook_arm_b', 'jetcobot_aa1f'
WAIT = 0.2       # 시험용 대기(설정은 2.0)
MOVE = 0.03      # 가짜 팔 한 동작 시간
AFTER = 0.15     # 시험용 '출발 뒤' 시간(설정은 1.0)
TOSS, TURNER = 'MOTION_WOK_TOSS_SOLO_TWICE', 'MOTION_PICK_TURNER'


def rice(wait=WAIT):
    m = tool_motion.load_config(str(CONFIG / 'cell_motions.yaml'))['COOK_FRIED_RICE']
    # [수정 2026-12-22] repeat 의 쉬는 시간도 줄임. after 는 AFTER 로
    def short(i):
        return {'wait': ('wait', wait), 'after': i[:2] + (AFTER,),
                'repeat': i[:3] + (wait, i[-1])}.get(i[0], i)
    phases = [(name, {arm: [short(i) for i in lane] for arm, lane in lanes.items()})
              for name, lanes in m['phases']]
    return dict(m, phases=phases)


class Arms:
    """가짜 하위 작업 전송: 동작마다 MOVE 초(멈출 사유가 생기면 그 사유로 끝)."""

    def __init__(self, results=None, delays=None, ready=None, checks=None, silent=()):
        self.results = results or {}     # (팔, 동작, 몇 번째) 또는 (팔, 동작) → reason
        self.delays = delays or {}       # 동작 → 초
        self.ready = ready or {}         # 팔 → READY 응답
        self.checks = checks or {}       # 동작 → 움직이기 전 검사 시간(초)
        self.silent = silent             # 피드백을 보내지 않는 동작
        self.log, self.lock, self.count = [], threading.Lock(), {}

    def __call__(self, gh, requests, timeout=None, pulse=None, stop=None, on_fail=None):
        if all(g.job == joint_motion.READY_JOB for g, _ in requests.values()):
            self._rec('ready', sorted(requests))
            return '', {arm: SimpleNamespace(reason=self.ready.get(arm, joint_motion.READY_OK))
                        for arm in requests}
        assert len(requests) == 1        # 이름 동작은 팔 하나씩 보냄
        (arm, (goal, fb)), = requests.items()
        with self.lock:
            n = self.count[(arm, goal.job)] = self.count.get((arm, goal.job), 0) + 1
        self._rec('start', arm, goal.job, goal)
        def say(label, progress=0.):
            if goal.job not in self.silent:
                fb(SimpleNamespace(feedback=SimpleNamespace(phase=f'{goal.job}:{label}', progress=progress)))
        say('check')
        say('1:moveJ')                   # 실물도 첫 명령을 보내기 전에 진행률 0 으로 한 번 냄
        time.sleep(self.checks.get(goal.job, 0.))
        self._rec('move', arm, goal.job)
        say('1:moveJ', .01)
        end = time.monotonic() + self.delays.get(goal.job, MOVE)
        while time.monotonic() < end:
            why = stop()
            if why:
                self._rec('stopped', arm, goal.job, why)
                return why, {}
            time.sleep(.002)
        reason = self.results.get((arm, goal.job, n), self.results.get((arm, goal.job), ''))
        self._rec('end', arm, goal.job, reason or 'OK')
        return reason, ({} if reason else {arm: SimpleNamespace(reason='OK')})

    def _rec(self, *event):
        with self.lock:
            self.log.append((time.monotonic(),) + event)

    def events(self, kind):
        return [e for e in self.log if e[1] == kind]

    def first(self, kind, job, n=1):
        hits = [e for e in self.log if e[1] == kind and e[3] == job]
        return hits[n - 1][0]

    def jobs(self):
        return [e[3] for e in self.events('start')]


def master(arms, motion=None, params=''):
    m = ArmMasterController.__new__(ArmMasterController)
    m._motions = {'COOK_FRIED_RICE': motion or rice()}
    m._arms = dict.fromkeys([A, B, F])
    m.stopping = threading.Event()
    m._plan, m._order, m._busy_lock = {}, CookOrder(), threading.Lock()
    m._ready_sec = 1.0
    m._fms = SimpleNamespace(reason=lambda: '')
    logs = []
    m.get_logger = lambda: SimpleNamespace(info=logs.append, warning=logs.append)
    m._logs = logs
    m._dispatch = arms

    def no_j6(*_):
        raise AssertionError('이름 동작 순서는 마스터 J6 사전 검사를 하지 않음')
    m._check_cell_j6 = no_j6
    done = []
    gh = SimpleNamespace(
        request=SimpleNamespace(job='COOK_FRIED_RICE', arm_id='cook_cell', task_id='T1',
                                params_json=params),
        is_cancel_requested=False, is_active=False,
        succeed=lambda: done.append('succeed'), abort=lambda: done.append('abort'),
        canceled=lambda: done.append('canceled'))
    return m, gh, done


def test_config_is_confirmed_order():
    """설정이 사용자 확정 순서와 같다. [수정 2026-12-22] 웍질 되풀이, 웍 복귀는 주걱 꽂기 1초 뒤."""
    m = tool_motion.load_config(str(CONFIG / 'cell_motions.yaml'))['COOK_FRIED_RICE']
    assert m['mode'] == tool_motion.PLAY_NAMED and m['speed'] is None and not m['steps']
    got = [(name, {arm: [i[:2] if i[0] == 'motion' else i for i in lane]
                   for arm, lane in lanes.items()}) for name, lanes in m['phases']]
    assert got == [
        # [수정 2026-12-21] aa1f 는 조리 순서에서 뺌(서빙 LOAD 로 이송, test_serving_arm)
        ('prep', {B: [('motion', 'MOTION_WOK_STANDBY')]}),
        ('plate_toss', {
            A: [('motion', 'MOTION_PICK_PLATE'), ('motion', 'MOTION_PLACE_PLATE')],
            B: [('repeat', TOSS, 'MOTION_PLACE_PLATE', 2.0, 10.4)]}),
        # [수정 2026-12-23] 이 앞에서 마스터가 큐를 보고 기다리는 튀김을 끼움(test_cook_line.py)
        ('turner_toss', {
            A: [('motion', TURNER)],
            B: [('motion', 'MOTION_WOK_STANDBY'), ('repeat', TOSS, TURNER, 2.0, 10.4)]}),
        ('pour', {B: [('motion', 'MOTION_WOK_TO_PLATE')]}),
        ('serve', {A: [('motion', 'MOTION_SERVE_RICE')]}),
        ('tools', {A: [('motion', 'MOTION_PLACE_TURNER')],
                   B: [('after', 'MOTION_PLACE_TURNER', 3.0), ('motion', 'MOTION_WOK_RETURN')]}),
        ('push', {A: [('motion', 'MOTION_MOVE_FOOD_PLATE')]}),
        ('handoff', {A: [('motion', 'MOTION_CELL_RETURN')]})]
    assert tool_motion.named_arms(m) == [A, B]


def test_full_order_runs_in_confirmed_order():
    arms = Arms(delays={TURNER: .45, 'MOTION_PLACE_TURNER': .4})
    m, gh, done = master(arms, params='{"speed": 30, "cook_task_id": "C7", "menu": "FRIED_RICE", '
                                      '"play": "steps", "keyframes": []}')
    result = m._execute_cell(gh)
    assert result.success and result.reason == 'OK' and done == ['succeed']
    # 시작 전 두 팔 READY, 그 뒤에만 동작([수정 2026-12-21] aa1f 는 조리 순서에서 뺌)
    assert arms.log[0][1:] == ('ready', [A, B])
    assert sorted(arms.jobs()) == sorted(
        ['MOTION_WOK_STANDBY'] + ['MOTION_PICK_PLATE', 'MOTION_PLACE_PLATE', 'MOTION_PICK_TURNER']
        + [TOSS] * arms.jobs().count(TOSS)
        + ['MOTION_WOK_TO_PLATE', 'MOTION_SERVE_RICE', 'MOTION_PLACE_TURNER', 'MOTION_WOK_RETURN',
           'MOTION_MOVE_FOOD_PLATE', 'MOTION_CELL_RETURN'])
    # 웍 대기 자세가 끝난 뒤 1구간
    assert arms.first('start', 'MOTION_PICK_PLATE') > arms.first('end', 'MOTION_WOK_STANDBY')
    assert arms.first('start', 'MOTION_WOK_TOSS_SOLO_TWICE') > arms.first('end', 'MOTION_WOK_STANDBY')
    # 웍질 사이 대기는 앞 웍질이 끝난 뒤부터
    tosses = arms.jobs().count(TOSS)
    assert tosses >= 2
    # [수정 2026-12-24] 접시를 놓으면 바로 주걱. 웍질은 끊지 않고 이어 가므로 대기 자세 확인을 다시 보내지 않음
    assert 0 <= arms.first('start', TURNER) - arms.first('end', 'MOTION_PLACE_PLATE') < .1
    for n in range(1, tosses):
        gap = (arms.first('start', 'MOTION_WOK_TOSS_SOLO_TWICE', n + 1)
               - arms.first('end', 'MOTION_WOK_TOSS_SOLO_TWICE', n))
        assert WAIT <= gap < WAIT + .15
    # 붓기는 주걱 준비(PICK_TURNER) 끝과 마지막 웍질 끝을 모두 기다림
    pour = arms.first('start', 'MOTION_WOK_TO_PLATE')
    assert pour > arms.first('end', 'MOTION_PICK_TURNER')
    assert pour > arms.first('end', TOSS, tosses)
    assert arms.first('start', 'MOTION_SERVE_RICE') > arms.first('end', 'MOTION_WOK_TO_PLATE')
    # [수정 2026-12-22] 웍 복귀는 주걱 꽂기가 움직이기 시작하고 AFTER 초 뒤(꽂기가 끝나기 전)
    gap = arms.first('start', 'MOTION_WOK_RETURN') - arms.first('move', 'MOTION_PLACE_TURNER')
    assert AFTER <= gap < AFTER + .1
    assert arms.first('start', 'MOTION_WOK_RETURN') < arms.first('end', 'MOTION_PLACE_TURNER')
    assert arms.first('start', 'MOTION_MOVE_FOOD_PLATE') > max(
        arms.first('end', 'MOTION_PLACE_TURNER'), arms.first('end', 'MOTION_WOK_RETURN'))
    assert arms.first('start', 'MOTION_CELL_RETURN') > arms.first('end', 'MOTION_MOVE_FOOD_PLATE')
    # 하위 작업: 팔·이름·예상 시간, speed·play·keyframes 는 넘기지 않음
    import json
    for _, _, arm, job, goal in arms.events('start'):
        assert goal.arm_id == arm and goal.job == job and goal.task_id == 'T1'
        params = json.loads(goal.params_json)
        assert params == {'cook_task_id': 'C7', 'menu': 'FRIED_RICE',
                          'cell_job': 'COOK_FRIED_RICE', 'phase': params['phase']}
        assert goal.duration > 0
    starts = {e[3]: e[4] for e in arms.events('start')}
    assert F not in {e[2] for e in arms.events('start')}
    assert starts['MOTION_WOK_TOSS_SOLO_TWICE'].duration == 10.4


def test_one_arm_failure_cancels_other_lane_and_stops_order():
    """접시 놓기 실패 → 진행 중인 웍질 취소, 다음 웍질·다음 구간 없음, 첫 실패 사유."""
    arms = Arms(results={(A, 'MOTION_PLACE_PLATE'): 'NOT_HELD gripper=40'},
                delays={'MOTION_WOK_TOSS_SOLO_TWICE': 5.0})
    m, gh, done = master(arms)
    t0 = time.monotonic()
    result = m._execute_cell(gh)
    assert not result.success and result.reason == 'NOT_HELD gripper=40' and done == ['abort']
    assert time.monotonic() - t0 < 2.0           # 웍질 5 s 를 기다리지 않음
    assert [e[2:4] for e in arms.events('stopped')] == [(B, 'MOTION_WOK_TOSS_SOLO_TWICE')]
    assert arms.jobs().count('MOTION_WOK_TOSS_SOLO_TWICE') == 1
    assert 'MOTION_PICK_TURNER' not in arms.jobs() and 'MOTION_WOK_TO_PLATE' not in arms.jobs()


def test_failure_during_wait_skips_next_toss():
    """aab4 가 웍질 사이 대기 중에 aa85 가 실패하면 다음 웍질을 보내지 않음."""
    arms = Arms(results={(A, 'MOTION_PICK_PLATE'): 'PLATE_NOT_FOUND'},
                delays={'MOTION_PICK_PLATE': .1})
    m, gh, _ = master(arms, rice(wait=1.0))
    result = m._execute_cell(gh)
    assert result.reason == 'PLATE_NOT_FOUND'
    assert arms.jobs().count('MOTION_WOK_TOSS_SOLO_TWICE') == 1


def test_toss_repeats_until_turner_then_finishes_current():
    """[신규 2026-12-22] 주걱 잡기가 길면 4묶음 넘게, 끝나면 하던 묶음을 마치고 붓기."""
    arms = Arms(delays={TURNER: 1.0, TOSS: .15})
    m, gh, _ = master(arms, rice(wait=.05))
    assert m._execute_cell(gh).success
    n, turner = arms.jobs().count(TOSS), arms.first('end', TURNER)
    assert n >= 5 and not arms.events('stopped')
    assert arms.first('start', TOSS, n) < turner + .03      # 끝난 뒤 새 묶음을 시작하지 않음
    assert arms.first('start', 'MOTION_WOK_TO_PLATE') > max(turner, arms.first('end', TOSS, n))


def test_toss_runs_once_even_if_turner_is_already_done():
    arms = Arms(delays={TOSS: .4})
    m, gh, _ = master(arms)
    # [수정 2026-12-24] 접시·주걱 구간에 걸쳐 하던 묶음 하나(전에는 구간마다 한 번씩)
    assert m._execute_cell(gh).success and arms.jobs().count(TOSS) == 1
    assert arms.first('end', TURNER) < arms.first('end', TOSS) < arms.first('start', 'MOTION_WOK_TO_PLATE')


# ---- [신규 2026-12-24] 접시를 놓은 뒤 웍질을 기다리지 않고 주걱으로 ----

PLACE = 'MOTION_PLACE_PLATE'


@pytest.mark.parametrize('who, job', [(A, TURNER), (B, TOSS)])
def test_failure_after_plate_stops_both_arms(who, job):
    """주걱 구간까지 이어 간 웍질과 주걱 잡기 중 하나가 실패하면 다른 팔도 바로 멈추고 붓지 않음."""
    arms = Arms(results={(who, job): 'ARM_FAIL'},
                delays={TOSS: 5.0, TURNER: .2} if who == A else {TOSS: .3, TURNER: 5.0})
    m, gh, done = master(arms)
    t0 = time.monotonic()
    assert m._execute_cell(gh).reason == 'ARM_FAIL' and done == ['abort']
    assert time.monotonic() - t0 < 2.0
    assert [e[3] for e in arms.events('stopped')] == [TOSS if who == A else TURNER]
    assert arms.jobs().count(TOSS) == arms.jobs().count(TURNER) == 1
    assert 'MOTION_WOK_TO_PLATE' not in arms.jobs()
    assert not [t for t in threading.enumerate() if t.name.startswith('lane-')]


@pytest.mark.parametrize('how', ['CANCELED', 'E_STOP'])
@pytest.mark.parametrize('fry', [False, True])
def test_stop_while_toss_goes_on_after_plate(how, fry):
    """접시를 놓은 뒤 웍질 중 취소·정지: 두 팔 모두 멈춤. 기다리던 튀김은 시작하지 않고 큐에 남음."""
    arms = Arms(delays={TOSS: 5.0, TURNER: 5.0})
    m, gh, _ = master(arms)
    if fry:
        m._order.add('F1', 'COOK_FRIED_CHICKEN')
    why = []
    m._fms = SimpleNamespace(reason=lambda: why[0] if why else '')

    def stop_soon():
        while not [e for e in arms.events('end') if e[3] == PLACE]:
            time.sleep(.005)
        time.sleep(.15)
        if how == 'CANCELED':
            gh.is_cancel_requested = True
        else:
            why.append(how)
    threading.Thread(target=stop_soon, daemon=True).start()
    assert m._execute_cell(gh).reason == how
    assert sorted(e[3] for e in arms.events('stopped')) == sorted([TOSS] if fry else [TOSS, TURNER])
    assert (TURNER in arms.jobs()) is not fry and arms.jobs().count(TOSS) == 1
    assert m._order.waiting() == (['F1'] if fry else [])
    assert not [t for t in threading.enumerate() if t.name.startswith('lane-')]


def test_different_toss_is_not_carried():
    """두 구간의 되풀이가 다르면 이어 가지 않고 전처럼 구간이 모두 끝난 뒤 넘어감."""
    motion = rice()
    turner = dict(motion['phases'])['turner_toss']
    turner[B][-1] = turner[B][-1][:3] + (.1, turner[B][-1][-1])
    arms = Arms(delays={TOSS: .3})
    m, gh, _ = master(arms, motion)
    assert m._execute_cell(gh).success
    assert arms.first('start', TURNER) > arms.first('end', TOSS) > arms.first('end', PLACE)
    assert arms.jobs().count('MOTION_WOK_STANDBY') == 2


def test_wok_return_counts_from_real_departure():
    """움직이기 전 검사(check) 시간은 세지 않음. 피드백이 없으면 주걱 꽂기가 끝난 뒤."""
    place, back = 'MOTION_PLACE_TURNER', 'MOTION_WOK_RETURN'
    arms = Arms(delays={place: .5}, checks={place: .3})
    m, gh, _ = master(arms)
    assert m._execute_cell(gh).success
    assert AFTER <= arms.first('start', back) - arms.first('move', place) < AFTER + .1
    arms = Arms(delays={place: .2}, silent=(place,))
    m, gh, _ = master(arms)
    assert m._execute_cell(gh).success
    assert arms.first('start', back) > arms.first('end', place)


@pytest.mark.parametrize('silent', [(), ('MOTION_PLACE_TURNER',)])
def test_turner_place_failure_keeps_wok(silent):
    """주걱 꽂기가 출발하지 못하거나 1초 안에 실패하면 웍 복귀를 보내지 않음."""
    arms = Arms(results={(A, 'MOTION_PLACE_TURNER'): 'TURNER_PLACE_NO_REF'}, silent=silent)
    m, gh, _ = master(arms)
    assert m._execute_cell(gh).reason == 'TURNER_PLACE_NO_REF'
    assert 'MOTION_WOK_RETURN' not in arms.jobs()


def test_failure_is_shared_before_cancel_cleanup():
    """[신규 2026-12-22] aa85 실패의 취소 정리(최대 2초) 동안 다음 웍질을 보내지 않음."""
    class Slow(Arms):
        def __call__(self, gh, requests, *a, on_fail=None, **k):
            out = super().__call__(gh, requests, *a, on_fail=on_fail, **k)
            if out[0] == 'ARM_TIMEOUT':
                on_fail(out[0])
                time.sleep(.6)
            return out
    arms = Slow(results={(A, 'MOTION_PICK_PLATE'): 'ARM_TIMEOUT'}, delays={'MOTION_PICK_PLATE': .1})
    m, gh, _ = master(arms)
    assert m._execute_cell(gh).reason == 'ARM_TIMEOUT' and arms.jobs().count(TOSS) == 1


def test_linked_items_are_checked():
    sec = {'MOTION_X': 1.0, 'MOTION_Y': 1.0}
    after, rep = {'after': 'MOTION_Y', 'wait': 1.0}, {'repeat': 'MOTION_X', 'until': 'MOTION_Y', 'wait': 1.0}
    for lanes, match in [
            ({B: [after, 'MOTION_X']}, '한 번 있어야'), ({B: [rep]}, '한 번 있어야'),
            ({A: ['MOTION_Y', 'MOTION_Y'], B: [rep]}, '한 번 있어야'),
            ({A: ['MOTION_Y'], B: ['MOTION_Y', after, 'MOTION_X']}, '한 번 있어야'),
            ({A: ['MOTION_Y'], B: [after]}, '동작으로 끝나야'),
            ({A: ['MOTION_Y'], B: [dict(after, wait=0), 'MOTION_X']}, '형식'),
            ({A: ['MOTION_Y'], B: [dict(rep, x=1)]}, '형식'),
            ({A: ['MOTION_Y'], B: [dict(rep, until='MOTION_Z')]}, 'motion_sec'),
            ({A: [{'after': 'MOTION_X', 'wait': 1.0}, 'MOTION_Y'], B: [after, 'MOTION_X']}, '서로')]:
        with pytest.raises(ValueError, match=match):
            tool_motion.load_named('J', {'phases': [dict(lanes, name='p')]}, sec)


def test_wok_failure_blocks_pour():
    """세 번째 웍질이 실패하면 붓기를 보내지 않음(주걱 준비는 취소)."""
    arms = Arms(results={(B, 'MOTION_WOK_TOSS_SOLO_TWICE', 3): 'ENTRY_MISMATCH 4.2'}, delays={TURNER: 3.0})
    m, gh, _ = master(arms)
    assert m._execute_cell(gh).reason == 'ENTRY_MISMATCH 4.2'
    assert 'MOTION_WOK_TO_PLATE' not in arms.jobs()


def test_cancel_during_wait():
    arms = Arms(delays={TURNER: 3.0})
    m, gh, done = master(arms, rice(wait=5.0))

    def cancel_soon():
        time.sleep(.3)
        gh.is_cancel_requested = True
    threading.Thread(target=cancel_soon, daemon=True).start()
    t0 = time.monotonic()
    result = m._execute_cell(gh)
    assert result.reason == 'CANCELED' and done == ['canceled']
    assert time.monotonic() - t0 < 2.0
    assert arms.jobs().count('MOTION_WOK_TOSS_SOLO_TWICE') <= 2
    assert 'MOTION_WOK_TO_PLATE' not in arms.jobs()


def test_ready_must_be_explicit_for_all_three_arms():
    # [수정 2026-12-21] aa1f 가 순서에서 빠져 웍 팔로 확인
    arms = Arms(ready={B: 'OK'})
    m, gh, _ = master(arms)
    assert m._execute_cell(gh).reason == f'STATE_UNCONFIRMED arm={B}'
    assert not arms.events('start')


def test_transfer_not_ok_fails_order():
    """마지막 동작의 불합격은 주문 실패(마스터는 결과 문자열을 해석하지 않음).

    [수정 2026-12-21] aa1f 이송이 조리 순서에서 빠져 마지막 동작(aa85 초기자세)으로 확인
    """
    arms = Arms(results={(A, 'MOTION_CELL_RETURN'): 'PLACE_CHECK_FAIL dist=9.1 ang=2.0'})
    m, gh, done = master(arms)
    result = m._execute_cell(gh)
    assert result.reason == 'PLACE_CHECK_FAIL dist=9.1 ang=2.0' and done == ['abort']


def test_goal_arms_and_missing_arm():
    m, _, _ = master(Arms())
    goal = SimpleNamespace(arm_id='cook_cell', job='COOK_FRIED_RICE')
    assert m._goal_arms(goal) == [A, B]   # [수정 2026-12-21] aa1f 뺌


@pytest.mark.parametrize('lane,match', [
    (['WOK_TOSS'], '동작 이름'),
    (['motion_wok_standby'], '동작 이름'),
    (['MOTION_'], '동작 이름'),
    (['MOTION_UNKNOWN'], 'motion_sec'),
    (['MOTION_WOK_STANDBY', {'wait': 0}], '대기'),
    (['MOTION_WOK_STANDBY', {'wait': -1}], '대기'),
    (['MOTION_WOK_STANDBY', {'wait': True}], '대기'),
    (['MOTION_WOK_STANDBY', {'wait': 1, 'x': 1}], '대기'),
    (['MOTION_WOK_STANDBY', {'wait': 1.0}], '동작으로 끝나야'),
    ([{'wait': 1.0}], '동작으로 끝나야'),
    ([], '비었습니다'),
])
def test_named_config_rejects_bad_lane(lane, match):
    spec = {'phases': [{'name': 'p', B: lane}]}
    with pytest.raises(ValueError, match=match):
        tool_motion.load_named('X', spec, {'MOTION_WOK_STANDBY': 3.0})


def test_named_config_rejects_bad_phases(tmp_path):
    sec = {'MOTION_WOK_STANDBY': 3.0}
    for spec, match in [({'phases': []}, '구간 목록'),
                        ({'phases': [{'name': 'p'}]}, '팔이 없습니다'),
                        ({'phases': [{B: ['MOTION_WOK_STANDBY']}]}, '이름'),
                        ({'phases': [{'name': 'p', B: ['MOTION_WOK_STANDBY']},
                                     {'name': 'p', B: ['MOTION_WOK_STANDBY']}]}, '겹칩니다')]:
        with pytest.raises(ValueError, match=match):
            tool_motion.load_named('X', spec, sec)
    cfg = tmp_path / 'c.yaml'
    cfg.write_text('motion_sec: {MOTION_WOK_STANDBY: 3}\njobs:\n  X:\n    speed: 30\n'
                   '    phases: [{name: p, cook_arm_b: [MOTION_WOK_STANDBY]}]\n', encoding='utf-8')
    with pytest.raises(ValueError, match='다른 키'):
        tool_motion.load_config(str(cfg))


def test_master_drops_named_order_with_unknown_arm(tmp_path):
    """arm_ids 에 없는 팔(예: transfer_arm 을 끈 경우)이 있으면 그 작업을 등록하지 않음."""
    m = ArmMasterController.__new__(ArmMasterController)
    # [수정 2026-12-21] aa1f 가 조리 순서에서 빠져, 웍 팔(B)을 끈 경우로 확인
    m._arms = dict.fromkeys([A])
    errors = []
    m.get_logger = lambda: SimpleNamespace(error=errors.append, info=lambda _: None)
    motions = m._load_motions(str(CONFIG / 'cell_motions.yaml'))
    # 볶음밥(웍 팔 씀)만 빠지고 aa85 만 쓰는 튀김은 남음
    assert 'COOK_FRIED_RICE' not in motions and 'COOK_FRIED_CHICKEN' in motions
    assert 'FRIED_CHICKEN_1215_02_STEPS' in motions
    assert any(B in e for e in errors)
