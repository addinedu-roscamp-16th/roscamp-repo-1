"""[신규 2026-12-23] 실패 뒤 멈춘 큐, 두 팔 복귀(RECOVER) 순서와 관제와의 약속.

ROS 통신 없이 실제 마스터 메서드와 실제 cell_motions.yaml 을 쓰고, 두 팔 구동부만 대역(_dispatch)으로 둔다.
"""
import json
import os
import sys
import threading
import time
import types

import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from rclpy.action import GoalResponse  # noqa: E402

from frybot_arm import master_controller as mc  # noqa: E402
from frybot_arm.core import cook_order  # noqa: E402

A, B = 'cook_arm_a', 'cook_arm_b'
RICE, FRY = cook_order.RICE, cook_order.FRY
CELL = os.path.join(os.path.dirname(__file__), '..', 'config', 'cell_motions.yaml')
ACCEPT, REJECT = GoalResponse.ACCEPT, GoalResponse.REJECT
DELAY = .08      # 시험용 '출발 뒤' 시간(설정은 tools 구간 값)


def plan(parts=(), auto=False, rest=False, **k):
    return dict(dict(holding=None, stage='', auto=auto, parts=list(parts), need_person='', at_rest=rest,
                     skip=[], notice=''), **k)


def full():
    """주걱을 들고 웍이 기운 채 멈춤."""
    return dict(a=plan(['turner', 'plate', 'base'], holding='turner'), b=plan(['wok', 'base']))


class Arms:
    """두 구동부 대역. 구동부처럼 계획의 첫 part 만 받고, 끝낸 part 는 계획에서 뺀다."""

    def __init__(self):
        self.plans = {A: plan(rest=True), B: plan(rest=True)}
        self.sec, self.fail, self.log, self.bad = {}, {}, [], []
        self.lock, self.offline, self.asked = threading.Lock(), False, 0
        self.busy_until = 0.        # 앞 작업의 정지 확인이 끝나지 않아 거절하는 시각까지

    def __call__(self, gh, requests, timeout=None, pulse=None, stop=None, on_fail=None, clients=None):
        out = {}
        for arm, (goal, fb) in requests.items():
            if goal.job == mc.joint_motion.READY_JOB:
                if self.offline:
                    return 'ARM_OFFLINE', {}
                if time.monotonic() < self.busy_until:
                    return 'REJECTED', {}
                out[arm] = types.SimpleNamespace(reason=mc.joint_motion.READY_OK)
            elif goal.job == cook_order.RECOVER_PLAN:
                self.asked += 1
                out[arm] = types.SimpleNamespace(reason='OK PLAN ' + json.dumps(self.plans[arm]))
            else:
                reason = self.move(arm, goal, fb, stop)
                if reason != 'OK':
                    if on_fail:
                        on_fail(reason)
                    return reason, {}
                out[arm] = types.SimpleNamespace(reason='OK')
        return '', out

    def move(self, arm, goal, fb, stop):
        params, p = json.loads(goal.params_json), self.plans[arm]
        part = params['part']
        with self.lock:
            self.log.append((time.monotonic(), arm, part, 'start'))
        todo = [x for x in p['parts'] if x == part or x not in p['skip']]
        if goal.job != 'RECOVER' or set(params) != {'part'} or todo[:1] != [part]:
            self.bad.append((arm, goal.job, params, p['parts']))
            return 'BAD_PART'
        fb(types.SimpleNamespace(feedback=types.SimpleNamespace(phase=part, progress=.1)))
        end = time.monotonic() + self.sec.get(part, .02)
        while time.monotonic() < end:
            why = stop()
            if why:
                return why
            time.sleep(.002)
        if (arm, part) in self.fail:
            return self.fail[arm, part]
        with self.lock:
            self.log.append((time.monotonic(), arm, part, 'end'))
            p['parts'] = p['parts'][p['parts'].index(part) + 1:]
            if part in ('base', 'wok'):
                p.update(at_rest=True, holding=None, notice='', skip=[])
        return 'OK'

    def moves(self):
        with self.lock:
            return [(a, p) for _, a, p, k in self.log if k == 'start']

    def at(self, part, kind):
        return next(t for t, _, p, k in self.log if p == part and k == kind)


class Handle:
    def __init__(self, goal):
        self.request, self.is_cancel_requested, self.is_active = goal, False, True
        self.ends, self.result = [], None

    def succeed(self):
        self.ends.append('ok')

    def abort(self):
        self.ends.append('abort')

    def canceled(self):
        self.ends.append('canceled')


class Cell:
    """마스터 하나. 조리는 cook_end 에 결과를 적을 때까지 도는 것으로 흉내 낸다."""

    def __init__(self, monkeypatch):
        monkeypatch.setattr(mc, '_POLL_SEC', .002)
        m = self.m = mc.ArmMasterController.__new__(mc.ArmMasterController)
        self.logs, self.estop, self.cooked, self.cook_end = [], '', [], {}
        log = types.SimpleNamespace(info=self.logs.append, warning=self.logs.append, error=self.logs.append)
        m.get_logger = lambda: log
        m._busy, m._busy_lock, m._pending, m._accept_sec, m._plan = {}, threading.Lock(), {}, .5, {}
        m._recover_goals, m._ready_sec = {}, .05
        m._order, m.stopping, m._stop_t = cook_order.CookOrder(), threading.Event(), None
        m._fms = types.SimpleNamespace(wait_first=lambda stop: '', reason=lambda: self.estop, ever=False,
                                       beat=lambda estop: None)
        m._arms = {A: None, B: None}
        m._motions = m._load_motions(CELL)
        m._recover_steps = [s._replace(delay=(*s.delay[:2], DELAY)) if s.delay else s
                            for s in m._load_recover(CELL)]
        self.arms = m._dispatch = Arms()
        m._run_goal = self.cook
        self.run = True
        threading.Thread(target=self.timer, daemon=True).start()

    def timer(self):
        while self.run:
            self.m._check_paused()
            time.sleep(.005)

    def cook(self, gh):
        g = gh.request
        self.m._order.mark_moved(id(g))
        self.cooked.append(g.task_id)
        while g.task_id not in self.cook_end and not self.m._stop_reason(gh):
            time.sleep(.002)
        return self.m._finish(gh, g.job, self.m._stop_reason(gh) or self.cook_end[g.task_id])

    def send(self, arm, job, task, duration=0., params='{}'):
        goal = types.SimpleNamespace(task_id=task, arm_id=arm, job=job, duration=duration, params_json=params)
        gh = Handle(goal)
        gh.accepted = self.m._on_goal(goal)
        if gh.accepted == ACCEPT:
            def go():
                gh.result = self.m._execute(gh)
            threading.Thread(target=go, daemon=True).start()
        return gh

    def order(self, task, job=RICE):
        return self.send('cook_cell', job, task)

    def recover(self, arm=A, duration=30.):
        return self.send(arm, 'RECOVER', f'RECOVER-{arm}', duration)

    def fail(self, task='R1', reason='ARM_FAIL', a=None, b=None):
        """조리 하나가 실패한 상태로 만든다."""
        gh = self.order(task)
        until(lambda: task in self.cooked)
        self.arms.plans = {A: a or plan(rest=True), B: b or plan(rest=True)}
        self.cook_end[task] = reason
        until(lambda: gh.result)
        return gh


def until(pred, sec=3.):
    end = time.monotonic() + sec
    while not pred():
        assert time.monotonic() < end, '시간 초과'
        time.sleep(.002)


def answer(gh):
    until(lambda: gh.result)
    return gh.result


@pytest.fixture
def cell(monkeypatch):
    c = Cell(monkeypatch)
    yield c
    c.run = False
    c.m.stopping.set()
    assert not c.arms.bad


# ---- 설정 ----

def test_delay_is_read_from_tools_phase(cell):
    """출발 뒤 몇 초는 볶음밥 tools 구간 값 그대로. recover 에는 숫자를 적지 않음."""
    steps = cell.m._load_recover(CELL)
    tools = dict(cell.m._motions[RICE]['phases'])['tools']
    assert steps[0].delay == (B, A, tools[B][0][-1])
    with open(CELL, encoding='utf-8') as f:
        raw = yaml.safe_load(f)['recover']
    assert not any(isinstance(v, (int, float)) and not isinstance(v, bool) for i in raw for v in i.values())
    assert [(s.want, s.manual_only) for s in steps] == [
        ({A: 'turner', B: 'wok'}, False), ({A: 'plate'}, False), ({A: 'base'}, False), ({B: 'base'}, True)]


@pytest.mark.parametrize('raw', [None, [], [{'name': 'x'}], [{'cook_arm_a': 'base'}], [{'name': 'x', A: 3}],
                                 [{'name': 'x', A: 'turner', B: 'wok', 'delay_from': 'push'}],
                                 [{'name': 'x', A: 'turner', 'delay_from': 'tools'}],
                                 [{'name': 'x', A: 'base'}], [{'name': 'x', B: 'base', 'manual_only': True}],
                                 [{'name': 'x', A: 'base', B: 'base'}]])
def test_bad_recover_config(cell, raw):
    with pytest.raises(ValueError):
        cook_order.recover_steps(raw, cell.m._motions[RICE])


@pytest.mark.parametrize('change', ['no_wok', 'no_plate', 'swap', 'auto_wok_base', 'no_delay'])
def test_recover_config_must_have_every_part_in_order(cell, change):
    with open(CELL, encoding='utf-8') as f:
        raw = yaml.safe_load(f)['recover']
    cook_order.recover_steps(raw, cell.m._motions[RICE])        # 지금 설정은 맞음
    if change == 'no_wok':
        raw[0] = {'name': 'turner', A: 'turner'}
    elif change == 'no_plate':
        del raw[1]
    elif change == 'swap':
        raw[1], raw[2] = raw[2], raw[1]
    elif change == 'auto_wok_base':
        del raw[3]['manual_only']
    else:
        del raw[0]['delay_from']
    with pytest.raises(ValueError):
        cook_order.recover_steps(raw, cell.m._motions[RICE])


# ---- 결정 4: 멈춘 큐 ----

def test_queue_waits_then_continues_in_order(cell):
    c = cell
    first = c.order('R1')
    until(lambda: c.cooked == ['R1'])
    second, third = c.order('R2'), c.order('F3', FRY)
    c.arms.plans = {A: full()['a'], B: full()['b']}
    c.m._poured = False
    c.cook_end['R1'] = 'ARM_FAIL'
    answer(first)
    time.sleep(.2)
    assert c.cooked == ['R1'] and not second.ends and not c.arms.moves()      # 멈춤, 스스로 움직이지 않음
    c.cook_end.update(R2='OK', F3='OK')
    assert answer(c.recover()).success
    answer(third)
    assert c.cooked == ['R1', 'R2', 'F3'] and second.result.success           # 실패한 R1 은 다시 하지 않음


def test_auto_recovery_only_when_both_plans_say_auto(cell):
    c = cell
    c.fail(a=plan(['base'], auto=True), b=plan(['wok', 'base'], auto=True))
    until(lambda: not c.m._order.paused)
    assert c.arms.moves() == [(B, 'wok'), (A, 'base')]       # 스스로 할 때 웍 팔 base 는 안 보냄
    c.arms.log.clear()
    c.fail('R2', a=plan(['base'], auto=True), b=plan(['wok', 'base'], auto=False))
    time.sleep(.2)
    assert c.m._order.paused and not c.arms.moves()


def test_rest_pose_seen_resumes_without_moving(cell):
    c = cell
    c.fail(a=plan(['base']), b=plan(['base'], rest=True, auto=True))
    waiting = c.order('R2')
    time.sleep(.15)
    assert c.cooked == ['R1'] and not c.arms.moves()
    c.arms.plans[A] = plan(rest=True)            # 사람이 손으로 대기 자세에 돌려놓음
    until(lambda: 'R2' in c.cooked)
    assert not c.arms.moves() and not waiting.ends


def test_holding_at_rest_pose_is_not_rest(cell):
    cell.fail(a=plan(rest=True, holding='plate'))
    cell.order('R2')
    time.sleep(.15)
    assert cell.cooked == ['R1'] and cell.m._order.paused


def test_cancel_while_paused_is_not_started(cell):
    """멈춘 큐에서 취소(관제의 시간 제한 취소도 같음)되면 NOT_STARTED, 큐에서 빠지고 같은 번호로 다시 받음."""
    c = cell
    c.fail(**full())
    gh = c.order('R2')
    assert c.order('R2').accepted == REJECT      # 아직 기다리는 중이면 두 번 받지 않음
    gh.is_cancel_requested = True
    assert (answer(gh).reason, gh.ends) == ('NOT_STARTED', ['canceled'])
    assert c.m._order.waiting() == [] and c.m._order.paused
    assert c.order('R2').accepted == ACCEPT


def test_failed_task_can_be_retried_and_waits_for_recovery(cell):
    c = cell
    c.fail(**full())
    c.m._poured = False
    del c.cook_end['R1']
    assert c.order('R1').accepted == ACCEPT
    time.sleep(.05)
    assert c.cooked == ['R1']
    c.recover()
    until(lambda: c.cooked == ['R1', 'R1'])


def test_failed_inserted_fry_stops_rice_and_waits_for_it(cell):
    c = cell
    rice = c.order('R1')
    until(lambda: 'R1' in c.cooked)
    c.order('F2', FRY)
    out = []
    t = threading.Thread(target=lambda: out.append(c.m._fry_first(rice)))
    t.start()
    until(lambda: 'F2' in c.cooked)
    assert c.recover(B).accepted == REJECT
    c.arms.plans = {A: plan(['base'], auto=True), B: plan(['wok', 'base'], auto=True)}
    c.cook_end['F2'] = 'ARM_FAIL'
    t.join(2)
    assert out == [cook_order.FRY_FAILED]
    time.sleep(.05)
    assert not c.arms.moves()                       # 볶음밥이 아직 두 팔을 쥐고 있음
    c.cook_end['R1'] = out[0]
    answer(rice)
    until(lambda: not c.m._order.paused)
    assert c.arms.moves() == [(B, 'wok'), (A, 'base')]


@pytest.mark.parametrize('why', ['E_STOP', 'FMS_LOST'])
def test_no_auto_recovery_after_hard_stop(cell, why):
    c = cell
    gh = c.order('R1')
    until(lambda: c.cooked)
    c.arms.plans = {A: plan(['base'], auto=True), B: plan(['wok'], auto=True)}
    c.estop = why
    answer(gh)
    c.estop = ''
    time.sleep(.2)
    assert c.m._order.paused and not c.arms.moves()


def test_auto_recovery_waits_for_two_heartbeats(cell):
    """전체 정지의 취소가 정지 목록보다 먼저 와도 그 사이에 움직이지 않음."""
    c = cell
    c.m._fms.ever = True
    c.fail(reason='CANCELED', a=plan(['base'], auto=True), b=plan(['wok'], auto=True))
    time.sleep(.1)
    c.m._on_beat([])
    time.sleep(.05)
    assert not c.arms.moves()
    c.estop = 'E_STOP'
    c.m._on_beat([A])
    c.estop = ''
    c.m._on_beat([])
    time.sleep(.1)
    assert not c.arms.moves() and c.m._order.paused
    assert answer(c.recover()).success


def test_offline_plan_is_asked_again(cell):
    c = cell
    c.arms.offline = True
    c.fail(a=plan(['base'], auto=True))
    time.sleep(.1)
    assert c.m._order.paused
    c.arms.offline = False
    until(lambda: not c.m._order.paused)


# ---- 결정 7: 두 팔 순서 ----

def test_order_of_both_arms(cell):
    c = cell
    c.fail(**full())
    c.m._poured = False
    c.arms.plans[A]['skip'] = ['plate']              # 붓기 전인 것을 마스터가 아니까 접시도 되돌림
    c.arms.sec = {'turner': .3, 'wok': .1}
    got = answer(c.recover())
    assert got.success, got.reason
    assert c.arms.moves() == [(A, 'turner'), (B, 'wok'), (A, 'plate'), (A, 'base'), (B, 'base')]
    assert DELAY <= c.arms.at('wok', 'start') - c.arms.at('turner', 'start') < DELAY + .1
    assert c.arms.at('plate', 'start') > max(c.arms.at('wok', 'end'), c.arms.at('turner', 'end'))


@pytest.mark.parametrize('poured', [True, None])
def test_poured_plate_is_left_for_person(cell, poured):
    """부었으면(모르면 부은 것으로) 접시를 되돌리지 않고, 사람이 치운 뒤 다시 눌러야 큐가 이어짐."""
    c = cell
    c.fail(**full())
    c.m._poured = poured
    c.arms.plans[A]['skip'] = ['plate']
    c.order('R2')
    assert answer(c.recover()).reason.startswith('NEED_PERSON')
    assert c.arms.moves() == [(A, 'turner'), (B, 'wok'), (A, 'base'), (B, 'base')]
    time.sleep(.2)
    assert 'R2' not in c.cooked
    assert answer(c.recover()).success
    until(lambda: 'R2' in c.cooked)


def test_pour_is_remembered_when_sent(cell):
    c = cell
    c.m._poured = False
    c.m._dispatch = lambda *a, **k: ('', {})
    gh = Handle(types.SimpleNamespace(job=RICE, task_id='R', arm_id='cook_cell'))
    c.m._named_motion(gh, B, 'MOTION_WOK_STANDBY', 1., 'prep', {}, lambda: '', (0, 1, 1))
    assert c.m._poured is False
    c.m._named_motion(gh, B, cook_order.POUR, 1., 'pour', {}, lambda: '', (0, 1, 1))
    assert c.m._poured is True


def test_need_person_moves_nothing_and_keeps_reason(cell):
    c = cell
    c.fail(a=plan(need_person='튀김 바구니를 들고 있음', holding='basket'), b=plan(['wok', 'base']))
    assert answer(c.recover()).reason == 'NEED_PERSON 튀김 바구니를 들고 있음'
    assert not c.arms.moves() and c.m._order.paused


@pytest.mark.parametrize('bad', [(A, 'turner'), (B, 'wok')])
def test_one_arm_failure_stops_everything(cell, bad):
    c = cell
    c.fail(**full())
    c.arms.sec = {'turner': .15}
    c.arms.fail[bad] = 'SERVO_ERROR'
    assert answer(c.recover()).reason == 'SERVO_ERROR' and c.m._order.paused
    n = len(c.arms.moves())
    assert set(c.arms.moves()) <= {(A, 'turner'), (B, 'wok')}
    c.order('R2')
    time.sleep(.2)
    assert len(c.arms.moves()) == n and 'R2' not in c.cooked


# ---- 약속 5: 먼저 답하기 ----

def test_answers_recovering_then_goes_on(cell):
    c = cell
    c.fail(**full())
    c.m._poured = False
    c.arms.sec = {'turner': .4}
    first = c.recover(duration=.1)
    assert answer(first).reason.startswith('RECOVERING') and first.ends == ['abort']
    first.is_cancel_requested = True                 # 이미 답한 목표의 취소는 복귀를 끊지 않음
    assert c.send(A, 'MOTION_HOME', 'X').accepted == REJECT
    again = c.recover(duration=.1)
    assert answer(again).reason.startswith('RECOVERING')
    last = c.recover()
    assert answer(last).success and c.arms.moves()[-1] == (B, 'base')
    assert len(first.ends) == len(again.ends) == len(last.ends) == 1      # 한 요청에 한 번만 답함


def test_cancel_before_answer_stops_recovery(cell):
    c = cell
    c.fail(**full())
    c.arms.sec = {'turner': 2.}
    gh = c.recover()
    until(lambda: c.arms.moves())
    gh.is_cancel_requested = True
    assert (answer(gh).reason, gh.ends) == ('CANCELED', ['canceled'])
    until(lambda: not c.m._busy)
    assert set(c.arms.moves()) <= {(A, 'turner'), (B, 'wok')} and c.m._order.paused


@pytest.mark.parametrize('how', ['E_STOP', 'FMS_LOST', 'SHUTDOWN'])
def test_hard_stop_ends_detached_recovery(cell, how):
    c = cell
    c.fail(**full())
    c.arms.sec = {'turner': 5.}
    answer(c.recover(duration=.05))
    if how == 'SHUTDOWN':
        c.m.begin_shutdown('SIGINT')
    else:
        c.estop = how
    until(lambda: not c.m._busy, 1.)
    assert {p for _, p in c.arms.moves()} <= {'turner', 'wok'} and c.m._order.paused
    assert how != 'SHUTDOWN' or c.m.shutdown_ready()


# ---- 약속 9~11: 조리와 겹침 ----

@pytest.mark.parametrize('job', [RICE, FRY])
@pytest.mark.parametrize('arm', [A, B])
def test_recover_rejected_while_cooking_even_on_unused_arm(cell, job, arm):
    c = cell
    c.order('C1', job)
    until(lambda: c.cooked)
    waiting = c.order('C2')
    assert c.recover(arm).accepted == REJECT and not waiting.ends


def test_order_during_recovery_is_queued(cell):
    c = cell
    c.arms.plans = {A: plan(['base']), B: plan(rest=True)}
    c.arms.sec = {'base': .2}
    gh = c.recover()
    assert c.order('F1', FRY).accepted == ACCEPT and c.m._order.waiting()
    time.sleep(.05)
    assert not c.cooked
    assert answer(gh).success
    until(lambda: c.cooked == ['F1'])


def test_queue_waits_for_second_arm_then_goes(cell):
    """약속 11: A 뒤에 올 B 를 기다림. B 도 계획을 다시 읽고, 이미 대기 자세면 움직이지 않고 OK. 조리 중이면 거절."""
    c = cell
    c.fail(**full())
    c.m._poured = False
    c.order('R2')
    c.m._accept_sec = 5.
    assert answer(c.recover(A)).success
    time.sleep(.1)
    c.m._accept_sec = .15
    assert 'R2' not in c.cooked and not c.m._busy       # B 를 기다리는 동안 조리를 시작하지 않음
    n, asked = len(c.arms.moves()), c.arms.asked
    assert answer(c.recover(B)).success and len(c.arms.moves()) == n and c.arms.asked > asked
    until(lambda: 'R2' in c.cooked, 1.)
    assert c.recover(B).accepted == REJECT and c.recover(A).accepted == REJECT


def test_second_arm_is_checked_again(cell):
    """A 뒤에 온 B 라도 사람이 필요하면 그대로 답하고 큐를 멈춤."""
    c = cell
    c.fail(b=plan(['base']))
    c.order('R2')
    assert answer(c.recover(A)).success
    c.arms.plans[B] = plan(need_person='웍을 확인')
    assert answer(c.recover(B)).reason == 'NEED_PERSON 웍을 확인'
    time.sleep(.1)
    assert c.m._order.paused and 'R2' not in c.cooked


def test_all_after_lone_arm_still_waits_for_b(cell):
    """A 만 누른 직후 ALL 을 눌러도(A 가 두 번) B 를 기다림."""
    c = cell
    c.m._accept_sec = 5.
    c.fail(b=plan(['base']))
    c.order('R2')
    assert answer(c.recover(A)).success and answer(c.recover(A)).success
    time.sleep(.1)
    assert 'R2' not in c.cooked
    c.m._accept_sec = .15
    assert answer(c.recover(B)).success
    until(lambda: 'R2' in c.cooked, 1.)


def test_lone_b_success_is_not_reused_by_all(cell):
    """Codex 4차: B 단독 성공 직후 ALL. 앞 B 의 기록으로 A 뒤에 큐를 풀지 않고, ALL 의 B 를 기다림."""
    c = cell
    c.fail(b=plan(['base']))
    c.order('R2')
    c.m._accept_sec = 5.
    assert answer(c.recover(B)).success and answer(c.recover(A)).success
    time.sleep(.1)
    assert 'R2' not in c.cooked
    c.m._accept_sec = .15
    b = c.recover(B)
    assert b.accepted == ACCEPT and answer(b).success
    until(lambda: 'R2' in c.cooked, 1.)


def test_hold_counts_from_the_answer(cell):
    """자동 복귀에 붙은 A 의 실행 콜백이 늦어도, 답한 뒤부터 B 를 기다림."""
    c = cell
    c.m._accept_sec = .3
    joined, run = [], c.m._recover_all

    def late(rec):
        reason = run(rec)
        if not joined and not rec.manual:
            joined.append(types.SimpleNamespace(task_id='RECOVER-a', arm_id=A, job='RECOVER', duration=30.,
                                                params_json='{}'))
            assert c.m._on_goal(joined[0]) == ACCEPT
        return reason
    c.m._recover_all = late
    c.fail(b=plan(['base'], rest=True, auto=True))
    c.order('R2')
    until(lambda: c.m._recovery and c.m._recovery.done.is_set())
    time.sleep(.2)
    assert 'R2' not in c.cooked
    assert c.m._execute(Handle(joined[0])).success
    time.sleep(.2)                                      # 끝난 때부터면 이미 지났을 시간
    assert 'R2' not in c.cooked
    b = c.recover(B)
    assert b.accepted == ACCEPT and answer(b).success
    until(lambda: 'R2' in c.cooked)


def test_lone_arm_recover_releases_queue_later(cell):
    """B 가 오지 않으면 accept_timeout_sec 뒤 큐를 이어 감. 그 뒤 B 는 조리 중이면 거절, 아니면 새로 확인."""
    c = cell
    c.m._accept_sec = .15
    c.fail(**full())
    c.m._poured = False
    c.order('R2')
    t = time.monotonic()
    assert answer(c.recover(A)).success
    until(lambda: 'R2' in c.cooked)
    assert time.monotonic() - t >= .15
    assert c.recover(B).accepted == REJECT
    c.cook_end['R2'] = 'OK'
    until(lambda: not c.m._busy)
    c.arms.log.clear()
    c.arms.plans[B] = plan(['base'])
    assert answer(c.recover(B)).success and c.arms.moves() == [(B, 'base')]


def test_order_that_arrives_while_waiting_for_second_arm(cell):
    c = cell
    c.arms.plans = {A: plan(['base']), B: plan(rest=True)}
    assert answer(c.recover(A)).success
    assert c.order('R1').accepted == ACCEPT
    time.sleep(.05)
    assert not c.cooked
    assert answer(c.recover(B)).success
    until(lambda: c.cooked == ['R1'])


def test_early_answer_does_not_hold_queue(cell):
    """'RECOVERING' 으로만 답한 복귀는 뒤따라올 B 가 없으므로 끝나면 바로 큐를 이어 감."""
    c = cell
    c.m._accept_sec = 5.
    c.fail(**full())
    c.m._poured = False
    c.arms.sec = {'turner': .2}
    c.order('R2')
    assert answer(c.recover(A, duration=.05)).reason.startswith('RECOVERING')
    until(lambda: 'R2' in c.cooked)
    assert c.recover(A).accepted == REJECT


# ---- Codex 2차 검증 ----

def test_notice_survives_other_arm_failure(cell):
    """2: 접시 안내 뒤 웍 팔이 실패해도, 사람이 다시 누르기 전에는 큐를 풀지 않음."""
    c = cell
    c.fail(a=plan(['base'], notice='음식 접시'), b=plan(['base'], rest=True))
    c.order('R2')
    c.arms.fail[B, 'base'] = 'SERVO_ERROR'
    reason = answer(c.recover()).reason
    assert reason.startswith('SERVO_ERROR') and '음식 접시' in reason
    c.arms.fail.clear()
    c.arms.plans[B] = plan(rest=True)
    time.sleep(.2)                                  # 자동 확인이 여러 번 돎
    assert 'R2' not in c.cooked and c.m._clear_first
    assert answer(c.recover()).success and not c.m._clear_first


@pytest.mark.parametrize('b, want', [(plan(['base'], rest=True, auto=True), [(B, 'base')]),
                                     (plan(['wok', 'base'], auto=True), [(B, 'wok'), (B, 'base')])])
def test_manual_joining_auto_check_goes_to_base(cell, b, want):
    """3: 자동 확인이 끝나는 순간 사람이 누르면 웍 팔 base 까지 함."""
    c = cell
    run, joined = c.m._recover_all, []

    def late(rec):
        reason = run(rec)
        if not joined and not rec.manual:
            joined.append(c.recover())
        return reason
    c.m._recover_all = late
    c.fail(b=b)
    until(lambda: joined)
    assert answer(joined[0]).success and c.arms.moves() == want


@pytest.mark.parametrize('how', ['E_STOP', 'FMS_LOST', 'SHUTDOWN'])
def test_stop_after_last_check_keeps_queue(cell, how):
    """4: 마지막 확인 직후 정지가 오면 답도 정지이고 큐도 멈춘 채."""
    c = cell
    c.fail(**full())
    c.m._poured = False
    run = c.m._recover_all

    def late(rec):
        reason = run(rec)
        if reason == 'OK':
            if how == 'SHUTDOWN':
                c.m.stopping.set()
            else:
                c.estop = how
        return reason
    c.m._recover_all = late
    assert answer(c.recover()).reason == how
    assert c.m._order.paused and c.m._recovery is None


@pytest.mark.parametrize('how', ['E_STOP', 'FMS_LOST', 'SHUTDOWN'])
def test_waiting_order_ends_as_not_started(cell, how):
    """5: 시작하지 않은 조리는 멈춘 사유와 상관없이 NOT_STARTED(관제가 받는 곳 칸을 돌려줌). 사유는 로그에."""
    c = cell
    c.order('R1')
    until(lambda: c.cooked)
    fry = c.order('F2', FRY)
    if how == 'SHUTDOWN':
        c.m.begin_shutdown('SIGINT')
    else:
        c.estop = how
    got = answer(fry)
    assert (got.success, got.reason, fry.ends) == (False, 'NOT_STARTED', ['abort'])
    assert any(FRY in t and how in t for t in c.logs)


@pytest.mark.parametrize('what', ['bad_plan', 'offline'])
def test_failure_before_moving_keeps_queue(cell, what):
    """6: 계획을 못 읽거나 팔이 끊겨 움직이기 전에 실패해도 큐를 풀지 않음(멈춘 적 없던 때도)."""
    c = cell
    good = c.arms.plans
    if what == 'bad_plan':
        c.arms.plans = {A: {'holding': None}, B: plan(rest=True)}
    c.arms.offline = what == 'offline'
    assert answer(c.recover()).reason.startswith('RECOVER_PLAN_BAD' if what == 'bad_plan' else 'ARM_OFFLINE')
    c.order('R1')
    time.sleep(.15)
    assert c.m._order.paused and not c.cooked
    c.arms.plans, c.arms.offline = good, False
    until(lambda: c.cooked == ['R1'])


@pytest.mark.parametrize('bad', [None, [{'name': 'x', B: 'base'}]])
def test_bad_recover_config_ends_orders_as_not_started(cell, tmp_path, bad):
    """D: recover 설정이 없거나 틀리면 오류를 남기고, 조리는 받아서 NOT_STARTED. 다른 작업은 그대로."""
    m = cell.m
    path = tmp_path / 'c.yaml'
    path.write_text(yaml.safe_dump({'recover': bad} if bad else {}), encoding='utf-8')
    m._recover_steps = m._load_recover(str(path))
    assert m._recover_steps is None and any('recover' in t for t in cell.logs)
    for i in range(4):
        got = [cell.order(f'R{i}'), cell.order(f'F{i}', FRY)]
        assert [g.accepted for g in got] == [ACCEPT] * 2
        assert [answer(g).reason for g in got] == ['NOT_STARTED'] * 2
    until(lambda: not m._busy and m._order.idle())
    assert not m._order.paused and not cell.cooked and 'CELL_HOME' in m._motions


@pytest.mark.parametrize('busy', [False, True])
def test_bad_recover_config_never_moves_an_arm(cell, tmp_path, busy):
    """Codex 4차: 설정이 틀리면 두 팔 RECOVER 를 하위로 보내지 않고 이유로 답하며, 함께 온 주문도 NOT_STARTED."""
    m = cell.m
    path = tmp_path / 'c.yaml'
    path.write_text('{}', encoding='utf-8')
    m._recover_steps, sent = m._load_recover(str(path)), []
    m._dispatch = lambda *a, **k: sent.append(a) or ('ARM_FAIL', {})
    m._run_goal = types.MethodType(mc.ArmMasterController._run_goal, m)
    if busy:
        m._busy[A] = 'other'            # 팔을 쓰는 다른 작업의 표시는 지우지 않음
    goals = [types.SimpleNamespace(task_id=a, arm_id=a, job='RECOVER', duration=30., params_json='{}') for a in (A, B)]
    assert [m._on_goal(g) for g in goals] == [ACCEPT] * 2
    if not busy:
        assert answer(cell.order('F1', FRY)).reason == 'NOT_STARTED'
    for g in goals:
        got = m._execute(Handle(g))
        assert not got.success and got.reason.startswith('RECOVER_CONFIG')
    assert not sent and not m._pending and m._busy == ({A: 'other'} if busy else {})


def _future(value):
    return types.SimpleNamespace(done=lambda: value is not None, result=lambda: value, add_done_callback=lambda f: None)


@pytest.mark.parametrize('first, reason', [('reject', 'NOT_STARTED'), ('silent', 'ARM_OFFLINE'), ('raise', 'ARM_OFFLINE'),
                                           ('moved_then_reject', 'REJECTED')])
def test_first_motion_refused_by_driver(cell, first, reason):
    """Codex 4차: 첫 동작을 구동부가 확실히 거절하면 NOT_STARTED. 보냈는지 불확실하거나 앞 동작이 있었으면 실제 사유."""
    c = cell
    m = c.m
    m._run_goal = types.MethodType(mc.ArmMasterController._run_goal, m)
    del m._dispatch
    m._fms_warned, m._server_wait, m._accept_sec, m._result_sec, sent = True, .2, .2, 1., []

    def send(goal, feedback_callback=None):
        ready = goal.job == mc.joint_motion.READY_JOB
        if not ready:
            sent.append(goal.job)
            if first == 'raise':
                raise RuntimeError('link')
            if first == 'silent':
                return _future(None)
            if first == 'reject' or len(sent) > 1:
                return _future(types.SimpleNamespace(accepted=False))
        done = types.SimpleNamespace(status=4, result=types.SimpleNamespace(
            success=True, reason=mc.joint_motion.READY_OK if ready else 'OK'))
        return _future(types.SimpleNamespace(accepted=True, get_result_async=lambda: _future(done),
                                             cancel_goal_async=lambda: None))
    m._arms = {a: types.SimpleNamespace(wait_for_server=lambda timeout_sec: True, server_is_ready=lambda: True,
                                        send_goal_async=send) for a in (A, B)}
    m._auto_allowed = lambda rec: mc.WAIT_RECOVER       # 여기서는 조리의 답만 봄
    gh = c.send('cook_cell', RICE if first == 'moved_then_reject' else FRY, 'R1', params='{"fry_time": 0.1}')
    assert answer(gh).reason == reason and sent
    assert not m._order._moved


def test_no_ros_call_while_locked(cell):
    """8: 함께 붙은 목표 하나가 만료돼도 남은 목표가 복귀를 이어 하고, 잠금을 쥔 채 목표를 끝내지 않음."""
    c = cell
    goals = [types.SimpleNamespace(task_id=a, arm_id=a, job='RECOVER', duration=30., params_json='{}')
             for a in (A, B)]
    assert [c.m._on_goal(g) for g in goals] == [ACCEPT, ACCEPT]
    c.m._pending[id(goals[0])] = (goals[0], 0.)
    c.m._expire_pending()
    gh, held = Handle(goals[1]), []
    gh.abort = lambda: held.append(c.m._busy_lock.locked())
    c.arms.offline = True
    assert c.m._execute(gh).reason == 'ARM_OFFLINE' and held == [False]


@pytest.mark.parametrize('stuck', ['plan', 'move'])
def test_always_answers_within_duration(cell, stuck):
    """구동부가 답하지 않아도 goal.duration 이 되면 한 번 답함(관제가 같은 task_id 를 다시 쓰기 전)."""
    c = cell
    c.fail(**full())
    if stuck == 'move':
        c.arms.sec = {'turner': 3.}
    else:
        c.m._recover_plans = lambda rec: time.sleep(1.) or ('ARM_TIMEOUT', {})
    t = time.monotonic()
    gh = c.recover(duration=.3)
    assert answer(gh).reason.startswith('RECOVERING')
    assert .3 <= time.monotonic() - t < .4 and len(gh.ends) == 1


def test_recover_in_gap_between_two_orders(cell):
    """앞 조리가 끝나고 큐의 다음 조리가 시작되기 전에 복귀가 들어와도 겹쳐 움직이지 않음."""
    c = cell
    real, overlap, taken = c.arms.move, [], 0

    def move(*a):
        if c.m._order.cooking():
            overlap.append(a[0])
        return real(*a)
    c.arms.move = move
    for i in range(20):
        a, b = f'R{i}', f'F{i}'
        c.m._accept_sec = .05
        c.arms.plans = {A: plan(['base']), B: plan(rest=True)}
        one = c.order(a)
        until(lambda: a in c.cooked)
        two = c.order(b, FRY)
        c.cook_end[a] = 'OK'
        rec = None
        while b not in c.cooked:
            rec = c.recover(B)
            if rec.accepted == ACCEPT:
                taken += 1
                assert answer(rec).success
                break
        until(lambda: b in c.cooked)
        c.cook_end[b] = 'OK'
        answer(one)
        answer(two)
    print('틈에 들어온 복귀', taken)
    assert taken and not overlap


def test_gap_is_closed_by_lock(cell):
    """틈을 정확히 만들어 봄: 복귀가 팔을 잡으면 다음 조리는 복귀가 끝난 뒤 시작."""
    c = cell
    c.arms.plans = {A: plan(['base']), B: plan(rest=True)}
    c.arms.sec, c.m._accept_sec = {'base': .15}, .5
    m, goal = c.m, types.SimpleNamespace(task_id='F', arm_id='cook_cell', job=FRY, duration=0., params_json='{}')
    m._order.now = 'rice'                            # 앞 볶음밥이 도는 중
    assert m._on_goal(goal) == ACCEPT and m._order.waiting() == [id(goal)]
    m._order.now = None                              # 끝났고, 튀김은 아직 시작 전
    gh = c.recover(B)
    assert gh.accepted == ACCEPT
    fry = Handle(goal)
    threading.Thread(target=lambda: m._execute(fry), daemon=True).start()
    until(lambda: c.arms.moves())
    assert not c.cooked
    assert answer(gh).success
    until(lambda: c.cooked == ['F'])


def test_recovery_that_never_started_frees_arms(cell):
    c = cell
    goal = types.SimpleNamespace(task_id='RECOVER-a', arm_id=A, job='RECOVER', duration=30., params_json='{}')
    assert c.m._on_goal(goal) == ACCEPT and c.m._busy
    c.m._pending[id(goal)] = (goal, 0.)
    c.m._expire_pending()
    assert not c.m._busy and c.m._recovery is None and not c.m._recover_goals
    assert answer(c.recover()).success


def test_plan_reply_passes_real_dispatch():
    """구동부의 'PLAN {...}' 답이 실제 action_wait 를 지나 계획으로 읽힘."""
    import logging

    from action_msgs.msg import GoalStatus
    from frybot_interfaces.action import ArmJob
    from rclpy.task import Future

    def done(value):
        f = Future()
        f.set_result(value)
        return f
    reply = types.SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED, result=ArmJob.Result(
        success=True, reason='PLAN ' + json.dumps(plan(['base'], notice='접시'))))
    handle = types.SimpleNamespace(accepted=True, get_result_async=lambda: done(reply))
    client = types.SimpleNamespace(wait_for_server=lambda timeout_sec: True, server_is_ready=lambda: True,
                                   send_goal_async=lambda g, feedback_callback=None: done(handle))
    reason, got = mc.action_wait.dispatch(
        {A: mc._ArmClient(client, None)}, {A: (ArmJob.Goal(job='RECOVER_PLAN'), None)}, lambda: '', logging.getLogger(),
        server_wait=1., accept_sec=1., result_sec=1.)
    assert reason == '' and cook_order.read_plan(got[A].reason)['notice'] == '접시'


@pytest.mark.parametrize('text', ['OK', 'PLAN []', 'PLAN {x', 'PLAN {"parts": []}'])
def test_bad_plan_text(text):
    with pytest.raises(ValueError):
        cook_order.read_plan(text)


# ---- 정지 네 종류 × 네 시점 (Codex 3차 검증) ----

STOPS = ['CANCELED', 'E_STOP', 'FMS_LOST', 'SHUTDOWN']


def stop_now(c, how, *handles):
    """정지를 건다. 취소는 그 시점에 살아 있는 목표에 보낸다."""
    if how == 'CANCELED':
        for gh in handles:
            gh.is_cancel_requested = True
    elif how == 'SHUTDOWN':
        c.m.begin_shutdown('SIGINT')
    else:
        c.estop = how
        if how == 'E_STOP':
            c.m._on_beat([A])


@pytest.mark.parametrize('how', STOPS)
@pytest.mark.parametrize('when', ['before_answer', 'after_answer', 'waiting_b', 'before_start'])
def test_stop_table(cell, how, when):
    """어느 시점에 어떤 정지가 와도: 시작하지 않은 조리는 NOT_STARTED, 답과 큐가 맞고, 정지 뒤 새로 움직이지 않음."""
    c = cell
    m = c.m
    m._accept_sec = 5.
    m._run_goal = types.MethodType(mc.ArmMasterController._run_goal, m)      # 실제 시작 경로
    m._fms_warned = True
    c.arms.plans = {A: plan(['base']), B: plan(rest=True)}
    goal = types.SimpleNamespace(task_id='RECOVER-a', arm_id=A, job='RECOVER', duration=30., params_json='{}')
    assert m._on_goal(goal) == ACCEPT
    wait = m._wait_turn

    def turn(gh):                           # 차례가 돼 시작하기로 한 직후, 팔에 보내기 전
        reason = wait(gh)
        if when == 'before_start':
            assert reason == ''
            stop_now(c, how, gh)
        return reason
    m._wait_turn = turn
    a, fry = Handle(goal), c.order('F1', FRY)
    if when == 'before_answer':             # 복귀는 성공으로 끝났고 관제에 답하기 직전
        end = m._end_recovery

        def ended(rec, reason):
            assert reason == 'OK'
            end(rec, reason)
            if how == 'CANCELED':
                a.is_cancel_requested = fry.is_cancel_requested = True
            elif how == 'SHUTDOWN':
                m.stopping.set()
            else:
                c.estop = how
        m._end_recovery = ended
        assert m._execute(a).reason == how
        assert m._order.paused and m._recovery is None
    else:
        assert m._execute(a).success and m._recovery.hold and not m._order.paused
        if when == 'waiting_b':
            time.sleep(.05)
        if when == 'before_start':
            with m._busy_lock:
                m._recovery.hold = 0.       # B 가 오지 않고 기다림이 끝남
        else:
            stop_now(c, how, a, fry)        # 이미 답한 A 의 취소는 아무 일도 하지 않아야 함
    got = answer(fry)
    assert (got.success, got.reason, len(fry.ends)) == (False, 'NOT_STARTED', 1)
    if how != 'CANCELED':
        until(lambda: m._order.paused and m._recovery is None)      # 붙잡던 큐가 멈춘 큐로 돌아감
        assert c.order('F3', FRY).accepted == REJECT
    until(lambda: not m._busy)
    time.sleep(.05)
    assert m._order.idle() and not c.cooked and c.arms.moves() == [(A, 'base')]
    assert not m._order._moved


@pytest.mark.parametrize('how', STOPS)
def test_stop_between_two_arm_requests(cell, how):
    """B 를 받은 직후 정지가 오면 B 의 답도 그 정지(Codex: 정지인데 OK)."""
    c = cell
    c.arms.plans = {A: plan(['base']), B: plan(rest=True)}
    assert answer(c.recover(A)).success
    c.order('F1', FRY)
    goal = types.SimpleNamespace(task_id='RECOVER-b', arm_id=B, job='RECOVER', duration=30., params_json='{}')
    assert c.m._on_goal(goal) == ACCEPT
    b = Handle(goal)
    stop_now(c, how, b)
    assert c.m._execute(b).reason == how
    until(lambda: not c.m._busy)
    assert not c.cooked or how == 'CANCELED'


def test_recover_waits_for_slow_stop_of_last_job(cell):
    """정지 확인이 취소 대기보다 길어 구동부가 아직 거절해도, 끝나면 이어서 복귀함. 정지는 바로 따름."""
    c = cell
    c.m._ready_sec = 1.
    c.arms.plans[A] = plan(['base'])
    c.arms.busy_until = time.monotonic() + .3
    assert answer(c.recover(A)).success and c.arms.moves() == [(A, 'base')]
    c.arms.busy_until = time.monotonic() + 9.
    c.arms.plans[A] = plan(['base'])
    gh = c.recover(A)
    time.sleep(.1)
    c.estop = 'E_STOP'
    assert answer(gh).reason == 'E_STOP'
    c.estop = ''
    assert answer(c.recover(A)).reason == 'REJECTED'        # 끝내 안 풀리면 그대로 실패, 움직이지 않음
    assert len(c.arms.moves()) == 1


def test_moved_cook_keeps_its_reason(cell):
    """팔에 보낸 뒤 멈춘 조리는 실제 사유 그대로(관제가 받는 곳 칸을 돌려주지 않음)."""
    c = cell
    gh = c.order('F1', FRY)
    until(lambda: c.cooked)
    c.estop = 'E_STOP'
    assert answer(gh).reason == 'E_STOP'


# ---- 사용자 확정 순서: 함께 기다리면 볶음밥 먼저, 같은 메뉴는 온 순서 ----

def test_rice_before_fry_when_both_wait(cell):
    """시작한 튀김은 끊지 않고, 그 뒤 큐에 볶음밥과 튀김이 함께 있으면 볶음밥부터."""
    c = cell
    first = c.order('F1', FRY)
    until(lambda: 'F1' in c.cooked)
    for task, job in [('F2', FRY), ('F3', FRY), ('R1', RICE), ('R2', RICE)]:
        assert c.order(task, job).accepted == ACCEPT
    time.sleep(.05)
    assert c.cooked == ['F1'] and first.result is None
    want = ['F1', 'R1', 'R2', 'F2', 'F3']
    for i, task in enumerate(want):
        until(lambda: len(c.cooked) > i)
        assert c.cooked[i] == task
        c.cook_end[task] = 'OK'


def test_rice_first_after_recovery(cell):
    """멈춘 큐를 이어 갈 때도 같은 순서."""
    c = cell
    c.fail(a=plan(['base']))
    c.order('F1', FRY)
    c.order('R2')
    assert answer(c.recover(A)).success
    until(lambda: c.cooked[1:])
    assert c.cooked[1] == 'R2'


def test_fry_is_not_starved_by_endless_rice():
    """볶음밥이 끝없이 들어와도 기다리던 튀김은 모두 다음 볶음밥 하나 안(주걱 잡기 전)에서 온 순서로 조리됨."""
    order = cook_order.CookOrder(lambda: 0.)
    order.add('R0', RICE)
    order.begin('R0')                   # 이미 주걱을 잡은 볶음밥
    order.add('F1', FRY)
    order.add('F2', FRY)
    for i in range(1, 6):
        order.add(f'R{i}', RICE)
        order.end(f'R{i - 1}', True)
        assert [k for k in order.waiting() if order.ready(k)] == [f'R{i}']
        order.begin(f'R{i}')
        got = []
        while fry := order.give_fry():
            got.append(fry)
            order.end(fry, True)
        assert got == (['F1', 'F2'] if i == 1 else [])


# ---- 튀김 앞의 접시 준비(MOTION_READY_FRY_PLATE) ----

READY_PLATE, COOK_FRY = 'MOTION_READY_FRY_PLATE', 'MOTION_COOK_FRIED_CHICKEN'


def drive(c, sec, end):
    """실제 _run_named·_dispatch 로 돌리고 구동부만 흉내 냄. sec: 동작 → 걸리는 시간, end: 동작 → 결과 사유."""
    m = c.m
    m._run_goal = types.MethodType(mc.ArmMasterController._run_goal, m)
    del m._dispatch
    m._fms_warned, m._server_wait, m._accept_sec, m._result_sec, sent = True, .2, .2, 5., []

    def send(goal, feedback_callback=None):
        ready, born, stop = goal.job == mc.joint_motion.READY_JOB, time.monotonic(), []
        if not ready:
            sent.append((goal.job, born, goal.task_id))
        why = mc.joint_motion.READY_OK if ready else end.get(goal.job, 'OK')

        def result():
            return types.SimpleNamespace(status=5 if stop else 4 if why.startswith('OK') else 6,
                                         result=types.SimpleNamespace(success=why.startswith('OK') and not stop,
                                                                      reason='CANCELED' if stop else why))
        got = types.SimpleNamespace(done=lambda: bool(stop) or time.monotonic() >= born + sec.get(goal.job, 0.),
                                    result=result, add_done_callback=lambda f: None)
        return _future(types.SimpleNamespace(accepted=True, get_result_async=lambda: got,
                                             cancel_goal_async=lambda: stop.append(1)))
    m._arms = {a: types.SimpleNamespace(wait_for_server=lambda timeout_sec: True, server_is_ready=lambda: True,
                                        send_goal_async=send) for a in (A, B)}
    m._auto_allowed = lambda rec: mc.WAIT_RECOVER
    m._cell_feedback = lambda *a: None
    return sent


@pytest.mark.parametrize('prep, gap', [(.2, .5), (.7, .7)])
def test_fry_wait_counts_plate_ready_time(cell, prep, gap):
    """접시 준비 시간도 튀겨진 시간: 준비 시작부터 fry_time(0.5초) 뒤 바구니를 잡음. 준비가 더 길면 바로."""
    sent = drive(cell, {READY_PLATE: prep}, {})
    gh = cell.send('cook_cell', FRY, 'F1', params='{"fry_time": 0.5}')
    assert answer(gh).success
    assert [j for j, *_ in sent] == [READY_PLATE, COOK_FRY, 'MOTION_CELL_RETURN']
    assert {t for *_, t in sent} == {'F1'}      # aa85 는 task_id 가 같아야 접시를 다시 확인하지 않음
    assert gap - .02 <= sent[1][1] - sent[0][1] < gap + .25


def test_fry_wait_is_not_subtracted_twice(cell):
    """큐에서 0.3초 튀겨진 뒤 시작: 받은 때부터 fry_time(1초) 뒤에 바구니를 잡음(두 번 빼면 더 이름)."""
    c = cell
    sent = drive(c, {READY_PLATE: .2}, {})
    c.m._busy[A] = 'other'              # 팔을 쓰는 다른 작업이 끝나기를 큐에서 기다림
    c.m._order.now = 'x'
    t = time.monotonic()
    gh = c.send('cook_cell', FRY, 'F1', params='{"fry_time": 1.0}')
    time.sleep(.3)
    with c.m._busy_lock:
        c.m._order.now = None
        del c.m._busy[A]
    assert answer(gh).success
    assert .98 <= next(at for j, at, _ in sent if j == COOK_FRY) - t < 1.25


def test_fry_without_control_time_keeps_default(cell):
    """단독 시험(fry_time 없음): 기본 대기 600초 그대로(튀겨진 시간을 빼지 않음)."""
    c = cell
    drive(c, {}, {})
    waits = []
    c.m._named_wait = lambda sec, stop: waits.append(sec) or 'OK'
    assert answer(c.order('F1', FRY)).success and waits == [600.0]


@pytest.mark.parametrize('inserted', [False, True])
@pytest.mark.parametrize('how', ['fail', 'cancel', 'cancel_in_wait', 'E_STOP', 'FMS_LOST', 'SHUTDOWN'])
def test_plate_ready_stops(cell, inserted, how):
    """준비·대기 중 취소·정지: 접시가 인계 자리에 간 적 없어 NOT_STARTED. 실패는 실제 사유. 큐는 똑같이 멈춤."""
    c = cell
    m = c.m
    sent = drive(c, {READY_PLATE: 9. if how == 'cancel' else .05, 'MOTION_WOK_TOSS_SOLO_TWICE': .05,
                     'MOTION_PICK_PLATE': .2}, {READY_PLATE: 'PLATE_NOT_FOUND'} if how == 'fail' else {})
    if inserted:
        rice = c.order('R1')
        until(lambda: sent)
    gh = c.send('cook_cell', FRY, 'F1', params='{"fry_time": 9.0}')
    until(lambda: any(j == READY_PLATE for j, *_ in sent))
    if how != 'fail':
        time.sleep(.2)
        stop_now(c, 'CANCELED' if how.startswith('cancel') else how, gh)
    assert answer(gh).reason == ('PLATE_NOT_FOUND' if how == 'fail' else 'NOT_STARTED')
    if inserted:
        until(lambda: rice.result)
        assert rice.result.reason == (how if how in STOPS else 'FRY_FAILED')
        assert m._poured is False       # 볶음밥은 아직 붓지 않음: 든 접시를 되돌려도 됨
    jobs = [j for j, *_ in sent]
    assert COOK_FRY not in jobs and 'MOTION_PICK_TURNER' not in jobs
    assert m._order.paused and not m._order._moved


@pytest.mark.parametrize('inserted', [False, True])
def test_stop_after_plate_may_be_out_keeps_reason(cell, inserted):
    """MOTION_COOK_FRIED_CHICKEN 이 나간 뒤 취소되면 접시가 인계 자리에 있을 수 있어 실제 사유 그대로(칸 유지)."""
    c = cell
    sent = drive(c, {COOK_FRY: 9., 'MOTION_WOK_TOSS_SOLO_TWICE': .05, 'MOTION_PICK_PLATE': .2}, {})
    if inserted:
        c.order('R1')
        until(lambda: sent)
    gh = c.send('cook_cell', FRY, 'F1', params='{"fry_time": 0.1}')
    until(lambda: any(j == COOK_FRY for j, *_ in sent))
    gh.is_cancel_requested = True
    assert answer(gh).reason == 'CANCELED' and c.m._order.paused


def test_canceled_plate_ready_still_needs_recovery(cell):
    """관제에는 NOT_STARTED 여도 큐는 멈춰 있고, aa85 가 든 접시를 되돌린 뒤에야 다음 조리를 시작함."""
    c = cell
    sent, dispatch = drive(c, {READY_PLATE: 9.}, {}), c.arms
    first = c.send('cook_cell', FRY, 'F1', params='{"fry_time": 9.0}')
    until(lambda: sent)
    c.arms.plans[A] = plan(['plate', 'base'], holding='plate', stage='plate_carry')
    c.m._dispatch = dispatch            # 이 뒤는 복귀 대역
    first.is_cancel_requested = True
    assert answer(first).reason == 'NOT_STARTED' and c.m._order.paused
    c.m._run_goal = c.cook
    c.order('R1')
    time.sleep(.2)
    assert not c.cooked
    assert answer(c.recover(A)).success and c.arms.moves() == [(A, 'plate'), (A, 'base')]
    until(lambda: 'R1' in c.cooked)


@pytest.mark.parametrize('mark', [None, {FRY: 'MOTION_TYPO'}, {FRY: 'MOTION_PICK_PLATE'}])
def test_missing_handoff_mark_is_safe(cell, tmp_path, mark):
    """표시가 없거나 순서에 없는 동작이면 전처럼 움직인 뒤에는 실제 사유(칸을 잘못 돌려주지 않음)."""
    c = cell
    with open(CELL, encoding='utf-8') as f:
        data = dict(yaml.safe_load(f), handoff_from=mark)
    path = tmp_path / 'c.yaml'
    path.write_text(yaml.safe_dump(data), encoding='utf-8')
    c.m._load_recover(str(path))
    assert c.m._handoff_from == {} and any('handoff_from' in t for t in c.logs) == bool(mark)
    sent = drive(c, {READY_PLATE: 9.}, {})
    gh = c.send('cook_cell', FRY, 'F1', params='{"fry_time": 9.0}')
    until(lambda: sent)
    gh.is_cancel_requested = True
    assert answer(gh).reason == 'CANCELED'


@pytest.mark.parametrize('poured', [False, True])
def test_recover_returns_empty_plate_after_ready_failed(cell, poured):
    """빈 접시를 옮기다 멈춤: aa85 계획에 skip 이 없으면, 앞 볶음밥을 부었던 기록과 상관없이 접시를 칸에 되돌림."""
    c = cell
    c.fail(a=plan(['plate', 'base'], holding='plate', stage='plate_carry'))
    c.m._poured = poured
    assert answer(c.recover(A)).success
    assert c.arms.moves() == [(A, 'plate'), (A, 'base')]


# ---- 마스터나 구동부가 켜진 뒤의 첫 조리 ----

def started(c, a=None, b=None):
    """막 켜진 마스터(__init__ 과 같은 처리)."""
    c.arms.plans = {A: a or plan(rest=True), B: b or plan(rest=True)}
    with c.m._busy_lock:
        c.m._check_before_next()


@pytest.mark.parametrize('hold, why', [('basket', '튀김 바구니를 들고 있음'), ('turner', '')])
def test_fresh_master_does_not_cook_with_something_in_hand(cell, hold, why):
    """검토에서 재현: 마스터가 다시 켜졌고 aa85 가 바구니·주걱을 든 채면 첫 조리를 시작하지 않고 사람의 RECOVER 를 기다림."""
    c = cell
    started(c, a=plan([] if why else ['turner', 'base'], holding=hold, need_person=why))
    c.order('R1')
    until(lambda: c.arms.asked)
    time.sleep(.2)
    assert not c.cooked and c.m._order.paused and not c.arms.moves()
    if why:
        assert answer(c.recover(A)).reason == f'NEED_PERSON {why}'
        c.arms.plans[A] = plan(rest=True)       # 사람이 치움
    assert answer(c.recover(A)).success
    until(lambda: 'R1' in c.cooked)


def test_fresh_master_moves_only_after_first_order(cell):
    """켜지기만 해서는 묻지도 움직이지도 않음. 첫 주문이 오면 지금과 같은 조건(auto)으로 스스로 복귀한 뒤 시작."""
    c = cell
    started(c, a=plan(['base'], auto=True, stage='plate_look'))
    time.sleep(.2)
    assert not c.arms.asked and not c.arms.moves()
    c.order('R1')
    until(lambda: 'R1' in c.cooked)
    assert c.arms.moves() == [(A, 'base')]


def real_plan(module, q, cfg):
    """실제 팔 모듈로 만든 계획(다 끝내고 기록이 빈 상태, 관절 q)."""
    jm = mc.joint_motion
    state = dict(holding=None, stage='', task_id='', data={}, angles=list(map(float, q)))
    return dict(jm.recover_plan(state, module), at_rest=jm.at_rest(state, cfg, module))


def test_back_to_back_orders_are_not_blocked_or_asked_again(cell):
    """볶음밥이 이어짐: 끝난 자세(aa85 POSE_1, aab4 WOK_STANDBY)는 실제 모듈로 쉬는 자세이고, 확인은 켜진 뒤 한 번뿐."""
    from frybot_arm.arms.aa85 import aa85_motions as aa85
    from frybot_arm.arms.aab4 import aab4_motions as aab4
    with open(os.path.join(os.path.dirname(CELL), 'cook_arm_poses.yaml'), encoding='utf-8') as f:
        arms = yaml.safe_load(f)['arms']
    c = cell
    a = real_plan(aa85, aa85.POSE_1, dict(base=arms[A]['base'], tolerance_deg=3.0))
    b = real_plan(aab4, aab4.WOK_STANDBY, dict(base=arms[B]['base'], tolerance_deg=3.0))
    assert a['at_rest'] and b['at_rest'] and not a['need_person'] and not b['need_person']
    started(c, a, b)
    orders = [c.order(t, j) for t, j in (('R1', RICE), ('R2', RICE), ('F1', FRY), ('F2', FRY))]
    for i, gh in enumerate(orders):
        until(lambda: len(c.cooked) > i)
        asked = c.arms.asked
        c.cook_end[c.cooked[i]] = 'OK'
        until(lambda: gh.result)
    assert c.cooked == ['R1', 'R2', 'F1', 'F2'] and asked == 2      # 두 팔에 한 번씩
    assert not c.arms.moves() and not c.m._order.paused


def test_restarted_driver_is_checked_before_next_cook(cell):
    """구동부만 다시 켜짐(액션 서버 GID 가 바뀜): 도는 조리는 두고, 다음 조리 전에 다시 확인함."""
    c = cell
    m = c.m
    gid = {A: [1], B: [2]}
    m._drivers = set()
    m.get_publishers_info_by_topic = lambda topic: [
        types.SimpleNamespace(endpoint_gid=[g]) for g in gid[topic.split('/')[1]]]
    until(lambda: m._order.paused)              # 켜진 뒤 처음 봄
    c.order('R1')
    until(lambda: 'R1' in c.cooked)
    asked = c.arms.asked
    c.cook_end['R1'] = 'OK'
    until(lambda: not m._busy)
    time.sleep(.1)
    assert not m._order.paused and c.arms.asked == asked
    c.order('R2')
    until(lambda: 'R2' in c.cooked)
    c.arms.plans[A] = plan(holding='basket', need_person='튀김 바구니를 들고 있음')
    gid[A] = [1, 3]                             # 앞 구동부가 목록에 남아 있어도 앎
    until(lambda: m._order.paused)
    assert 'R2' not in c.cook_end and m._order.cooking()
    c.order('R3')
    c.cook_end['R2'] = 'OK'
    until(lambda: c.arms.asked > asked)
    time.sleep(.1)
    assert c.cooked == ['R1', 'R2']


def test_need_person_text_is_not_cut(cell):
    """사람이 할 일을 덧붙인 긴 이유가 그대로 관제의 답까지 감."""
    why = '튀김 바구니를 들고 있음: ' + '바구니를 왼쪽 튀김기 칸에 놓고, 그리퍼가 빈 것을 확인한 뒤 다시 누르세요. ' * 20
    c = cell
    c.fail(a=plan(holding='basket', need_person=why))
    assert answer(c.recover(A)).reason == f'NEED_PERSON {why}'


@pytest.mark.parametrize('press', [False, True])
def test_auto_recovery_after_manual_recover_at_start(cell, press):
    """검토에서 재현: 켜진 뒤 사람이 RECOVER 를 눌러 성공했으면 첫 확인은 끝난 것. 다음 실패는 새 주문 없이도 스스로 복귀."""
    c = cell
    started(c)
    if press:
        assert answer(c.recover(A)).success and answer(c.recover(B)).success
    asked = c.arms.asked
    gh = c.order('F1', FRY)
    until(lambda: c.cooked)
    assert not press or c.arms.asked == asked       # 이미 확인했으니 다시 묻지 않음
    c.arms.plans[A] = plan(['base'], auto=True, stage='plate_look')
    c.cook_end['F1'] = 'PLATE_NOT_FOUND'
    until(lambda: gh.result)
    until(lambda: not c.m._order.paused)
    assert c.arms.moves() == [(A, 'base')]


def watch(c, gid):
    """구동부 GID 를 흉내 냄."""
    c.m.get_publishers_info_by_topic = lambda topic: [
        types.SimpleNamespace(endpoint_gid=[g]) for g in gid[topic.split('/')[1]]]
    c.m._drivers = {bytes([g]) for v in gid.values() for g in v}


def test_driver_restart_during_recovery_is_checked_again(cell):
    """복귀하는 사이 구동부가 다시 켜졌으면 복귀가 성공해도 다음 조리 전에 다시 확인함."""
    c = cell
    c.m._accept_sec = .05
    started(c, a=plan(['base']))
    gid = {A: [1], B: [2]}
    watch(c, gid)
    c.arms.sec = {'base': .2}
    gh = c.recover(A)
    until(lambda: c.arms.moves())
    gid[A] = [1, 3]
    assert answer(gh).success
    until(lambda: c.m._check_first and c.m._order.paused)
    c.arms.plans[A] = plan(holding='basket', need_person='튀김 바구니를 들고 있음')
    c.order('R1')
    time.sleep(.2)
    assert not c.cooked and c.m._order.paused


def test_failure_after_driver_restart_still_recovers(cell):
    """조리 중 구동부가 다시 켜지고 그 조리가 실패하면, 새 주문을 기다리지 않고 지금과 같은 조건으로 스스로 복귀."""
    c = cell
    gid = {A: [1], B: [2]}
    watch(c, gid)
    gh = c.order('R1')
    until(lambda: c.cooked)
    gid[B] = [4]
    until(lambda: c.m._check_first)
    c.arms.plans[A] = plan(['base'], auto=True, stage='plate_look')
    c.cook_end['R1'] = 'ARM_OFFLINE'
    until(lambda: gh.result)
    until(lambda: not c.m._order.paused)
    assert c.arms.moves() == [(A, 'base')]


# ---- [신규 2026-12-24] 접시를 놓은 순간 큐를 봄 ----

@pytest.mark.parametrize('when', ['none', 'waiting', 'late'])
def test_queue_is_seen_when_plate_is_placed(cell, when):
    """튀김이 없으면 바로 주걱. 있으면 하던 웍질까지만 하고 튀김 먼저. 주걱을 잡으러 간 뒤 온 튀김은 볶음밥 다음."""
    c, m = cell, cell.m
    toss, turner, place = 'MOTION_WOK_TOSS_SOLO_TWICE', cook_order.TURNER, 'MOTION_PLACE_PLATE'
    for name, lanes in m._motions[RICE]['phases'] + m._motions[cook_order.FRY_TOSS]['phases']:
        for lane in lanes.values():
            lane[:] = [i[:3] + (.05, i[-1]) if i[0] == 'repeat' else i[:2] + (DELAY,) if i[0] == 'after' else i
                       for i in lane]
    sec = {toss: .4, 'MOTION_PICK_PLATE': .1, place: .1, turner: .5, READY_PLATE: .1, COOK_FRY: .3}
    sent = drive(c, sec, {})
    rice = c.order('R1')
    until(lambda: any(j == (turner if when == 'late' else place) for j, *_ in sent) or when == 'none')
    fry = when != 'none' and c.send('cook_cell', FRY, 'F1', params='{"fry_time": 0.1}')
    assert answer(rice).success and (not fry or answer(fry).success)
    at = {}
    for job, t, task in sent:
        at.setdefault((task, job), []).append(t)
    placed = at['R1', place][0] + sec[place]
    tosses = sorted(t for j, t, _ in sent if j == toss)
    assert all(b - a >= sec[toss] for a, b in zip(tosses, tosses[1:]))          # 웍질이 겹치지 않음
    for j, t, _ in sent:                                                         # 웍질 도중 자세 확인 없음
        assert j != 'MOTION_WOK_STANDBY' or not any(a < t < a + sec[toss] for a in tosses)
    pour = at['R1', cook_order.POUR][0]
    mine = at['R1', toss]
    assert pour >= max(at['R1', turner][0] + sec[turner], mine[-1] + sec[toss])
    if when == 'waiting':
        first = next(t for j, t, task in sent if task == 'F1')
        assert first >= mine[0] + sec[toss] and len(at['R1', turner]) == 1
        assert at['F1', COOK_FRY][0] + sec[COOK_FRY] <= at['R1', turner][0]
        assert len(at['R1', 'MOTION_WOK_STANDBY']) == 2
    else:
        assert 0 <= at['R1', turner][0] - placed < .1 < mine[0] + sec[toss] - placed
        assert len(at['R1', 'MOTION_WOK_STANDBY']) == 1
        assert not fry or min(t for _, t, task in sent if task == 'F1') > pour
