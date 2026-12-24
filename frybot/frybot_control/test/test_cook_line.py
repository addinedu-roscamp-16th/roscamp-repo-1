"""[신규 2026-12-22] 관제 → 마스터 주문 큐(FIFO)와 볶음밥 사이 튀김 끼우기.

[수정 2026-12-23] 관제는 한 건을 한 번만 보내고 마스터가 큐로 쥐고 있음. 관제 코어와 실제 ArmMasterController 의
주문 처리(_claim·_execute·_wait_turn·_fry_first)를 잇고, 팔 동작만 정한 시간 뒤 끝나는 가짜로 둔다(100배 빠르게).

[수정 2026-12-23] 실패 뒤 큐는 멈춰 두고 복귀 뒤 이어 감(decisions.md 4). 두 팔 복귀(RECOVER)도 실제 마스터를
지나고, 구동부(READY·RECOVER_PLAN·RECOVER)만 Arms 대역이 답함.
"""
import json
import os
import sys
import threading
import time
import types

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'frybot_arm'))
sys.path.insert(0, os.path.dirname(__file__))

from test_cook_cell import _core  # noqa: E402
from frybot_arm import master_controller  # noqa: E402
from frybot_arm.core import cook_order, joint_motion  # noqa: E402
from frybot_arm.core.cook_order import CookOrder  # noqa: E402
from frybot_arm.fms_watch import FmsWatch  # noqa: E402
from rclpy.action import GoalResponse  # noqa: E402

X = 100.0                                     # 시간 배속
R, F = 'COOK_FRIED_RICE', 'COOK_FRIED_CHICKEN'
SEC = {'prep': 3.0, 'plate_toss': 40.0, 'turner_toss': 35.0, 'pour': 9.0, 'serve': 10.0, 'tools': 40.0,
       'push': 30.0, 'handoff': 5.0, 'fry': 100.0}
CELL = os.path.join(os.path.dirname(__file__), '..', '..', 'frybot_arm', 'config', 'cell_motions.yaml')


A, B = 'cook_arm_a', 'cook_arm_b'


def plan(parts=(), rest=False, auto=False, **k):
    """구동부의 RECOVER_PLAN 답(CONTRACT 2·7, skip·notice)."""
    return dict(dict(holding=None, stage='', auto=auto, parts=list(parts), need_person='', at_rest=rest,
                     skip=[], notice=''), **k)


def stuck():
    """주걱을 들고 웍이 대기 자세를 벗어난 채 멈춤. 접시는 부었으면 되돌리지 않음(결정 3·4)."""
    return {A: plan(['turner', 'plate', 'base'], holding='turner', skip=['plate']), B: plan(['wok', 'base'])}


class Arms:
    """두 구동부 대역(마스터의 _dispatch 자리). 계획의 첫 part 만 받고 끝낸 part 는 계획에서 뺀다."""

    def __init__(self, chain):
        self.c, self.sec, self.fail = chain, {}, {}
        self.plans = {A: plan(rest=True), B: plan(rest=True)}
        self.log, self.now, self.overlap, self.bad, self.lock = [], set(), [], [], threading.Lock()

    def __call__(self, gh, requests, timeout=None, pulse=None, stop=None, on_fail=None, clients=None):
        out = {}
        for arm, (goal, fb) in requests.items():
            if goal.job == joint_motion.READY_JOB:
                reason = joint_motion.READY_OK
            elif goal.job == cook_order.RECOVER_PLAN:
                reason = 'OK PLAN ' + json.dumps(self.plans[arm])
            else:
                reason = self.move(arm, goal, fb, stop)
                if reason != 'OK':
                    if on_fail:
                        on_fail(reason)
                    return reason, {}
            out[arm] = types.SimpleNamespace(success=True, reason=reason)
        return '', out

    def move(self, arm, goal, fb, stop):
        part, p = json.loads(goal.params_json).get('part'), self.plans[arm]
        todo = [x for x in p['parts'] if x == part or x not in p['skip']]
        if goal.job != cook_order.RECOVER or todo[:1] != [part]:
            self.bad.append((arm, goal.job, part, p['parts']))
            return 'BAD_PART'
        with self.lock:
            self.log.append((arm, part))
            self.now.add(arm)
        fb(types.SimpleNamespace(feedback=types.SimpleNamespace(phase=part, progress=.1)))
        end, why = self.c.now() + self.sec.get(part, 4.0), ''
        while self.c.now() < end and not why:
            if self.c.moving:
                self.overlap.append((arm, part))
            why = stop()
            time.sleep(0.001)
        with self.lock:
            self.now.discard(arm)
            if not why and not self.fail.get((arm, part)):
                p['parts'] = p['parts'][p['parts'].index(part) + 1:]
                if part == 'turner':
                    p['holding'] = None
                if part in ('base', 'wok'):
                    p.update(at_rest=True, holding=None, skip=[])
        return why or self.fail.get((arm, part), 'OK')


class Handle:
    """관제가 보낸 목표 하나."""

    def __init__(self, goal):
        self.request, self.is_cancel_requested, self.is_active = goal, False, True
        self.end = ''

    def succeed(self):
        self.end = 'ok'

    def abort(self):
        self.end = 'abort'

    def canceled(self):
        self.end = 'canceled'


class Chain:
    def __init__(self, monkeypatch, fail=()):
        monkeypatch.setattr(master_controller, '_POLL_SEC', 0.001)
        self.core, self.io = _core()
        self.core.cook_scale, self.core.slot_cap = 20.0, 3
        self.t0, self.sent, self.ran, self.results, self.handles = time.monotonic(), [], [], [], {}
        self.fail, self.moving, self.fry_time = list(fail), 0, {}
        self.estop = ''
        m = self.m = master_controller.ArmMasterController.__new__(master_controller.ArmMasterController)
        log = types.SimpleNamespace(info=lambda *_: None, warning=lambda *_: None, error=lambda *_: None)
        m.get_logger = lambda: log
        m._busy, m._busy_lock, m._pending, m._accept_sec, m._plan = {}, threading.Lock(), {}, 5.0 / X, {}
        # [수정 2026-12-23] 실제 __init__ 과 같은 처음 값. 시간은 배속만큼 줄임
        m._recover_goals, m._ready_sec, m._stop_t, m._motion = {}, 5.0 / X, None, None
        m._order = CookOrder(lambda: self.now())
        m.stopping, m._fms_warned = threading.Event(), True
        fms = FmsWatch(3.0, [A, B, 'cook_cell'])      # 관제의 정지 목록을 실제 감시로 봄
        m._fms = types.SimpleNamespace(wait_first=lambda stop: '', ever=True, beat=fms.beat,
                                       reason=lambda: self.estop or fms.reason())
        m._arms = {A: None, B: None}
        m._motions = m._load_motions(CELL)
        m._recover_steps = [s._replace(delay=(*s.delay[:2], s.delay[2] / X)) if s.delay else s
                            for s in m._load_recover(CELL)]
        self.arms = m._dispatch = Arms(self)
        self.real_lanes = m._run_lanes
        m._check_arms = lambda gh, motion: ''
        m._run_lanes = self.lanes
        self.io.arm_job = self.arm_job
        self.io.cancel_arm = lambda arm, task='': [
            setattr(h, 'is_cancel_requested', True) for (a, k), h in list(self.handles.items())
            if a == arm and task in ('', k) and not h.end]
        self.on = True
        threading.Thread(target=self.timer, daemon=True).start()

    def timer(self):
        """마스터의 0.5초 타이머(_check_paused)."""
        while self.on:
            self.m._check_paused()
            time.sleep(0.5 / X)

    def now(self):
        return (time.monotonic() - self.t0) * X

    def arm_job(self, arm, task, job, sec, params=None):
        if job != 'RECOVER':
            self.sent.append((task, job))
        goal = types.SimpleNamespace(task_id=task, arm_id=arm, job=job, duration=sec / X,
                                     params_json=__import__('json').dumps(params or {}))
        if self.m._claim(goal) != GoalResponse.ACCEPT:
            self.results.append((arm, task, False, 'REJECTED'))
            return
        gh = self.handles[arm, task] = Handle(goal)

        def go():
            r = self.m._execute(gh)
            self.results.append((arm, task, r.success, r.reason))
        threading.Thread(target=go, daemon=True).start()

    def lanes(self, gh, name, lanes, base, done, total):
        if isinstance(gh, master_controller._Recovery):
            return self.real_lanes(gh, name, lanes, base, done, total)
        if any(cook_order.POUR in i[1:2] for lane in lanes.values() for i in lane):
            self.m._poured = True       # 실제로는 _named_motion 이 보내기 전에 적음
        self.m._order.mark_moved(id(gh.request))     # 실제로는 _dispatch 가 움직이는 목표를 보내기 직전에 적음
        self.moving += 1
        assert self.moving == 1, '두 조리가 겹쳐 움직임'
        self.ran.append((gh.request.task_id, name))
        if 'fry_time' in base:
            self.fry_time[gh.request.task_id] = base['fry_time']
        end, why = self.now() + SEC[name], 'OK'
        while self.now() < end and why == 'OK':
            why = self.m._stop_reason(gh) or 'OK'
            time.sleep(0.001)
        if why == 'OK' and name in self.fail:
            why = 'ARM_FAIL'
        self.moving -= 1
        return why

    def add(self, menu):
        return self.core.submit_task('COOK', menu=menu, table_id=1)

    def run(self, until, stop=lambda: False):
        while self.now() < until and not stop():
            res, self.results = self.results, []
            for r in res:
                self.core.on_arm_result(*r)
            now = self.now()
            self.core.tick(now)
            self.m._on_beat(self.core.estopped())
            for r in self.core.robots.values():
                r.last_seen = now
            time.sleep(0.002)

    def until_phase(self, task, name):
        self.run(self.now() + 400, lambda: (task, name) in self.ran)
        assert (task, name) in self.ran

    def finish(self, sec=900):
        self.run(self.now() + sec, lambda: all(v not in ('PENDING', 'IN_PROGRESS') for v in self.states().values()))
        self.run(self.now() + 3)

    def recover(self, target='ALL'):
        """관제의 '대기 자세로'. 관제가 보는 두 팔 결과가 다 나올 때까지 돌리고 {팔: (상태, 사유)}."""
        ok, msg = self.core.command('ARM_RECOVER', target)
        if not ok:
            return msg
        self.run(self.now() + 100, lambda: not self.core._recovering() and not self.core.recover_queue)
        return {a: (v['state'], v['reason']) for a, v in self.core.arm_recover.items()}

    def states(self):
        return {k: v.state for k, v in self.core.tasks.items()}

    def names(self, *keep):
        return [x for x in self.ran if x[1] in keep]


@pytest.fixture
def chain(monkeypatch):
    made = []

    def make(**k):
        made.append(Chain(monkeypatch, **k))
        return made[-1]
    yield make
    for c in made:
        c.on = False
        c.m.stopping.set()
        assert not c.arms.bad and not c.arms.overlap


@pytest.mark.parametrize('at, want', [('prep', 'between'), ('plate_toss', 'between'),
                                      ('turner_toss', 'after'), ('push', 'after')])
def test_fry_goes_in_only_before_turner(chain, at, want):
    """주걱을 잡기 전에 온 튀김만 끼움. 관제는 두 주문을 한 번씩만 보냄."""
    c = chain()
    c.core.cell_cook_sec = 1000.0        # 순서만 봄(제한 시간은 아래 시험)
    r = c.add('FRIED_RICE')
    c.until_phase(r, at)
    f = c.add('FRIED')
    c.finish()
    first, last = ((f, 'fry'), (r, 'turner_toss')) if want == 'between' else ((r, 'handoff'), (f, 'fry'))
    assert c.ran.index(first) < c.ran.index(last)
    assert c.sent == [(r, R), (f, F)]
    assert set(c.states().values()) == {'DONE'}
    assert not c.m._busy and not c.m._plan and not c.m._pending and c.m._order.idle()


def test_idle_fry_starts_right_away(chain):
    c = chain()
    f = c.add('FRIED')
    c.until_phase(f, 'fry')
    assert c.now() < 60 and c.sent == [(f, F)]


def test_orders_run_first_in_first_out(chain):
    """볶음밥1, 볶음밥2, 튀김(볶음밥1 주걱 뒤에 옴): 온 순서대로. 튀김은 볶음밥2 의 주걱 전에 들어감."""
    c = chain()
    c.core.cell_cook_sec = 1000.0
    r1 = c.add('FRIED_RICE')
    c.until_phase(r1, 'turner_toss')
    r2 = c.add('FRIED_RICE')
    c.run(c.now() + 5)
    f = c.add('FRIED')
    c.finish(1500)
    assert c.names('prep', 'turner_toss', 'fry') == [
        (r1, 'prep'), (r1, 'turner_toss'), (r2, 'prep'), (f, 'fry'), (r2, 'turner_toss')]
    assert set(c.states().values()) == {'DONE'}


def test_two_fries_go_in_order_and_fried_time_is_counted(chain):
    c = chain()
    c.core.cell_cook_sec = 1000.0
    r = c.add('FRIED_RICE')
    c.until_phase(r, 'prep')
    f1 = c.add('FRIED')
    c.run(c.now() + 3)
    f2 = c.add('FRIED')
    c.finish(1500)
    assert c.names('fry', 'turner_toss') == [(f1, 'fry'), (f2, 'fry'), (r, 'turner_toss')]
    assert c.fry_time[f1] < 5 and 20 < c.fry_time[f2] <= 30      # f2 는 f1 이 끝난 뒤부터 튀김


def test_canceled_waiting_order_leaves_queue(chain):
    """큐에서 기다리던 튀김을 취소하면 빠지고 볶음밥은 그대로 끝남. 받는 곳 칸도 돌려줌."""
    c = chain()
    r = c.add('FRIED_RICE')
    c.until_phase(r, 'prep')
    f = c.add('FRIED')
    c.run(c.now() + 5)
    c.core.command('CANCEL_TASK', f)
    c.finish()
    assert not c.names('fry') and c.states() == {r: 'DONE', f: 'CANCELED'}
    assert c.core.slots['FRY_PICKUP'] == 0


def test_failed_fry_stops_rice_before_turner(chain):
    """끼운 튀김이 실패하면 aa85 가 무엇을 들고 있을지 몰라 볶음밥도 주걱을 잡지 않고 멈춤."""
    c = chain(fail=['fry'])
    c.core.cell_cook_sec = 1000.0
    r = c.add('FRIED_RICE')
    c.until_phase(r, 'prep')
    f = c.add('FRIED')
    c.finish()
    assert not c.names('turner_toss')
    assert {k: (t.state, t.reason) for k, t in c.core.tasks.items()} == {
        r: ('SUSPENDED', 'FRY_FAILED'), f: ('SUSPENDED', 'ARM_FAIL')}
    assert not c.m._busy and c.m._order.idle()


# [수정 2026-12-23] 전: 큐의 튀김을 PREV_FAILED 로 돌려줌. 결정 4: 큐는 비우지 않고 멈춤 → 두 팔이 대기
# 자세로 돌아오면 이어서 함. 부은 뒤면 밥이 담긴 접시는 사람이 치우고 다시 누름
@pytest.mark.parametrize('at, poured', [('turner_toss', False), ('serve', True)])
def test_failed_rice_holds_queue_until_recovered(chain, at, poured):
    """볶음밥이 주걱을 든 채 실패하면 튀김은 큐에 멈춰 있고, 복귀 뒤 이어 감. 실패한 볶음밥은 다시 하지 않음."""
    c = chain(fail=[at])
    c.arms.plans = stuck()
    r = c.add('FRIED_RICE')
    c.until_phase(r, 'turner_toss')
    f = c.add('FRIED')
    c.run(c.now() + 200, lambda: c.core.tasks[r].state == 'SUSPENDED')
    c.run(c.now() + 30)
    assert not c.names('fry') and not c.arms.log
    assert c.states() == {r: 'SUSPENDED', f: 'IN_PROGRESS'} and len(c.m._order.waiting()) == 1
    got = c.recover()
    if poured:
        assert got[A][0] == 'FAIL' and got[A][1].startswith('NEED_PERSON')
        c.run(c.now() + 30)
        assert not c.names('fry')
        got = c.recover()
    assert {v[0] for v in got.values()} == {'OK'}
    assert [x for x in c.arms.log if x[1] == 'plate'] == ([] if poured else [(A, 'plate')])
    c.finish()
    assert c.states() == {r: 'SUSPENDED', f: 'DONE'} and len(c.sent) == 2


def test_estop_ends_running_and_waiting(chain):
    c = chain()
    r = c.add('FRIED_RICE')
    c.until_phase(r, 'prep')
    f = c.add('FRIED')
    c.run(c.now() + 5)
    c.estop = 'E_STOP'
    c.finish()
    n = len(c.ran)
    c.run(c.now() + 30)
    assert len(c.ran) == n and set(c.states().values()) == {'SUSPENDED'}
    assert not c.m._busy and c.m._order.idle()
    assert f in c.states()


def test_rice_canceled_while_fry_is_in(chain):
    """튀김을 끼운 동안 볶음밥을 취소하면 튀김은 끝까지 하고, 그동안 다른 조리가 팔을 쓰지 않음."""
    c = chain()
    c.core.cell_cook_sec = 1000.0
    r = c.add('FRIED_RICE')
    c.until_phase(r, 'prep')
    f = c.add('FRIED')
    c.until_phase(f, 'fry')
    c.core.command('CANCEL_TASK', r)
    c.run(c.now() + 10)
    assert c.m._busy and c.moving == 1
    c.finish()
    c.run(c.now() + 120)
    assert c.states() == {r: 'CANCELED', f: 'DONE'} and not c.names('turner_toss')
    assert not c.m._busy


def test_rice_has_no_control_time_limit(chain):
    """[수정 2026-12-24] 관제 시간 제한을 없앰: 보낸 지 300초가 넘은 볶음밥도 취소되지 않고 끝까지 함."""
    c = chain()
    r = c.add('FRIED_RICE')
    c.until_phase(r, 'prep')
    job = c.core.cook_jobs[0]
    assert job.deadline == 0.0
    c.core.now += 400.0
    c.core._cook_tick()
    assert c.core.tasks[r].state == 'IN_PROGRESS'
    c.finish()
    assert c.states() == {r: 'DONE'}
