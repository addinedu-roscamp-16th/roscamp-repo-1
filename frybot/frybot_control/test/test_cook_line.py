"""[신규 2026-12-22] 관제 → 마스터 주문 큐(FIFO)와 볶음밥 사이 튀김 끼우기.

[수정 2026-12-23] 관제는 한 건을 한 번만 보내고 마스터가 큐로 쥐고 있음. 관제 코어와 실제 ArmMasterController 의
주문 처리(_claim·_execute·_wait_turn·_fry_first)를 잇고, 팔 동작만 정한 시간 뒤 끝나는 가짜로 둔다(100배 빠르게).
"""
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
from frybot_arm.core.cook_order import CookOrder  # noqa: E402
from rclpy.action import GoalResponse  # noqa: E402

X = 100.0                                     # 시간 배속
R, F = 'COOK_FRIED_RICE', 'COOK_FRIED_CHICKEN'
SEC = {'prep': 3.0, 'plate_toss': 40.0, 'turner_toss': 35.0, 'pour': 9.0, 'serve': 10.0, 'tools': 40.0,
       'push': 30.0, 'handoff': 5.0, 'fry': 100.0}
CELL = os.path.join(os.path.dirname(__file__), '..', '..', 'frybot_arm', 'config', 'cell_motions.yaml')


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
        log = types.SimpleNamespace(info=lambda *_: None, warning=lambda *_: None)
        m.get_logger = lambda: log
        m._busy, m._busy_lock, m._pending, m._accept_sec, m._plan = {}, threading.Lock(), {}, 5.0, {}
        m._order = CookOrder(lambda: self.now())
        m.stopping, m._fms_warned = threading.Event(), True
        m._fms = types.SimpleNamespace(wait_first=lambda stop: '', reason=lambda: self.estop, ever=True)
        m._arms = {'cook_arm_a': None, 'cook_arm_b': None}
        m._motions = m._load_motions(CELL)
        m._check_arms = lambda gh, motion: ''
        m._run_lanes = self.lanes
        self.io.arm_job = self.arm_job
        self.io.cancel_arm = lambda arm, task='': [
            setattr(h, 'is_cancel_requested', True) for k, h in self.handles.items() if k == task]

    def now(self):
        return (time.monotonic() - self.t0) * X

    def arm_job(self, arm, task, job, sec, params=None):
        self.sent.append((task, job))
        goal = types.SimpleNamespace(task_id=task, arm_id=arm, job=job, duration=sec,
                                     params_json=__import__('json').dumps(params or {}))
        if self.m._claim(goal) != GoalResponse.ACCEPT:
            self.results.append((arm, task, False, 'REJECTED'))
            return
        gh = self.handles[task] = Handle(goal)

        def go():
            r = self.m._execute(gh)
            self.results.append((arm, task, r.success, r.reason))
        threading.Thread(target=go, daemon=True).start()

    def lanes(self, gh, name, lanes, base, done, total):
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
            for r in self.core.robots.values():
                r.last_seen = now
            time.sleep(0.002)

    def until_phase(self, task, name):
        self.run(self.now() + 400, lambda: (task, name) in self.ran)
        assert (task, name) in self.ran

    def finish(self, sec=900):
        self.run(self.now() + sec, lambda: all(v not in ('PENDING', 'IN_PROGRESS') for v in self.states().values()))
        self.run(self.now() + 3)

    def states(self):
        return {k: v.state for k, v in self.core.tasks.items()}

    def names(self, *keep):
        return [x for x in self.ran if x[1] in keep]


@pytest.fixture
def chain(monkeypatch):
    return lambda **k: Chain(monkeypatch, **k)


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


def test_failed_rice_does_not_start_queued_order(chain):
    """볶음밥이 주걱을 든 채 실패하면 큐의 튀김은 저절로 시작하지 않음."""
    c = chain(fail=['serve'])
    r = c.add('FRIED_RICE')
    c.until_phase(r, 'turner_toss')
    f = c.add('FRIED')
    c.finish()
    c.run(c.now() + 30)
    assert not c.names('fry')
    assert (c.core.tasks[r].state, c.core.tasks[f].reason) == ('SUSPENDED', 'PREV_FAILED')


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


def test_time_limit_is_unchanged(chain):
    """제한 시간(300초, 보낸 때부터)은 그대로: 볶음밥 한 건은 안에 끝나고, 튀김을 끼우면 넘을 수 있음."""
    c = chain()
    r = c.add('FRIED_RICE')
    c.until_phase(r, 'prep')
    job = c.core.cook_jobs[0]
    assert 295 < job.deadline - c.now() <= 300
    c.finish()
    assert c.states() == {r: 'DONE'}
