"""안내 시작·도착 뒤 화면을 보이며 서 있는 단계(작업 지시 66).

[수정 2026-12-16] 작업 지시 66: 신규.
"""
import types

import pytest

from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel
from frybot_control.restaurant import Restaurant
from frybot_control.schedulers import rmf_task

pytestmark = pytest.mark.usefixtures('v06b_map_env')
START, ARRIVE = 3.5, 2.0


class _World(MockFleet):
    """경로를 보낸 시각을 남기고, 로봇 한 대의 보고를 끊을 수 있는 모의."""

    def __init__(self, robots=('pinky1',), start=START, arrive=ARRIVE):
        super().__init__(list(robots), TimeModel('ideal', 0.08), dt=0.1,
                         pv_base=0, scheduler='min_cost_eta_rh',
                         planner='sipp', guide_start_hold=start,
                         guide_arrive_hold=arrive)
        self.routes = []  # (시각, 로봇, 방식)
        self.states = []  # (시각, 임무, 상태)
        self.cut = False  # True 면 상태 보고가 오지 않음
        status = self.core.on_robot_status
        self.core.on_robot_status = (
            lambda *a, **k: None if self.cut else status(*a, **k))
        for i, rid in enumerate(robots):
            self.place(rid, f'H{i + 1}')
        for _ in range(5):
            self.step()

    def send_route(self, rid, task_id, pv, mode, *args):
        """경로를 보낸 시각을 남긴다."""
        self.routes.append((self.t, rid, mode))
        return super().send_route(rid, task_id, pv, mode, *args)

    def task_event(self, ev):
        """임무 이벤트의 시각을 남긴다."""
        self.states.append((self.t, ev['task_id'], ev['state']))
        return super().task_event(ev)

    def at(self, tid, state):
        """임무가 그 상태가 된 시각들."""
        return [t for t, i, s in self.states if (i, s) == (tid, state)]

    def until(self, cond, limit=300.0):
        """cond() 가 참이 될 때까지 돌린다."""
        end = self.t + limit
        while not cond():
            assert self.t < end, '시간 초과'
            self.step()

    def run(self, sec):
        """sec 초 돌린다."""
        for _ in range(round(sec / self.dt)):
            self.step()

    def guide(self, state):
        """안내를 넣고 state 가 나올 때까지 돌려 (임무, 로봇)을 준다."""
        tid = self.core.submit_task('GUIDE', table_id=1)
        self.until(lambda: self.at(tid, state))
        task = self.core.tasks[tid]
        return task, self.core.robots[task.robot_id]


def _routes_after(w, t0):
    return [x for x in w.routes if x[0] > t0 + 1e-6]


def test_stands_at_start_and_at_table():
    """시작은 3.5초, 도착은 2초 선 뒤에 움직이고 이벤트는 도착 즉시."""
    w = _World()
    task, r = w.guide('AT_START')
    t0, xy = w.t, (r.x, r.y)
    w.run(START - 0.2)
    assert not _routes_after(w, t0) and (r.x, r.y) == xy
    assert task.hold_left >= 0 and w.core.robot_state(r) == 'GUIDING'
    w.until(lambda: _routes_after(w, t0))
    sent, _, mode = _routes_after(w, t0)[0]
    assert mode == 'GUIDE' and START <= sent - t0 + 1e-6 <= START + 0.25

    w.until(lambda: w.at(task.id, 'ARRIVED'))
    t1 = w.t
    w.run(ARRIVE - 0.2)
    assert not _routes_after(w, t1) and not w.at(task.id, 'DONE')
    w.until(lambda: w.at(task.id, 'DONE'))
    assert ARRIVE <= w.at(task.id, 'DONE')[0] - t1 + 1e-6 <= ARRIVE + 0.25
    assert _routes_after(w, t1)  # 끝난 뒤 홈으로
    assert [s for _, i, s in w.states if i == task.id] == [
        'ASSIGNED', 'AT_START', 'ARRIVED', 'DONE']


def test_zero_is_the_old_program():
    """0 이면 단계도 시각도 예전과 같다."""
    w = _World(start=0.0, arrive=0.0)
    task, _ = w.guide('AT_START')
    assert task.phases == [
        ('move', 'ENTRANCE', 'NORMAL'), ('event', 'AT_START'),
        ('move', 'T1:guide', 'GUIDE'), ('event', 'ARRIVED')]
    assert w.routes[-1][2] == 'GUIDE'  # 이벤트와 같은 순간에 출발
    w.until(lambda: w.at(task.id, 'ARRIVED'))
    assert w.at(task.id, 'DONE') == w.at(task.id, 'ARRIVED')


@pytest.mark.parametrize('stop,target', [
    ('PAUSE', 'pinky1'), ('ESTOP', 'pinky1'), ('ESTOP', 'ALL')])
@pytest.mark.parametrize('state,total,end', [
    ('AT_START', START, 'GUIDE'), ('ARRIVED', ARRIVE, 'DONE')])
def test_stop_keeps_the_rest_of_the_hold(stop, target, state, total, end):
    """멈춘 동안은 줄지 않고, 재개하면 남은 시간만 서고 한 번만 넘어간다."""
    w = _World()
    task, _ = w.guide(state)
    t0 = w.t
    w.run(1.0)
    assert w.core.command(stop, target, 'x')[0]
    w.run(8.0)
    assert task.state == 'SUSPENDED' and not _routes_after(w, t0)
    assert w.core.command('RESUME', target)[0]
    t1 = w.t
    w.run(total - 1.0 - 0.2)
    assert task.state == 'IN_PROGRESS' and not _routes_after(w, t0)
    w.until(lambda: _routes_after(w, t1))
    assert _routes_after(w, t1)[0][0] - t1 <= total - 1.0 + 0.35
    assert (w.routes[-1][2] == 'GUIDE') == (end == 'GUIDE')
    w.until(lambda: task.state == 'DONE')
    for name in ('AT_START', 'ARRIVED', 'DONE'):
        assert len(w.at(task.id, name)) == 1
    holds = [e['result'] for e in w.events if e['event'] == 'HOLD_START']
    assert holds == ['GUIDE_START', 'GUIDE_ARRIVE']


def test_short_disconnect_waits_for_the_robot():
    """잠깐 끊기면 움직이지 않고, 돌아오면 남은 시간 뒤 출발한다."""
    w = _World()
    _, r = w.guide('AT_START')
    t0 = w.t
    w.run(1.0)
    w.cut = True
    w.run(6.0)
    assert not r.online and not _routes_after(w, t0)
    w.cut = False
    w.until(lambda: _routes_after(w, t0))
    assert _routes_after(w, t0)[0][2] == 'GUIDE'


def test_long_disconnect_suspends_then_retry_continues():
    """오래 끊기면 보류하고, 재시도하면 같은 단계에서 이어 간다."""
    w = _World()
    task, _ = w.guide('AT_START')
    t0 = w.t
    w.cut = True
    w.until(lambda: task.state == 'SUSPENDED')
    assert task.reason == 'OFFLINE'
    w.cut = False
    w.run(5.0)
    assert not _routes_after(w, t0)
    assert w.core.command('RETRY_TASK', task.id)[0]
    w.until(lambda: task.state == 'DONE')
    assert len(w.at(task.id, 'AT_START')) == 1


def test_next_task_waits_until_the_hold_ends():
    """도착 문구 동안 들어온 임무와 관리자 이동을 받지 않는다."""
    w = _World()
    task, r = w.guide('ARRIVED')
    t0 = w.t
    nxt = w.core.submit_task('GUIDE', table_id=2)
    assert not w.core.command('MOVE_TO_VERTEX', r.id, 'H1')[0]
    assert not w.core.command('GO_HOME', r.id)[0]
    w.run(ARRIVE - 0.2)
    assert r.task is task and not _routes_after(w, t0)
    w.until(lambda: w.at(nxt, 'ASSIGNED'))
    assert w.at(nxt, 'ASSIGNED')[0] >= w.at(task.id, 'DONE')[0]


@pytest.mark.parametrize('command', ['CANCEL_TASK', 'REASSIGN'])
def test_released_during_hold_starts_over_cleanly(command):
    """시작에서 취소·재배정되면 남은 시간이 다음 안내로 넘어가지 않는다."""
    w = _World()
    task, r = w.guide('AT_START')
    w.run(1.0)
    if command == 'REASSIGN':
        assert w.core.command('PAUSE', r.id)[0]
    assert w.core.command(command, task.id)[0]
    assert r.task is None
    if command == 'REASSIGN':
        assert w.core.command('RESUME', r.id)[0]
        n = 2
    else:
        assert task.state == 'CANCELED'
        task = w.core.tasks[w.core.submit_task('GUIDE', table_id=1)]
        n = 1
    w.until(lambda: len(w.at(task.id, 'AT_START')) == n)
    t0 = w.t
    w.run(START - 0.2)
    assert not _routes_after(w, t0)
    w.until(lambda: task.state == 'DONE')


def test_reassign_is_refused_after_arrival():
    """손님이 앉은 뒤 보류된 안내는 다른 로봇이 다시 하지 않는다."""
    w = _World()
    task, r = w.guide('ARRIVED')
    w.core.command('PAUSE', r.id)
    ok, why = w.core.command('REASSIGN', task.id)
    assert not ok and '자리에 도착' in why
    assert r.task is task and task.state == 'SUSPENDED'


def test_other_robots_plan_around_the_standing_robot():
    """다른 로봇의 계획이 보는 머무는 시간에 서 있는 시간이 들어간다."""
    w = _World()
    task, r = w.guide('ASSIGNED')
    assert w.core._hold_estimate(r, at_goal=True) == START + 2.0
    w.until(lambda: w.at(task.id, 'AT_START'))
    assert w.core._hold_estimate(r) == task.hold_left + 2.0 > 5.0
    w.until(lambda: w.routes[-1][2] == 'GUIDE')
    assert w.core._hold_estimate(r, at_goal=True) == max(4.0, ARRIVE + 2.0)


def test_rmf_remaining_time_counts_holds():
    """RMF 배정기의 남은 시간에 앞으로 설 시간과 지금 남은 시간이 든다."""
    w = _World()
    task, r = w.guide('ASSIGNED')
    me = types.SimpleNamespace(core=w.core)
    remaining = rmf_task.RmfTaskScheduler._remaining
    both = remaining(me, r)[1]
    holds = [p for p in task.phases if p[0] == 'hold']
    task.phases = [p for p in task.phases if p[0] != 'hold']
    assert len(holds) == 2
    assert both - remaining(me, r)[1] == pytest.approx(START + ARRIVE)
    task.phases, task.pi, task.hold_left = holds[:1], 0, 1.2
    assert remaining(me, r)[1] == pytest.approx(1.2)


@pytest.mark.parametrize('state', ['SUSPENDED', 'RESUMED', 'CANCELED'])
def test_seated_visit_is_not_undone(state):
    """도착 뒤 로봇이 멈추거나 취소돼도 앉은 손님의 방문·테이블은 그대로."""
    io = types.SimpleNamespace(
        log=lambda *a, **k: None, persist=lambda *a, **k: None,
        submit_task=lambda cb, **k: cb('G0001'))
    rest = Restaurant(io, tables={1: {'seats': 2}})
    ok, vid, table, _ = rest.check_in(2)
    assert ok

    def send(st):
        rest.on_task_event(dict(
            task_id='G0001', task_type='GUIDE', state=st, robot_id='pinky1',
            visit_id=vid, order_id=0, item_id=0, table_id=table, reason=''))
    rest.now = 10.0
    for st in ('ASSIGNED', 'AT_START', 'ARRIVED'):
        send(st)
    before = dict(rest.visits[vid]), dict(rest.tables[table])
    send(state)
    assert (rest.visits[vid], rest.tables[table]) == before
    assert rest.visits[vid]['state'] == 'SEATED'
