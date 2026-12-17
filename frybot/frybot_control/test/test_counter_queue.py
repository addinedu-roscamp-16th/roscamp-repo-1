"""조리대 차례와 대기 자리 N1·N2(작업 지시 72).

[수정 2026-12-17] 작업 지시 72: 신규. 관제 코어는 실기기와 같고 로봇만
모의(MockFleet)이다. 지도는 대기 줄이 있는 test_map_v08.
"""
import math

import pytest

from frybot_control import offline_bench
from frybot_control.fleet_core import Task
from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel
from frybot_control.restaurant import Restaurant

SPOTS, INNER = {'N1', 'N2'}, {'D1_IN', 'D1_STOP'}


class _World(MockFleet):
    """보낸 경로를 남기고, 로봇의 보고를 끊거나 조리대 작업을 늘리는 모의."""

    def __init__(self, *starts, load=30.0, lead=0.0):
        ids = [f'pinky{i + 1}' for i in range(len(starts))]
        self.load, self.routes, self.cut = load, [], set()
        self.batt = {}
        super().__init__(ids, TimeModel('ideal', 0.08), dt=0.1, pv_base=0,
                         scheduler='min_cost_eta_rh', planner='ccbs',
                         serve_lead_sec=lead)
        status = self.core.on_robot_status
        self.core.battery_window = 0  # 보고한 배터리 값 그대로 판단

        def on_status(rid, x, y, yaw, battery, *a, **k):
            if rid not in self.cut:
                status(rid, x, y, yaw, self.batt.get(rid, battery), *a, **k)
        self.core.on_robot_status = on_status
        for rid, node in zip(ids, starts, strict=True):
            self.place(rid, node)
        for _ in range(3):
            self.step()

    def arm_job(self, arm_id, task_id, job, duration, params):
        """조리대에서 싣는 시간만 load 초로 늘린다."""
        super().arm_job(arm_id, task_id, job,
                        self.load if job == 'LOAD' else duration, params)

    def send_route(self, robot_id, task_id, plan_version, mode, visit_id,
                   steps):
        """보낸 경로의 노드를 남긴다."""
        self.routes.append((self.t, robot_id, [s.node for s in steps]))
        super().send_route(robot_id, task_id, plan_version, mode, visit_id,
                           steps)

    def give(self, rid, table=1, cook=''):
        """SERVE 하나를 이 로봇에게 바로 맡긴다."""
        tid = self.core.submit_task('SERVE', table_id=table, menu='FRIED')
        t = self.core.tasks[tid]
        t.cook_id = cook
        self.core._assign(t, self.core.robots[rid])
        return t

    def cook(self):
        """조리 중인 COOK 하나(팔은 움직이지 않음)."""
        t = Task('C9999', 'COOK', state='IN_PROGRESS')
        self.core.tasks[t.id] = t
        return t

    def until(self, cond, limit=200.0):
        """cond() 가 참이 될 때까지 돌린다."""
        end = self.t + limit
        while not cond():
            assert self.t < end, '시간 초과'
            self.step()

    def run(self, sec):
        """SEC 초 돌린다."""
        end = self.t + sec
        while self.t < end:
            self.step()

    def logs(self, event, rid=''):
        """관제 기록 중 event(로봇 rid 것만)."""
        return [e for e in self.events if e['event'] == event
                and (not rid or e['robot_id'] == rid)]

    def at(self, rid, node):
        """로봇이 node 에 서 있는지."""
        r = self.core.robots[rid]
        return r.node == node and not r.heading


@pytest.fixture(autouse=True)
def _v08(monkeypatch):
    """시험 동안 v08 지도를 쓴다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v08')


def _queue_of_three():
    """pinky1 이 조리대에서 싣고, pinky2 가 N1, pinky3 이 N2 에서 기다림."""
    w = _World('A1', 'A3', 'B4')
    for rid in w.bots:
        w.give(rid)
    w.until(lambda: len(w.core.cq.arrived) == 2)
    return w


def test_free_counter_is_entered_without_a_stop():
    """조리대와 차례가 비었으면 N1·N2 를 거치지 않는다."""
    w = _World('H1')
    w.give('pinky1')
    w.until(lambda: w.at('pinky1', 'D1_STOP'))
    assert not w.logs('COUNTER_WAIT')
    assert not SPOTS & {n for _, _, ns in w.routes for n in ns}


def test_waiters_go_straight_in_the_order_they_came():
    """먼저 온 로봇부터, N 에서 D1_IN 으로 바로 들어간다."""
    w = _queue_of_three()
    order = sorted(w.core.cq.arrived, key=w.core.cq.arrived.get)
    assert {w.core.robots[r].node for r in order} == SPOTS
    w.until(lambda: w.core.robots[order[1]].node == 'D1_STOP')
    turns = [e['robot_id'] for e in w.logs('COUNTER_TURN')]
    assert turns == ['pinky1', *order]
    for rid in order:
        t0 = w.logs('COUNTER_TURN', rid)[0]['t']
        path = next(ns for t, r, ns in w.routes if r == rid and t >= t0)
        assert path[0] in SPOTS and path[1:] == ['D1_IN', 'D1_STOP']


def test_turn_moves_on_when_the_front_robot_leaves_d1_in():
    """도크를 떠날 때가 아니라 D1_IN 을 떠나 A1·B1 로 갈 때 넘긴다."""
    w = _queue_of_three()
    front = w.core.robots['pinky1']
    w.until(lambda: w.core.cq.owner != 'pinky1')
    assert front.node == 'D1_IN' and front.heading in ('A1', 'B1')


def test_turn_goes_to_the_robot_that_came_first():
    """차례를 가진 로봇이 아직 멀면 먼저 와서 기다리는 로봇이 받는다."""
    w = _World('H1', 'A1')
    cook = w.cook()
    w.give('pinky2', cook=cook.id)
    w.until(lambda: w.core.cq.arrived)
    w.give('pinky1')
    w.until(lambda: w.core.cq.owner == 'pinky1')
    cook.state = 'DONE'
    w.run(0.5)
    assert w.core.cq.owner == 'pinky2'
    w.until(lambda: w.at('pinky1', 'D1_STOP'))
    assert not w.suspended


def _stop(w, how, rid):
    """로봇을 how 방법으로 세운다."""
    if how == 'offline':
        w.cut.add(rid)
        w.bots[rid].route = None
    elif how == 'cancel':
        assert w.core.command('CANCEL_TASK', w.core.robots[rid].task.id)[0]
    elif how == 'suspend':
        w.core._suspend(w.core.robots[rid].task, 'TEST')
    else:
        assert w.core.command('ESTOP', rid)[0]


@pytest.mark.parametrize('how', ['estop', 'offline', 'suspend', 'cancel'])
def test_turn_is_given_up_before_d1_in(how):
    """D1_IN 에 들어서기 전에 멈추면 다음 로봇이 차례를 받는다."""
    w = _World('A4', 'B1')
    w.give('pinky1')
    assert w.core.cq.owner == 'pinky1'
    w.run(1.0)
    w.give('pinky2')
    _stop(w, how, 'pinky1')
    w.until(lambda: w.core.cq.owner == 'pinky2', 30.0)
    w.until(lambda: w.at('pinky2', 'D1_STOP'))
    assert 'pinky1' not in w.core.cq.arrived


@pytest.mark.parametrize('how', ['estop', 'offline', 'suspend'])
@pytest.mark.parametrize('where', ['D1_IN', 'D1_STOP'])
def test_turn_is_kept_inside(how, where):
    """D1_IN 이나 도크에서 멈추면 길이 막힌 것이라 차례를 풀지 않는다."""
    w = _World('A1', 'B1')
    w.give('pinky1')
    w.until(lambda: w.core.robots['pinky1'].node == where)
    _stop(w, how, 'pinky1')
    w.give('pinky2')
    w.run(60.0)
    assert w.core.cq.owner == 'pinky1'
    assert w.core.robots['pinky2'].node in SPOTS


def test_stopped_robot_goes_to_the_back_of_the_queue():
    """정지가 풀리면 다시 줄을 서서 나중에 들어간다."""
    w = _World('A4', 'B1')
    first = w.give('pinky1')
    w.run(1.0)
    second = w.give('pinky2')
    _stop(w, 'estop', 'pinky1')
    w.until(lambda: w.core.cq.owner == 'pinky2', 30.0)
    assert w.core.command('RESUME', 'pinky1')[0]
    w.until(lambda: {first.state, second.state} == {'DONE'}, 400.0)
    assert [e['robot_id'] for e in w.logs('COUNTER_TURN')][-2:] == [
        'pinky2', 'pinky1']


@pytest.mark.parametrize('seed', range(8))
def test_only_waiting_robots_use_the_spots(seed, monkeypatch):
    """이동 대본에서 대기 자리는 차례를 기다리는 로봇만 쓴다."""
    last = []

    class Fleet(MockFleet):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            last.append(self)
            self.bad = []

        def send_route(self, robot_id, *a):
            t = self.core.robots[robot_id].task
            spots = SPOTS & {s.node for s in a[-1]}
            if spots and not (t and t.phases[t.pi][3:] == ('Q',)) \
                    and a[-1][0].node not in spots:
                self.bad.append((robot_id, [s.node for s in a[-1]]))
            super().send_route(robot_id, *a)

    monkeypatch.setattr(offline_bench, 'MockFleet', Fleet)
    row, _ = offline_bench.run_moves('min_cost_eta_rh', 'ccbs', seed=seed,
                                     robots=3)
    assert row['finished'] and not last[-1].bad


def test_spots_are_not_a_place_to_step_aside():
    """비켜 설 때(_retreat)도 대기 자리와 조리대로 가지 않는다."""
    w = _World('A1', 'A2')
    r, o = w.core.robots['pinky1'], w.core.robots['pinky2']
    w.core.cq.owner = 'pinky2'
    assert w.core.cq.closed(r, '') == SPOTS | INNER
    assert not w.core._retreat(r, o)


def test_pairs_next_to_the_counter_are_locked_together():
    """A1-A2, B1-B2 는 20 cm 보다 멀어도 한 대만 쓴다. 기준 거리는 그대로."""
    g = _World('H1').core.graph
    for a, b in (('A1', 'A2'), ('B1', 'B2')):
        assert b in g.conflict[a] and a in g.conflict[b]
        assert math.dist(g.nodes[a], g.nodes[b]) > g.safe_dist


def test_map_without_a_queue_is_unchanged(monkeypatch):
    """대기 줄이 없는 지도(v07)에서는 단계도 기록도 생기지 않는다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v07')
    w = _World('A1', 'B1', lead=60.0)
    tasks = [w.give(r) for r in w.bots]
    w.until(lambda: all(t.state == 'DONE' for t in tasks), 400.0)
    assert not [e for e in w.events if e['event'].startswith('COUNTER')]
    assert all(len(ph) == 3 or ph[0] == 'event'
               for t in tasks for ph in t.phases)


# ------------------------------------------------ 조리가 끝나기 전에 보내기
def test_early_robot_waits_for_its_food():
    """조리가 늦어져도 대기 자리에서 기다리고, 완성되면 바로 들어간다."""
    w = _World('A3')
    cook = w.cook()
    t = w.give('pinky1', cook=cook.id)
    w.run(120.0)
    assert w.core.robots['pinky1'].node in SPOTS
    assert not w.core.cq.owner and t.state == 'IN_PROGRESS'
    cook.state = 'DONE'
    w.until(lambda: w.at('pinky1', 'D1_STOP'), 20.0)


def test_ready_food_goes_first():
    """먼저 와 있어도 음식이 준비된 로봇에게 차례를 준다."""
    w = _World('A1', 'H1')
    w.give('pinky1', cook=w.cook().id)
    w.until(lambda: w.core.cq.arrived)
    w.give('pinky2')
    w.until(lambda: w.at('pinky2', 'D1_STOP'))
    assert w.core.robots['pinky1'].node in SPOTS


def test_canceled_cook_sends_the_robot_home():
    """조리가 취소되면 먼저 보낸 서빙도 취소되고 로봇은 홈으로 간다."""
    w = _World('A3')
    cook = w.cook()
    t = w.give('pinky1', cook=cook.id)
    w.until(lambda: w.core.cq.arrived)
    cook.state = 'CANCELED'
    w.until(lambda: w.at('pinky1', 'H1'))
    assert t.state == 'CANCELED' and not w.core.cq.arrived


def test_suspended_cook_frees_the_robot():
    """조리가 보류되면 로봇을 풀고, 재개되면 다시 배정한다."""
    w = _World('A3')
    cook = w.cook()
    t = w.give('pinky1', cook=cook.id)
    w.until(lambda: w.core.cq.arrived)
    cook.state = 'SUSPENDED'
    w.run(1.0)
    assert (t.state, t.robot_id) == ('PENDING', '')
    assert w.core.robots['pinky1'].task is None
    w.run(20.0)
    assert t.state == 'PENDING'
    cook.state = 'IN_PROGRESS'
    w.until(lambda: t.state == 'IN_PROGRESS', 10.0)


def test_early_serve_does_not_take_a_robot_from_ready_work():
    """다른 임무가 기다리면 조리 중인 서빙보다 먼저 배정한다."""
    w = _World('A3')
    w.cook()
    early = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    w.core.tasks[early].cook_id = 'C9999'
    now = w.core.submit_task('SERVE', table_id=2, menu='FRIED')
    w.run(0.5)
    assert w.core.tasks[now].robot_id == 'pinky1'
    assert w.core.tasks[early].state == 'PENDING'


def test_low_battery_robot_is_not_sent_early():
    """배터리가 낮은 로봇은 먼저 보내지 않는다."""
    w = _World('A3')
    w.cook()
    w.batt['pinky1'] = 5.0
    w.run(1.0)
    early = w.core.submit_task('SERVE', table_id=1, menu='FRIED')
    w.core.tasks[early].cook_id = 'C9999'
    w.run(1.0)
    assert w.core.tasks[early].state == 'PENDING'


class _Io:
    """Restaurant 의 입출력 대역."""

    def __init__(self):
        self.sent, self.saved = [], []

    def submit_task(self, cb, **kw):
        """요청을 모으고 번호를 준다."""
        self.sent.append(kw)
        cb(f'{kw["task_type"][0]}{len(self.sent):04d}')

    def persist(self, kind, row):
        """DB 에 남기는 행을 모은다."""
        self.saved.append((kind, dict(row)))

    def log(self, *a, **k):
        """기록은 보지 않는다."""


def _ordered():
    """조리 중인 음식 하나가 있는 매장."""
    io = _Io()
    rest = Restaurant(io, tables={})
    rest.orders[1] = dict(id=1, visit=1, table=1, items=[1], state='ORDERED',
                          created=0.0, completed=None)
    rest.items[1] = dict(id=1, order=1, menu='FRIED', state='COOKING',
                         cook_task='C0001', serve_task='', hold_from='',
                         ready=None, delivered=None)
    rest._save_item = rest._save_order = lambda row: None

    def event(ty, state):
        rest.on_task_event(dict(
            task_id=f'{ty[0]}0001', task_type=ty, state=state, robot_id='',
            visit_id=1, order_id=1, item_id=1, table_id=1, reason=''))
        return rest.items[1]['state']
    return io, rest, event


def test_serve_is_submitted_once():
    """미리 알림에 서빙을 만들면 완성 때 또 만들지 않는다."""
    io, rest, event = _ordered()
    assert event('COOK', 'READY_SOON') == 'COOKING'
    assert event('COOK', 'READY') == 'READY'
    assert [k['task_type'] for k in io.sent] == ['SERVE']
    assert not [r for _, r in io.saved if r.get('state') == 'READY_SOON']


def test_without_the_notice_serve_is_made_when_ready():
    """미리 알림이 없으면(기본) 전처럼 완성 때 만든다."""
    io, rest, event = _ordered()
    event('COOK', 'READY')
    assert len(io.sent) == 1


@pytest.mark.parametrize('how', ['cancel', 'reject'])
def test_lost_early_serve_is_made_again_when_ready(how):
    """먼저 만든 서빙이 취소·거절되면 음식은 그대로 두고 완성 때 만든다."""
    io, rest, event = _ordered()
    event('COOK', 'READY_SOON')
    if how == 'cancel':
        assert event('SERVE', 'CANCELED') == 'COOKING'
    else:
        rest.on_task_rejected(io.sent[0], 'no robot')
        assert not rest.incidents and not rest.task_retry
    assert event('COOK', 'READY') == 'READY'
    assert len(io.sent) == 2


def test_hold_of_both_tasks_ends_in_the_right_state():
    """먼저 보낸 서빙이 보류된 채 완성되면, 재개 뒤 READY 가 된다."""
    io, rest, event = _ordered()
    event('COOK', 'READY_SOON')
    assert event('SERVE', 'SUSPENDED') == 'ON_HOLD'
    assert event('COOK', 'READY') == 'ON_HOLD'
    assert event('SERVE', 'RESUMED') == 'READY'
    assert len(io.sent) == 1
