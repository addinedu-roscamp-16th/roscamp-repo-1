"""서빙 묶기: 같은 주문의 두 접시를 한 로봇이 함께 싣고 간다(작업 지시 99).

[수정 2026-12-23] 작업 지시 99: 신규. 관제 코어는 실기기와 같고 로봇·팔만
모의(MockFleet)다. 조리는 COOK 임무를 직접 만들고, 조리가 끝나면 매장처럼
그 접시의 SERVE 를 요청한다(restaurant._submit_serve 와 같은 인자).
"""
import pytest

from frybot_control.fleet_core import Task
from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel

# 배정(ASSIGNED) 뒤 접시마다 나가야 하는 임무 이벤트
FLOW = ['LOADED', 'SERVING', 'DELIVERED', 'DONE']


class _World(MockFleet):
    """팔 작업 인자와 보낸 경로를 남기는 모의 함대."""

    def __init__(self, n: int = 3, tray: int | None = 2, **core):
        """로봇 n 대(pinky1..n)를 홈에 두고 시작한다(tray None = 인자 없음)."""
        self.jobs, self.routes = [], []
        if tray is not None:
            core['tray_capacity'] = tray
        super().__init__([f'pinky{i + 1}' for i in range(n)],
                         TimeModel('ideal', 0.08), dt=0.1, pv_base=0,
                         scheduler='min_cost_eta_rh', planner='ccbs', **core)
        self.run(1.0)

    def arm_job(self, arm_id, task_id, job, duration, params):
        """보낸 팔 작업과 인자를 남긴다."""
        self.jobs.append((self.t, arm_id, task_id, job, dict(params)))
        super().arm_job(arm_id, task_id, job, duration, params)

    def send_route(self, robot_id, task_id, plan_version, mode, visit_id,
                   steps):
        """보낸 경로를 남긴다."""
        self.routes.append((self.t, robot_id, task_id,
                            [s.node for s in steps]))
        super().send_route(robot_id, task_id, plan_version, mode, visit_id,
                           steps)

    def order(self, oid: int, n: int, table: int = 1,
              menu: str = 'FRIED') -> list:
        """주문 oid 의 접시 n 개를 조리 중(COOK IN_PROGRESS)으로 만든다."""
        out = []
        for i in range(n):
            c = Task(f'C{oid}{i}', 'COOK', order_id=oid,
                     item_id=oid * 10 + i, table_id=table, menu=menu,
                     state='IN_PROGRESS')
            self.core.tasks[c.id] = c
            out.append(c)
        return out

    def ready(self, c: Task) -> Task:
        """조리 완료: 매장이 그 접시의 SERVE 를 요청한다."""
        c.state, c.finished_at = 'DONE', self.core.now
        tid = self.core.submit_task('SERVE', order_id=c.order_id,
                                    item_id=c.item_id, table_id=c.table_id,
                                    menu=c.menu)
        return self.core.tasks[tid]

    def run(self, sec: float) -> None:
        """sec 초 돌린다."""
        end = self.t + sec
        while self.t < end - 1e-9:
            self.step()

    def until(self, cond, limit: float = 400.0) -> None:
        """cond() 가 참이 될 때까지 돌린다."""
        end = self.t + limit
        while not cond():
            assert self.t < end, '시간 초과'
            self.step()

    def logs(self, event: str) -> list:
        """관제 기록 중 event."""
        return [e for e in self.events if e['event'] == event]

    def states(self, t: Task) -> list:
        """임무 t 에 대해 나간 임무 이벤트(순서대로)."""
        return [e['state'] for e in self.task_events
                if e.get('task_id') == t.id]

    def flow(self, t: Task) -> list:
        """임무 이벤트에서 배정(재배정 비교로 여러 번 날 수 있음)을 뺀 것."""
        return [s for s in self.states(t) if s != 'ASSIGNED']

    def loaded(self, t: Task) -> bool:
        """t 가 실렸는지."""
        return 'LOADED' in self.states(t)

    def table_trips(self, rid: str) -> list:
        """rid 의 테이블 방문(연달아 보낸 UNLOAD 묶음마다 하나)."""
        trips, prev = [], ''
        for _, arm, tid, job, _p in self.jobs:
            if arm != rid:
                continue
            if job == 'UNLOAD':
                if prev != 'UNLOAD':
                    trips.append([])
                trips[-1].append(tid)
            prev = job
        return trips


@pytest.fixture(autouse=True)
def _virtual_store(monkeypatch):
    """가상 매장 도면(대기 줄 없음)."""
    monkeypatch.delenv('FRYBOT_MAP_ID', raising=False)


def _loaded_and_waiting(w: _World, c1: Task) -> Task:
    """첫 접시를 내고, 그 로봇이 싣고 조리대에서 기다릴 때까지 돌린다."""
    s1 = w.ready(c1)
    w.until(lambda: w.loaded(s1))
    w.run(1.0)
    return s1


def test_two_dishes_one_robot_one_trip():
    """두 접시가 한 로봇·한 번의 테이블 이동으로, 이벤트는 접시별로."""
    w = _World()
    c1, c2 = w.order(1, 2)
    s1 = _loaded_and_waiting(w, c1)
    r = w.core.robots[s1.robot_id]
    assert r.bundle_since is not None and not r.route
    assert w.logs('BUNDLE_WAIT')
    w.run(20.0)  # 둘째 접시 조리 중: 서서 기다림
    assert r.task is s1 and r.node == w.core._pickup_of(s1)
    s2 = w.ready(c2)
    w.until(lambda: s1.state == 'DONE' and s2.state == 'DONE')
    assert s2.robot_id == s1.robot_id
    for t in (s1, s2):
        assert w.flow(t) == FLOW, (t.id, w.states(t))
        assert w.states(t)[0] == 'ASSIGNED'
    assert len(w.table_trips(r.id)) == 1
    joins = w.logs('BUNDLE_JOIN')
    assert len(joins) == 1 and joins[0]['task_id'] == s2.id
    assert w.logs('BUNDLE_GO')[-1]['result'] == 'full'
    # 다른 로봇은 둘째 접시를 맡지 않음(배정 기록은 bundle 하나)
    assigns = [e for e in w.logs('TASK_ASSIGN') if e['task_id'] == s2.id]
    assert [e['result'] for e in assigns] == ['bundle']


def test_tray_slot_in_load_and_unload():
    """LOAD·UNLOAD 의 params 에 쟁반 칸(1, 2)이 실린다."""
    w = _World()
    c1, c2 = w.order(1, 2)
    s1 = _loaded_and_waiting(w, c1)
    s2 = w.ready(c2)
    w.until(lambda: s1.state == 'DONE' and s2.state == 'DONE')
    slots = {(tid, job): p.get('tray_slot') for _, _, tid, job, p in w.jobs}
    assert slots == {(s1.id, 'LOAD'): 1, (s2.id, 'LOAD'): 2,
                     (s1.id, 'UNLOAD'): 1, (s2.id, 'UNLOAD'): 2}


def test_both_ready_on_arrival_loads_both_without_waiting():
    """조리대에 닿았을 때 두 접시가 다 나와 있으면 기다리지 않고 둘 다."""
    w = _World()
    c1, c2 = w.order(1, 2)
    s1, s2 = w.ready(c1), w.ready(c2)
    w.until(lambda: s1.state == 'DONE' and s2.state == 'DONE')
    assert s1.robot_id == s2.robot_id
    assert not w.logs('BUNDLE_WAIT')
    go = w.logs('BUNDLE_GO')
    assert len(go) == 1 and go[0]['result'] == 'full'
    # 기다린 시간 = 둘째 접시를 싣는 시간(모의 LOAD 3초)뿐
    assert float(go[0]['reason'].split('waited=')[1]) <= 3.5
    assert len(w.table_trips(s1.robot_id)) == 1


# [수정 2026-12-23] 작업 지시 99 보충 2: 시간 초과 출발이 없어져
# test_timeout_goes_alone_and_rest_is_served_normally(300초 뒤 혼자 출발)를
# 아래 시험(제한 없이 기다림)으로 바꿈
def test_no_timeout_waits_until_the_rest_is_loaded():
    """시간 제한 없이 같은 주문 남은 접시를 다 실어야 출발."""
    w = _World()
    c1, c2 = w.order(1, 2)
    s1 = _loaded_and_waiting(w, c1)
    assert not hasattr(w.core, 'bundle_wait_sec')
    w.run(700.0)
    r = w.core.robots[s1.robot_id]
    assert not w.logs('BUNDLE_GO') and r.task is s1 and not r.route
    s2 = w.ready(c2)
    w.until(lambda: s1.state == 'DONE' and s2.state == 'DONE')
    assert w.logs('BUNDLE_GO')[-1]['result'] == 'full'
    assert s2.robot_id == r.id and len(w.table_trips(r.id)) == 1


# [수정 2026-12-23] 작업 지시 99 보충 2: 조리 보류는 출발 사유가 아님
# (예전 test_cook_hold_or_cancel_ends_the_wait 의 SUSPENDED 경우를 바꿈)
def test_cook_canceled_ends_the_wait():
    """기다리는 중 남은 접시의 조리가 취소되면 실은 것만 들고 출발."""
    w = _World()
    c1, c2 = w.order(1, 2)
    s1 = _loaded_and_waiting(w, c1)
    w.run(5.0)
    c2.state = 'CANCELED'
    w.run(0.5)
    assert w.logs('BUNDLE_GO')[-1]['result'] == 'cook_canceled'
    w.until(lambda: s1.state == 'DONE')
    assert w.flow(s1) == FLOW


def test_cook_suspended_keeps_waiting_with_one_alarm():
    """조리 보류: 출발하지 않고 관리자 알람 한 번, 재개되면 함께 출발."""
    w = _World()
    c1, c2 = w.order(1, 2)
    s1 = _loaded_and_waiting(w, c1)
    r = w.core.robots[s1.robot_id]
    c2.state, c2.reason = 'SUSPENDED', 'ARM_TIMEOUT'
    w.run(60.0)
    assert not w.logs('BUNDLE_GO')
    alerts = [e for e in w.logs('ALERT')
              if e['reason'].startswith('BUNDLE_STUCK')]
    assert [e['reason'] for e in alerts] == ['BUNDLE_STUCK COOK_SUSPENDED']
    assert 'BUNDLE_STUCK' in r.fault_since
    snap = w.core.snapshot()
    me = next(x for x in snap['robots'] if x['id'] == r.id)
    assert me['bundle_stuck'] == 'COOK_SUSPENDED'
    c2.state = 'IN_PROGRESS'
    w.run(1.0)
    assert 'BUNDLE_STUCK' not in r.fault_since
    s2 = w.ready(c2)
    w.until(lambda: s1.state == 'DONE' and s2.state == 'DONE')
    assert s2.robot_id == r.id
    assert w.logs('BUNDLE_GO')[-1]['result'] == 'full'


def test_serve_canceled_before_load_ends_the_wait():
    """남은 접시의 SERVE 가 싣기 전에 취소되면 기다리지 않음."""
    w = _World()
    c1, c2 = w.order(1, 2)
    s1 = _loaded_and_waiting(w, c1)
    c2.state = 'DONE'
    c2.finished_at = w.core.now - 60  # 서빙 요청 여유 지남
    s2 = w.core.tasks[w.core.submit_task(
        'SERVE', order_id=1, item_id=c2.item_id, table_id=1, menu='FRIED')]
    s2.state = 'CANCELED'
    w.run(0.5)
    assert w.logs('BUNDLE_GO')[-1]['result'] == 'serve_canceled'
    w.until(lambda: s1.state == 'DONE')


def _bundled_pair(w: _World) -> tuple:
    """두 접시를 묶어 싣고 테이블로 가기 시작할 때까지."""
    c1, c2 = w.order(1, 2)
    s1 = _loaded_and_waiting(w, c1)
    s2 = w.ready(c2)
    r = w.core.robots[s1.robot_id]
    w.until(lambda: 'SERVING' in w.states(r.task))
    return s1, s2, r


def test_cancel_while_second_is_loading():
    """둘째 접시를 싣는 중 그 접시를 취소: 첫 접시만 들고 감."""
    w = _World()
    c1, c2 = w.order(1, 2)
    s1 = _loaded_and_waiting(w, c1)
    s2 = w.ready(c2)
    r = w.core.robots[s1.robot_id]
    w.until(lambda: r.arm_busy == 'LOAD' and r.task is s2)
    ok, msg = w.core.command('CANCEL_TASK', s2.id, 'test')
    assert ok, msg
    assert r.task is s1 and not r.riders
    w.until(lambda: s1.state == 'DONE')
    assert w.flow(s1) == FLOW and s2.state == 'CANCELED'
    assert 'LOADED' not in w.states(s2)
    drop = w.logs('BUNDLE_DROP')
    assert drop and drop[-1]['task_id'] == s2.id


def test_cancel_rider_while_driving():
    """테이블로 가는 중 함께 실은 접시를 취소: 남은 접시는 그대로 전달."""
    w = _World()
    s1, s2, r = _bundled_pair(w)
    rider = r.riders[0]
    head = r.task
    ok, msg = w.core.command('CANCEL_TASK', rider.id, 'test')
    assert ok, msg
    assert r.task is head and not r.riders
    w.until(lambda: head.state == 'DONE')
    assert rider.state == 'CANCELED'
    assert 'DELIVERED' not in w.states(rider)
    assert not [j for j in w.jobs if j[2] == rider.id and j[3] == 'UNLOAD']
    assert len(w.table_trips(r.id)) == 1


def test_cancel_head_while_driving_keeps_route():
    """테이블로 가는 중 지금 임무를 취소: 함께 실은 접시가 같은 길로 감."""
    w = _World()
    s1, s2, r = _bundled_pair(w)
    head, rider = r.task, r.riders[0]
    pv = r.plan_version
    ok, msg = w.core.command('CANCEL_TASK', head.id, 'test')
    assert ok, msg
    assert r.task is rider and r.plan_version == pv and r.route
    w.until(lambda: rider.state == 'DONE')
    assert w.flow(rider) == FLOW
    assert len(w.table_trips(r.id)) == 1


@pytest.mark.parametrize('how', ['one', 'all'])
def test_estop_and_resume_keep_both(how):
    """비상 정지(한 대·전체)·재개: 두 접시가 함께 보류·재개되고 전달."""
    w = _World()
    s1, s2, r = _bundled_pair(w)
    ok, _ = w.core.command('ESTOP', r.id if how == 'one' else 'ALL', 't')
    assert ok
    assert s1.state == s2.state == 'SUSPENDED'
    assert s1.reason == s2.reason == 'E_STOP'
    w.run(2.0)
    ok, msg = w.core.command('RESUME', r.id if how == 'one' else 'ALL')
    assert ok, msg
    w.run(0.5)
    assert s1.state == s2.state == 'IN_PROGRESS'
    w.until(lambda: s1.state == 'DONE' and s2.state == 'DONE')
    for t in (s1, s2):
        assert w.flow(t) == ['LOADED', 'SERVING', 'SUSPENDED', 'RESUMED',
                             'DELIVERED', 'DONE'], (t.id, w.states(t))
    assert s1.robot_id == s2.robot_id == r.id


def test_retry_rider_id_resumes_the_robot():
    """보류 뒤 함께 실은 임무 번호로 RETRY_TASK 해도 로봇이 재개된다."""
    w = _World()
    s1, s2, r = _bundled_pair(w)
    w.core._suspend(r.task, 'PLAN_FAIL')
    assert s1.state == s2.state == 'SUSPENDED'
    ok, msg = w.core.command('RETRY_TASK', r.riders[0].id)
    assert ok, msg
    assert s1.state == s2.state == 'IN_PROGRESS'
    w.until(lambda: s1.state == 'DONE' and s2.state == 'DONE')


def test_offline_suspends_both():
    """로봇이 오래 끊기면 두 접시 모두 OFFLINE 보류."""
    w = _World()
    s1, s2, r = _bundled_pair(w)
    r.last_status = -1e9
    w.core.robots[r.id].online = True
    report = w.report
    w.report = lambda bot: None if bot.id == r.id else report(bot)
    w.run(w.core.offline_hold + 2.0)
    assert s1.state == s2.state == 'SUSPENDED'
    assert s1.reason == s2.reason == 'OFFLINE'


def test_reassign_head_during_load_failure_keeps_loaded_dish():
    """둘째 접시 싣기가 실패해 보류·REASSIGN: 실은 첫 접시는 그 로봇이."""
    w = _World()
    c1, c2 = w.order(1, 2)
    s1 = _loaded_and_waiting(w, c1)
    s2 = w.ready(c2)
    r = w.core.robots[s1.robot_id]
    w.until(lambda: r.arm_busy == 'LOAD' and r.task is s2)
    w.arm = [a for a in w.arm if a[2] != s2.id]
    w.core.on_arm_result(r.id, s2.id, False, 'NO_POSE')
    assert s2.state == 'SUSPENDED' and s1.state == 'SUSPENDED'
    ok, msg = w.core.command('REASSIGN', s2.id)
    assert ok, msg
    assert r.task is s1 and not r.riders and s2.state == 'PENDING'
    ok, msg = w.core.command('RETRY_TASK', s1.id)
    assert ok, msg
    w.until(lambda: s1.state == 'DONE' and s2.state == 'DONE')
    assert s2.robot_id != '' and not w.logs('BUNDLE_JOIN')[1:]


def test_other_order_table_or_pickup_not_bundled():
    """다른 주문(같은 테이블 포함)·다른 받는 곳의 접시는 묶지 않음."""
    w = _World()
    (a,) = w.order(1, 1, table=1)
    (b,) = w.order(2, 1, table=1)        # 같은 테이블, 다른 주문
    (c,) = w.order(3, 1, table=2)        # 다른 테이블
    d, e = w.order(4, 2, table=3)
    e.menu = 'FRIED_RICE'                 # 같은 주문, 다른 받는 곳
    tasks = [w.ready(x) for x in (a, b, c, d, e)]
    w.until(lambda: all(t.state == 'DONE' for t in tasks), limit=900)
    assert not w.logs('BUNDLE_JOIN')
    for t in tasks:
        assert w.flow(t) == FLOW


def test_three_dishes_two_plus_one():
    """3접시 주문은 2 + 1."""
    w = _World()
    cs = w.order(1, 3)
    tasks = [w.ready(c) for c in cs]
    w.until(lambda: all(t.state == 'DONE' for t in tasks), limit=900)
    joins = w.logs('BUNDLE_JOIN')
    assert len(joins) == 1
    by_robot = {}
    for t in tasks:
        by_robot.setdefault(t.robot_id, []).append(t.id)
    trips = sorted(len(trip) for rid in by_robot
                   for trip in w.table_trips(rid))
    assert trips == [1, 2]  # 테이블 방문 두 번(1접시, 2접시)


def _scripted(tray: int | None) -> tuple:
    """같은 대본을 돌려 관제 기록과 팔 작업을 돌려준다."""
    w = _World(tray=tray)
    c1, c2 = w.order(1, 2)
    (c3,) = w.order(2, 1, table=2)
    s = [w.ready(c1)]
    w.run(30.0)
    s.append(w.ready(c3))
    w.run(30.0)
    s.append(w.ready(c2))
    w.until(lambda: all(t.state == 'DONE' for t in s), limit=900)
    return [(round(e['t'], 1), e['event'], e['robot_id'], e['task_id'],
             e['result'], e['reason']) for e in w.events], w.jobs


def test_capacity_one_is_the_same_as_before():
    """tray_capacity=1 이면 인자를 주지 않은 것과 기록·팔 작업이 같다."""
    a, jobs_a = _scripted(1)
    b, jobs_b = _scripted(None)
    assert a == b
    assert jobs_a == jobs_b
    assert all('tray_slot' not in p for *_, p in jobs_a)
    assert not [e for e in a if e[1].startswith('BUNDLE')]


# ---------------------------------------------------------------- v08 지도
class _V08(_World):
    """대기 줄이 있는 v08 지도(조리대 D1_STOP, 대기 자리 N1·N2)."""

    def __init__(self, *starts, **core):
        """starts: 로봇마다 출발 노드."""
        self._starts = starts
        super().__init__(len(starts), **core)

    def run(self, sec):
        """처음 한 번 로봇을 출발 노드에 놓는다."""
        if getattr(self, '_starts', None):
            starts, self._starts = self._starts, None
            for i, node in enumerate(starts):
                self.place(f'pinky{i + 1}', node)
        super().run(sec)


def test_v08_counter_turn_is_held_while_waiting(monkeypatch):
    """조리대에서 기다리는 동안 차례를 쥐고, 다른 로봇은 N1·N2 에서 기다림.

    대기를 오류로 치지 않음(보류·계획 실패 보류 없음).
    """
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v08')
    w = _V08('H1', 'A3')
    c1, c2 = w.order(1, 2, menu='FRIED')
    (o,) = w.order(2, 1, table=2, menu='FRIED')
    s1 = w.ready(c1)
    w.until(lambda: w.loaded(s1))
    r = w.core.robots[s1.robot_id]
    other = w.ready(o)
    w.run(60.0)
    assert w.core.cq.owner == r.id and r.bundle_since is not None
    o = w.core.robots[other.robot_id]
    assert o.node in ('N1', 'N2') and o.id in w.core.cq.arrived
    assert not w.loaded(other)
    assert not w.logs('TASK_SUSPEND') and not w.logs('PLAN_FAIL_SUSPEND')
    s2 = w.ready(c2)
    w.until(lambda: all(t.state == 'DONE' for t in (s1, s2, other)),
            limit=900)
    assert s1.robot_id == s2.robot_id
    assert not w.logs('TASK_SUSPEND')


def test_v08_takes_the_dish_from_a_robot_sent_early(monkeypatch):
    """먼저 보낸(serve_lead) 둘째 접시 서빙을 조리대의 로봇이 가져온다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v08')
    w = _V08('H1', 'H2', serve_lead_sec=30.0)
    c1, c2 = w.order(1, 2, menu='FRIED')
    s1 = w.ready(c1)
    w.until(lambda: w.loaded(s1))
    r = w.core.robots[s1.robot_id]
    other = next(o for o in w.core.robots.values() if o is not r)
    # 조리 중에 만든 서빙을 다른 로봇이 먼저 맡은 상황
    s2 = w.core.tasks[w.core.submit_task(
        'SERVE', order_id=1, item_id=c2.item_id, table_id=1, menu='FRIED')]
    s2.cook_id = c2.id
    w.core._assign(s2, other)
    w.run(10.0)
    assert s2.robot_id == other.id and not s2.carrying
    c2.state, c2.finished_at = 'DONE', w.core.now
    w.until(lambda: s1.state == 'DONE' and s2.state == 'DONE', limit=600)
    assert s2.robot_id == r.id
    take = w.logs('BUNDLE_TAKE')
    assert take and take[0]['robot_id'] == other.id


# ------------------------------------------- 실제 조리 공정(칸·자원 사용)
# [수정 2026-12-23] 작업 지시 99 보충 2·덧붙임: 신규. COOK 을 관제에
# 접수해 조리 공정(자원·받는 곳 칸)을 실제로 돌리고, 조리가 끝나면 매장처럼
# SERVE 를 요청한다
class _Kitchen(_World):
    """조리 공정을 돌리는 모의 함대(볶음밥 셀 작업 15초)."""

    def __init__(self, n: int = 3, **core):
        """로봇 n 대, cell_cook_sec 15초(실측 지도면 조리 팔 대역 켬)."""
        self.served = set()
        core.setdefault('cell_cook_sec', 15.0)
        core.setdefault('cooking', True)
        super().__init__(n, **core)

    def resume(self, c: Task) -> None:
        """보류된 COOK 을 다시 진행한다.

        RETRY_TASK 는 조리 팔 대기 자세 보고가 있어야 해서 모의에서는 상태만
        되돌림.
        """
        c.state, c.reason = 'IN_PROGRESS', ''

    def submit(self, oid: int, n: int, menu: str = 'FRIED_RICE',
               table: int = 1) -> list:
        """주문 oid 의 접시 n 개를 관제에 접수(COOK)한다."""
        out = []
        for i in range(n):
            tid = self.core.submit_task('COOK', order_id=oid,
                                        item_id=oid * 10 + i,
                                        table_id=table, menu=menu)
            out.append(self.core.tasks[tid])
        return out

    def step(self):
        """한 칸 진행 뒤 끝난 조리의 SERVE 를 요청한다."""
        super().step()
        for c in list(self.core.tasks.values()):
            if (c.type == 'COOK' and c.state == 'DONE'
                    and c.id not in self.served):
                self.served.add(c.id)
                self.core.submit_task('SERVE', order_id=c.order_id,
                                      item_id=c.item_id,
                                      table_id=c.table_id, menu=c.menu)

    def started(self) -> list:
        """조리를 시작한(COOKING) COOK 순서."""
        return [e['task_id'] for e in self.task_events
                if e.get('state') == 'COOKING']

    def serves(self) -> list:
        """SERVE 임무 전부."""
        return [t for t in self.core.tasks.values() if t.type == 'SERVE']


def _abc(tray):
    """주문 A(튀김 2)·B(볶음밥 1)·C(볶음밥 1)를 잇달아 접수한다.

    예전 규칙에서는 튀김 A1(오른팔·튀김기 140초) 동안 기다린 볶음밥이
    COOK_TWO_ARM_MAX_WAIT(120초)를 넘겨 맨 앞이 되어 A2 보다 먼저 시작함.
    """
    w = _Kitchen(tray=tray)
    a = w.submit(1, 2, menu='FRIED')
    w.run(1.0)
    b = w.submit(2, 1, table=2)
    w.run(1.0)
    c = w.submit(3, 1, table=3)
    return w, a, b, c


def test_same_order_cooks_in_a_row():
    """묶기 켬: 조리 시작 순서 A1, A2, B, C(다른 주문 끼어들기 없음)."""
    w, (a1, a2), (b,), (c,) = _abc(2)
    w.until(lambda: len(w.started()) == 4, limit=900)
    assert w.started() == [a1.id, a2.id, b.id, c.id]


# [수정 2026-12-23] 조리 주문 큐(마스터가 온 순서대로 조리) 반영: 묶기를
# 꺼도 볶음밥이 튀김 사이에 끼어들지 않음. 전 기대값은 A1, B, C, A2
def test_capacity_one_keeps_the_old_cook_order():
    """묶기 끔(tray 1): 들어온 순서 그대로 A1, A2, B, C(마스터 큐)."""
    w, (a1, a2), (b,), (c,) = _abc(None)
    w.until(lambda: len(w.started()) == 4, limit=900)
    assert w.started() == [a1.id, a2.id, b.id, c.id]


# [수정 2026-12-23] 조리 주문 큐 반영: 접수하면 바로 마스터 줄에 서므로
# 취소한 A2 도 시작 기록(COOKING)은 남음. 취소 뒤 접시가 나오지 않고
# B·C 는 끝까지 조리되는지를 봄. 전 기대값은 시작 순서 A1, B, C
def test_canceled_dish_is_skipped():
    """A 의 둘째가 줄 선 뒤 취소되면 접시 없이 끝나고 B·C 는 조리됨."""
    w, (a1, a2), (b,), (c,) = _abc(2)
    w.core.command('CANCEL_TASK', a2.id, 'test')
    w.until(lambda: b.state == 'DONE' and c.state == 'DONE', limit=900)
    assert w.started() == [a1.id, a2.id, b.id, c.id]
    assert a2.state == 'CANCELED'
    assert not any(s.item_id == a2.item_id for s in w.serves())


# [수정 2026-12-23] 신규: 줄에서 기다린 시간으로 ARM_TIMEOUT 이 나지 않는지
def test_queued_cook_does_not_time_out():
    """튀김 2 뒤에 줄 선 볶음밥 2가 보류 없이 끝까지 조리된다."""
    w, (a1, a2), (b,), (c,) = _abc(2)
    w.until(lambda: all(x.state == 'DONE' for x in (a1, a2, b, c)),
            limit=900)
    assert not w.logs('COOK_TIMEOUT')


def test_suspended_dish_is_skipped_then_goes_first():
    """A2 가 보류되면 건너뛰고(B 시작), 재개되면 기다리던 D 보다 먼저."""
    w = _Kitchen()
    a1, a2 = w.submit(1, 2, menu='FRIED')
    a2.state, a2.reason = 'SUSPENDED', 'ARM_TIMEOUT'
    w.run(1.0)
    (b,) = w.submit(2, 1, table=2)
    w.run(1.0)
    (d,) = w.submit(4, 1, menu='FRIED', table=3)
    w.until(lambda: b.id in w.started(), limit=300)
    assert w.started() == [a1.id, b.id]
    w.resume(a2)
    w.until(lambda: len(w.started()) == 4, limit=900)
    assert w.started() == [a1.id, b.id, a2.id, d.id]


def _jam(w, no_hold):
    """받는 곳 칸 맞물림 대본.

    A(볶음밥 2)의 둘째를 보류해 두고 첫 접시를 실은 로봇을 조리대에 세운 뒤
    다른 주문 B·C·D(볶음밥 1씩)를 받는다. 받는 곳 칸(3)이 다 찬 뒤 A2 를
    재시도한다. no_hold 면 칸 예약을 끈다(고치기 전 재현).
    """
    if no_hold:
        w.core._bundle_slot_hold = lambda: {}
    a1, a2 = w.submit(1, 2)
    a2.state, a2.reason = 'SUSPENDED', 'ARM_TIMEOUT'
    w.until(lambda: any(s.item_id == a1.item_id and w.loaded(s)
                        for s in w.serves()), limit=300)
    others = [w.submit(o, 1, table=o)[0] for o in (2, 3, 4)]
    w.run(200.0)
    return a1, a2, others


@pytest.mark.parametrize('map_id', ['', 'test_map_v07', 'test_map_v08'])
def test_slot_jam_reproduced_without_hold(monkeypatch, map_id):
    """칸 예약이 없으면 받는 곳 칸이 차서 서로 기다림(재현)."""
    if map_id:
        monkeypatch.setenv('FRYBOT_MAP_ID', map_id)
    w = _Kitchen()
    a1, a2, others = _jam(w, no_hold=True)
    assert w.core.slots['WOK_PICKUP'] == w.core.slot_cap
    w.resume(a2)
    w.run(600.0)
    assert a2.state == 'IN_PROGRESS' and a2.id not in w.started()
    stuck = [e['reason'] for e in w.logs('ALERT')
             if e['reason'].startswith('BUNDLE_STUCK')]
    assert stuck == ['BUNDLE_STUCK COOK_SUSPENDED']
    r = next(x for x in w.core.robots.values() if x.bundle_since)
    assert r.bundle_stuck == 'NO_SLOT'
    assert not any(s.state == 'DONE' for s in w.serves())


@pytest.mark.parametrize('map_id', ['', 'test_map_v07', 'test_map_v08'])
def test_slot_hold_prevents_the_jam(monkeypatch, map_id):
    """칸 예약: A2 몫 칸이 남아 재시도하면 함께 싣고, 모두 전달."""
    if map_id:
        monkeypatch.setenv('FRYBOT_MAP_ID', map_id)
    w = _Kitchen()
    a1, a2, others = _jam(w, no_hold=False)
    assert w.core.slots['WOK_PICKUP'] == w.core.slot_cap - 1
    assert others[-1].id not in w.started()  # D 는 칸을 못 잡고 기다림
    w.resume(a2)
    w.until(lambda: len(w.serves()) == 5
            and all(s.state == 'DONE' for s in w.serves()), limit=1500)
    a = [s for s in w.serves() if s.order_id == 1]
    assert a[0].robot_id == a[1].robot_id
    assert not w.logs('TASK_SUSPEND')
