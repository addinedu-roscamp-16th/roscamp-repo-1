"""관제가 임무를 거절하면 업무 상태를 정리하는지 시험(A-6, R16-10).

[수정 2026-12-05] 작업 지시 28 10.5 신규. 수정 전에는 central_control 이
오류 로그만 남겨 방문 ASSIGNED·음식 QUEUED/READY·테이블 COLLECTING 에
머물렀다.
"""
import pytest

from frybot_control.offline_bench import SCENARIOS
from frybot_control.offline_bench import OfflineWorld
from frybot_control.restaurant import TASK_RETRY_SEC
from frybot_control.restaurant import Restaurant
from frybot_control.restaurant import RestaurantIO


class _IO(RestaurantIO):
    """종류별로 거절할 수 있는 RestaurantIO 대역."""

    def __init__(self) -> None:
        self.rest = None
        self.reject = set()          # 거절할 임무 종류
        self.tasks, self.logs, self.cmds = [], [], []

    def submit_task(self, cb, **kw):
        """reject 에 든 종류는 거절을 돌려주고, 아니면 번호를 준다."""
        if kw['task_type'] in self.reject:
            self.rest.on_task_rejected(dict(kw), 'no robot', cb)
            return
        self.tasks.append(kw)
        cb(f"{kw['task_type'][0]}{len(self.tasks):04d}")

    def fleet_command(self, cmd, target, arg=''):
        """명령을 모은다."""
        self.cmds.append((cmd, target, arg))

    def log(self, event, **f):
        """기록을 모은다."""
        self.logs.append((event, f))

    def persist(self, table, row):
        """저장은 버린다."""


def _store(reject=()):
    io = _IO()
    r = Restaurant(io, tables={1: {'seats': 2}, 2: {'seats': 2}})
    io.rest, io.reject = r, set(reject)
    r.now = 100.0
    return r, io


def _ev(task_id, ty, st, **kw):
    e = dict(task_id=task_id, task_type=ty, state=st, robot_id='pinky1',
             visit_id=0, order_id=0, item_id=0, table_id=0)
    e.update(kw)
    return e


def _seat(r, io):
    ok, vid, tid, _ = r.check_in(2)
    assert ok
    r.on_task_event(_ev('G0001', 'GUIDE', 'ARRIVED', visit_id=vid,
                        table_id=tid))
    # [수정 2026-12-05] 착석 확인(편집장 요청): 도착 뒤 관리자 착석 확인
    assert r.admin('SEAT_CONFIRM', str(tid))[0]
    return vid, tid


def _alarms(r):
    return [i for i in r.incidents if i['reason'] == 'TASK_REJECTED']


def test_guide_rejected_frees_table():
    """GUIDE 거절: 방문 GUIDE_FAILED, 테이블 반환, 알람."""
    r, io = _store(reject={'GUIDE'})
    ok, vid, tid, _ = r.check_in(2)
    assert r.visits[vid]['state'] == 'GUIDE_FAILED'
    assert r.tables[tid]['state'] == 'AVAILABLE'
    assert len(_alarms(r)) == 1
    assert ('TASK_REJECT', 'GUIDE') in [(e, f.get('result'))
                                        for e, f in io.logs]
    ok2, vid2, tid2, _ = r.check_in(2)       # 테이블을 다시 쓸 수 있음
    assert tid2 == tid


def test_cook_rejected_cancels_item():
    """COOK 거절: 음식 CANCELED, 주문 정리, 이용 종료 가능."""
    r, io = _store()
    vid, tid = _seat(r, io)
    io.reject = {'COOK'}
    ok, oid, _ = r.place_order(tid, [('FRIED', 1)])
    assert ok
    it = r.items[r.orders[oid]['items'][0]]
    assert it['state'] == 'CANCELED'
    assert r.can_end_use(tid)
    assert len(_alarms(r)) == 1


def test_serve_rejected_retries_until_accepted():
    """SERVE 거절: READY 유지, 30초마다 재요청, 알람 한 번, 받으면 해결."""
    r, io = _store()
    vid, tid = _seat(r, io)
    ok, oid, _ = r.place_order(tid, [('FRIED', 1)])
    iid = r.orders[oid]['items'][0]
    io.reject = {'SERVE'}
    r.on_task_event(_ev('C0001', 'COOK', 'READY', visit_id=vid,
                        order_id=oid, item_id=iid, table_id=tid))
    it = r.items[iid]
    assert it['state'] == 'READY' and not it['serve_task']
    for _ in range(3):                        # 거절이 이어져도 알람은 한 번
        r.tick(r.now + TASK_RETRY_SEC + 0.1)
    assert len(_alarms(r)) == 1 and not _alarms(r)[0]['resolved']
    io.reject = set()                         # 서빙 로봇이 돌아옴
    r.tick(r.now + TASK_RETRY_SEC + 0.1)
    assert it['serve_task'].startswith('S')
    assert _alarms(r)[0]['resolved'] == 'ACCEPTED'
    r.tick(r.now + TASK_RETRY_SEC + 0.1)      # 더 보내지 않음
    assert sum(t['task_type'] == 'SERVE' for t in io.tasks) == 1


def test_collect_rejected_retries_and_admin_release_stops_it():
    """COLLECT 거절: COLLECTING 유지 + 재요청, 관리자가 풀면 재요청 멈춤."""
    r, io = _store()
    vid, tid = _seat(r, io)
    ok, oid, _ = r.place_order(tid, [('FRIED', 1)])
    iid = r.orders[oid]['items'][0]
    r.on_task_event(_ev('S0002', 'SERVE', 'DELIVERED', visit_id=vid,
                        order_id=oid, item_id=iid, table_id=tid))
    io.reject = {'COLLECT'}
    ok, _ = r.end_use(tid, 'TABLET')
    assert ok and r.tables[tid]['state'] == 'COLLECTING'
    assert len(r.task_retry) == 1 and len(_alarms(r)) == 1
    ok, _ = r.admin('SET_TABLE', str(tid), 'AVAILABLE')
    assert ok and r.tables[tid]['state'] == 'AVAILABLE'
    r.tick(r.now + TASK_RETRY_SEC + 0.1)
    assert not r.task_retry
    assert not [t for t in io.tasks if t['task_type'] == 'COLLECT']
    assert _alarms(r)[0]['resolved'] == 'CANCELED'


def test_retable_refused_releases_new_table():
    """SET_GUIDE_TABLE 거절: 새로 잡은 테이블을 놓고 FAIL 기록·알람."""
    r, io = _store()
    ok, vid, tid, _ = r.check_in(2)
    v = r.visits[vid]
    other = 2 if tid == 1 else 1
    r.tables[other].update(state='ASSIGNED', visit=vid)
    v['retable'] = (tid, other)
    r.on_command_refused('SET_GUIDE_TABLE', v['guide_task'], str(other),
                         'already guiding')
    assert v['retable'] is None
    assert r.tables[other]['state'] == 'AVAILABLE'
    assert ('GUIDE_RETABLE', 'FAIL') in [(e, f.get('result'))
                                         for e, f in io.logs]


# [수정 2026-12-05] 작업 지시 28 10.7: 가상 매장(proto) 기준 시험이라 셸이나
# 앞 시험의 FRYBOT_MAP_ID 에 영향받지 않게 시험 동안 지움
def test_offline_world_serve_rejected_does_not_crash(
        monkeypatch: pytest.MonkeyPatch):
    """모의 관제에서 서빙 로봇이 없으면(T-47) 벤치가 멈추지 않고 재요청."""
    monkeypatch.delenv('FRYBOT_MAP_ID', raising=False)
    w = OfflineWorld('min_cost_eta_rh', 'sipp', SCENARIOS['normal'][:1],
                     robots=3)
    w.core.serving_robots = {'pinky9'}       # 관제에 없는 로봇만
    while w.t < 400 and not _alarms(w.rest):
        w.step()
    assert _alarms(w.rest)
    assert _alarms(w.rest)[0]['type'] in ('SERVE',)
    assert any(it['state'] == 'READY' for it in w.rest.items.values())
