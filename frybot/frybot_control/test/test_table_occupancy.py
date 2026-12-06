"""TABLE_OCCUPANCY 사람 없음 확인(occupancy_gate) 시험.

[수정 2026-12-02] 신규. 손님이 이용 종료를 누른 뒤 식기 회수(COLLECT)
요청 전(확인 ①)과 테이블을 비우기 전(확인 ②)에 자리 점유 카메라의 '사람
없음'(occupied_seats == 0)을 확인하는지 본다. ROS 없이 Restaurant 만 쓴다.
"""
import pytest

from frybot_control.restaurant import Restaurant, RestaurantIO

pytestmark = pytest.mark.usefixtures('v06b_map_env')

VALID = 5.0


class _IO(RestaurantIO):
    """임무 요청과 실행 로그를 모아 두는 RestaurantIO 대역."""

    def __init__(self):
        self.tasks = []
        self.logs = []

    def submit_task(self, cb, **kw):
        """임무 요청을 기록만 한다."""
        self.tasks.append(kw)

    def fleet_command(self, cmd, target, arg=''):
        """관제 명령은 버린다."""

    def log(self, event, **f):
        """(이벤트 이름, 열 값)을 기록한다."""
        self.logs.append((event, f))

    def persist(self, table, row):
        """저장은 버린다."""

    def collects(self):
        """COLLECT 임무 요청 목록."""
        return [t for t in self.tasks if t['task_type'] == 'COLLECT']

    def events(self, name):
        """이름이 name 인 로그의 열 값 목록."""
        return [f for e, f in self.logs if e == name]


def _ev(task_type, state, **kw):
    """TaskEvent dict 를 만든다(빠진 필드는 빈 값)."""
    e = dict(task_id='T', task_type=task_type, state=state, robot_id='pinky1',
             visit_id=0, order_id=0, item_id=0, table_id=0)
    e.update(kw)
    return e


def _rest(gate=True):
    """테이블 1(4인석), 2(2인석)인 매장."""
    io = _IO()
    r = Restaurant(io, tables={1: {'seats': 4}, 2: {'seats': 2}},
                   occupancy_gate=gate, occupancy_valid_sec=VALID)
    r.now = 100.0
    return r, io


def _seat(r, party=4):
    """접수하고 착석(GUIDE ARRIVED)시킨 뒤 (방문, 테이블) 번호를 돌려준다."""
    ok, vid, tid, _ = r.check_in(party)
    assert ok
    r.on_task_event(_ev('GUIDE', 'ARRIVED', visit_id=vid, table_id=tid))
    # [수정 2026-12-05] 착석 확인(편집장 요청): 도착 뒤 관리자 착석 확인
    assert r.admin('SEAT_CONFIRM', str(tid))[0]
    assert r.tables[tid]['state'] == 'IN_USE'
    return vid, tid


def _deliver(r, io, tid):
    """음식 한 접시를 주문하고 전달까지 끝낸다(식기 회수가 필요해짐)."""
    ok, oid, _ = r.place_order(tid, [('FRIED', 1)])
    assert ok
    iid = r.orders[oid]['items'][0]
    r.on_task_event(_ev('COOK', 'READY', order_id=oid, item_id=iid, table_id=tid))
    r.on_task_event(_ev('SERVE', 'DELIVERED', order_id=oid, item_id=iid, table_id=tid))
    assert r.can_end_use(tid)


def _used_table(r, io):
    """음식이 전달된 착석 테이블 번호."""
    _, tid = _seat(r)
    _deliver(r, io, tid)
    return tid


def test_recent_empty_collects_immediately():
    """종료 2초 전 '없음'이 있으면 end_use 에서 바로 COLLECT 요청."""
    r, io = _rest()
    tid = _used_table(r, io)
    r.on_table_occupancy(tid, 4, 0)
    r.now += 2.0
    ok, _ = r.end_use(tid)
    assert ok
    assert r.tables[tid]['state'] == 'COLLECTING'
    assert len(io.collects()) == 1
    assert io.events('WAIT_EMPTY') == []


@pytest.mark.parametrize('occupied', [2, None])
def test_occupied_or_unseen_waits_then_collects(occupied):
    """'있음' 또는 관측 없음이면 대기, '없음'이 오면 그때 COLLECT 요청."""
    r, io = _rest()
    tid = _used_table(r, io)
    if occupied is not None:
        r.on_table_occupancy(tid, 4, occupied)
    r.end_use(tid)
    assert r.tables[tid]['state'] == 'WAIT_EMPTY_COLLECT'
    assert io.collects() == []
    assert io.events('WAIT_EMPTY')[-1]['result'] == 'WAIT_EMPTY_COLLECT'
    r.now += 30.0
    assert r.on_table_occupancy(tid, 4, 1) is None              # still occupied
    assert io.collects() == []
    assert r.on_table_occupancy(tid, 4, 0) == 'COLLECTING'
    assert r.tables[tid]['state'] == 'COLLECTING'
    assert len(io.collects()) == 1
    assert io.collects()[0]['visit_id'] == r.tables[tid]['visit']
    assert io.events('EMPTY_CONFIRMED')[-1]['result'] == 'COLLECTING'


def test_stale_empty_does_not_pass_and_tick_never_releases():
    """6초 지난 '없음'은 근거가 안 되고, 관측이 없으면 tick 이 1시간 돌아도 대기."""
    r, io = _rest()
    tid = _used_table(r, io)
    r.on_table_occupancy(tid, 4, 0)
    r.now += VALID + 1.0
    r.end_use(tid)
    assert r.tables[tid]['state'] == 'WAIT_EMPTY_COLLECT'
    start = r.now
    for k in range(1, 3601):
        r.tick(start + k)
    assert r.tables[tid]['state'] == 'WAIT_EMPTY_COLLECT'
    assert io.collects() == []


def test_returned_waits_for_empty_before_available():
    """회수 완료(RETURNED) 때 '있음'이면 AVAILABLE 안 됨, '없음' 뒤 AVAILABLE."""
    r, io = _rest()
    tid = _used_table(r, io)
    vid = r.tables[tid]['visit']
    r.on_table_occupancy(tid, 4, 0)
    r.end_use(tid)
    assert r.tables[tid]['state'] == 'COLLECTING'
    r.now += 60.0
    r.on_table_occupancy(tid, 4, 1)
    r.on_task_event(_ev('COLLECT', 'RETURNED', table_id=tid))
    assert r.tables[tid]['state'] == 'WAIT_EMPTY_RELEASE'
    assert io.events('WAIT_EMPTY')[-1]['result'] == 'WAIT_EMPTY_RELEASE'
    assert r.on_table_occupancy(tid, 4, 0) == 'AVAILABLE'
    assert r.tables[tid]['state'] == 'AVAILABLE'
    confirmed = io.events('EMPTY_CONFIRMED')[-1]
    assert confirmed['visit_id'] == vid and confirmed['result'] == 'AVAILABLE'


def test_no_dishes_end_use_paths():
    """식기 없는 종료: 최근 '없음'이면 바로 비우고, 아니면 확인 뒤 비움."""
    r, io = _rest()
    _, tid = _seat(r)
    r.on_table_occupancy(tid, 4, 0)
    r.end_use(tid)
    assert r.tables[tid]['state'] == 'AVAILABLE'
    _, tid = _seat(r)
    r.now += VALID + 1.0
    r.end_use(tid)
    assert r.tables[tid]['state'] == 'WAIT_EMPTY_RELEASE'
    r.on_table_occupancy(tid, 4, 0)
    assert r.tables[tid]['state'] == 'AVAILABLE'
    assert io.collects() == []


@pytest.mark.parametrize('state', ['WAIT_EMPTY_COLLECT', 'WAIT_EMPTY_RELEASE'])
def test_admin_force_release(state):
    """관리자 SET_TABLE AVAILABLE 로 대기 상태를 풀고, 뒤늦은 '없음'은 영향 없음."""
    r, io = _rest()
    if state == 'WAIT_EMPTY_COLLECT':
        tid = _used_table(r, io)
    else:
        _, tid = _seat(r)
    r.end_use(tid)
    assert r.tables[tid]['state'] == state
    ok, _ = r.admin('SET_TABLE', str(tid), 'AVAILABLE')
    assert ok and r.tables[tid]['state'] == 'AVAILABLE'
    assert io.events('EMPTY_OVERRIDE')[-1]['result'] == 'ADMIN'
    assert r.on_table_occupancy(tid, 4, 0) is None
    assert io.collects() == []


@pytest.mark.parametrize('args', [
    (0, 4, 0), (7, 4, 0), (1, 4, -1), (1, 0, 0),
    (True, 4, 0), (1, True, 0), (1, 4, False),
    ('1', 4, 0), (1, '4', 0), (1, 4, '0'), (1.0, 4, 0), (1, 4, 0.0), (None, 4, 0),
])
def test_invalid_input_rejected(args):
    """타입·범위가 잘못되면 ValueError, 상태와 관측은 그대로."""
    r, io = _rest()
    _, tid = _seat(r)
    r.end_use(tid)
    before = r.tables[tid]['state']
    with pytest.raises(ValueError):
        r.on_table_occupancy(*args)
    assert r.tables[tid]['state'] == before
    assert r.occupancy == {}


def test_unconfigured_table_ignored():
    """1~6 안이지만 매장에 없는 테이블(3)은 오류 없이 무시."""
    r, io = _rest()
    assert r.on_table_occupancy(3, 4, 0) is None
    assert r.occupancy == {}


def test_gate_off_keeps_old_behavior():
    """occupancy_gate 기본(꺼짐): 관측 없이도 바로 COLLECTING, RETURNED 뒤 AVAILABLE."""
    r, io = _rest(gate=False)
    tid = _used_table(r, io)
    r.end_use(tid)
    assert r.tables[tid]['state'] == 'COLLECTING'
    assert len(io.collects()) == 1
    r.on_task_event(_ev('COLLECT', 'RETURNED', table_id=tid))
    assert r.tables[tid]['state'] == 'AVAILABLE'
    assert io.events('WAIT_EMPTY') == []
    assert Restaurant(_IO(), tables={}).occupancy_gate is False


def test_snapshot_shows_wait_state_and_occupancy():
    """스냅샷에 대기 상태와 마지막 관측(occupied, age)이 보임."""
    r, io = _rest()
    tid = _used_table(r, io)
    r.on_table_occupancy(tid, 4, 2)
    r.now += 3.0
    r.end_use(tid)
    row = next(t for t in r.snapshot()['tables'] if t['id'] == tid)
    assert row['state'] == 'WAIT_EMPTY_COLLECT'
    assert row['occupancy'] == {'occupied': 2, 'age': 3.0}
    other = next(t for t in r.snapshot()['tables'] if t['id'] != tid)
    assert other['occupancy'] is None
