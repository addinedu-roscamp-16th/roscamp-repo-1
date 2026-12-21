"""안내 도착 뒤 착석 확인 전에는 주문·조리를 받지 않는지 시험.

[수정 2026-12-05] 신규(편집장 요청, 3차 촬영 SEATED 16:38:24.719 → ORDER
16:38:25.268 → COOK_STEP 16:38:25.377). 안내 도착(GUIDE ARRIVED)만으로
테이블이 IN_USE 가 되어 자리 점유 0 인데도 주문과 COOK 이 나갔음. 이제
도착 뒤 받은 '사람 있음'이 occupancy_hold_sec 넘게 이어지거나 관리자
SEAT_CONFIRM 이 와야 IN_USE 가 되고, 그 뒤 주문(명시적 확정)에서만 COOK 을
요청하는지 본다. ROS 없이 Restaurant 만 쓴다.
"""
import pytest

from frybot_control.restaurant import Restaurant
from frybot_control.restaurant import RestaurantIO

pytestmark = pytest.mark.usefixtures('v06b_map_env')

VALID = 5.0  # occupancy_valid_sec
HOLD = 3.0   # occupancy_hold_sec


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

    def cooks(self):
        """COOK 임무 요청 목록."""
        return [t for t in self.tasks if t['task_type'] == 'COOK']

    def events(self, name):
        """이름이 name 인 로그의 열 값 목록."""
        return [f for e, f in self.logs if e == name]


def _arrive(now=100.0):
    """테이블 1(2인석)에 2명 접수·안내 도착. (매장, IO, 방문) 을 돌려준다."""
    io = _IO()
    r = Restaurant(io, tables={1: {'seats': 2}}, occupancy_valid_sec=VALID,
                   occupancy_hold_sec=HOLD)
    r.now = now
    ok, vid, tid, _ = r.check_in(2)
    assert ok and tid == 1
    r.on_task_event(dict(task_id='G0001', task_type='GUIDE', state='ARRIVED',
                         robot_id='pinky1', visit_id=vid, order_id=0,
                         item_id=0, table_id=1))
    return r, io, vid


def _obs(r, at, occupied):
    """at 초에 테이블 1 의 관측 하나를 넣고 tick 한다."""
    r.tick(at)
    return r.on_table_occupancy(1, 2, occupied)


def test_arrived_empty_seat_rejects_order_and_no_cook():
    """3차 촬영 순서: 도착 0.55 초 뒤 주문(자리 점유 0) → 거절·COOK 없음."""
    r, io, vid = _arrive(100.0)
    assert r.visits[vid]['state'] == 'SEATED'          # 안내 도착(예전 의미)
    assert r.tables[1]['state'] == 'ASSIGNED'          # 아직 이용 중 아님
    snap = r.snapshot()['tables'][0]
    assert snap['seat_wait'] is True and snap['can_end'] is False
    _obs(r, 100.3, 0)
    r.tick(100.55)
    ok, oid, msg = r.place_order(1, [('FRIED_RICE', 1)])
    assert (ok, oid) == (False, 0) and '착석' in msg
    assert io.cooks() == [] and r.orders == {}
    rej = io.events('ORDER_REJECT')
    assert rej and rej[0]['reason'].startswith('seat_unconfirmed')
    # 사람 없음이 계속되면 시간이 지나도 확인되지 않음
    for k in range(1, 11):
        _obs(r, 100.3 + k, 0)
    assert r.tables[1]['state'] == 'ASSIGNED'
    assert not io.events('SEAT_CONFIRMED')


def test_occupancy_after_arrival_confirms_then_explicit_order_cooks():
    """도착 뒤 사람 있음이 hold 이상 이어지면 IN_USE, 그 뒤 주문에서만 COOK."""
    r, io, _ = _arrive(100.0)
    assert _obs(r, 101.0, 2) is None
    assert _obs(r, 102.0, 2) is None
    assert _obs(r, 103.0, 2) is None                   # 2 초째
    assert io.cooks() == []
    assert _obs(r, 104.0, 2) == 'IN_USE'               # 3 초 이어짐
    conf = io.events('SEAT_CONFIRMED')
    assert len(conf) == 1 and conf[0]['result'] == 'OCCUPANCY'
    assert io.cooks() == []                            # 확인만으로는 조리 없음
    assert r.snapshot()['tables'][0]['seat_wait'] is False
    ok, oid, _ = r.place_order(1, [('FRIED_RICE', 1), ('FRIED', 1)])
    assert ok and oid == 1
    assert [c['menu'] for c in io.cooks()] == ['FRIED_RICE', 'FRIED']


def test_observation_before_arrival_is_not_used():
    """도착 전부터 이어진 '사람 있음'(다른 방문·도착 전 관측)은 세지 않음."""
    io = _IO()
    r = Restaurant(io, tables={1: {'seats': 2}}, occupancy_valid_sec=VALID,
                   occupancy_hold_sec=HOLD)
    r.now = 90.0
    ok, vid, _, _ = r.check_in(2)
    for k in range(10):                                # 90~99 초 사람 있음
        _obs(r, 90.0 + k, 2)
    r.tick(100.0)
    r.on_task_event(dict(task_id='G0001', task_type='GUIDE', state='ARRIVED',
                         robot_id='pinky1', visit_id=vid, order_id=0,
                         item_id=0, table_id=1))
    assert r.tables[1]['state'] == 'ASSIGNED'
    assert _obs(r, 100.5, 2) is None                   # 도착 뒤 첫 관측
    assert _obs(r, 102.5, 2) is None
    assert _obs(r, 103.5, 2) == 'IN_USE'               # 도착 뒤 3 초


def test_stale_or_interrupted_observation_restarts_count():
    """관측이 valid_sec 넘게 끊기거나 사람 없음이 오면 처음부터 다시 셈."""
    r, io, _ = _arrive(100.0)
    _obs(r, 101.0, 2)
    _obs(r, 103.0, 2)
    assert _obs(r, 103.5, 0) is None                   # 끊김: 다시 셈
    _obs(r, 104.0, 2)
    assert _obs(r, 106.0, 2) is None                   # 104 부터 2 초
    assert _obs(r, 112.0, 2) is None                   # 6 초 공백(오래됨)
    assert _obs(r, 114.0, 2) is None
    assert _obs(r, 115.0, 2) == 'IN_USE'               # 112 부터 3 초


def test_no_observation_never_confirms_admin_can():
    """관측이 없으면 시간이 지나도 확인 안 됨. 관리자 SEAT_CONFIRM 은 됨."""
    r, io, _ = _arrive(100.0)
    for k in range(60):
        r.tick(100.0 + k)
    assert r.tables[1]['state'] == 'ASSIGNED'
    assert r.place_order(1, [('FRIED', 1)])[0] is False
    ok, msg = r.admin('SEAT_CONFIRM', '1')
    assert ok and r.tables[1]['state'] == 'IN_USE'
    assert io.events('SEAT_CONFIRMED')[0]['result'] == 'ADMIN'
    assert r.admin('SEAT_CONFIRM', '1')[0] is False    # 이미 이용 중
    assert r.place_order(1, [('FRIED', 1)])[0] is True
    assert len(io.cooks()) == 1


def test_seat_confirm_rejects_other_states():
    """배정 전·안내 중 테이블, 없는 테이블에는 SEAT_CONFIRM 을 거절."""
    io = _IO()
    r = Restaurant(io, tables={1: {'seats': 2}, 2: {'seats': 2}})
    r.now = 100.0
    assert r.admin('SEAT_CONFIRM', '1')[0] is False    # AVAILABLE
    ok, vid, tid, _ = r.check_in(2)
    assert r.admin('SEAT_CONFIRM', str(tid))[0] is False   # 안내 전(ASSIGNED)
    assert r.admin('SEAT_CONFIRM', '9')[0] is False
    assert r.admin('SEAT_CONFIRM', 'x')[0] is False


def test_guest_never_sat_admin_end_use_only():
    """앉지 않고 떠난 손님: 태블릿 종료는 거절, 관리자 END_USE 로 비움."""
    r, io, vid = _arrive(100.0)
    assert r.end_use(1, 'TABLET')[0] is False
    ok, _ = r.admin('END_USE', '1')
    assert ok and r.tables[1]['state'] == 'AVAILABLE'
    assert r.visits[vid]['state'] == 'LEFT'
