"""이용 종료(빈자리) 판정을 자리 점유(TABLE_OCCUPANCY)로 하는지 시험.

[수정 2026-12-05] 작업 지시 28 10.6 신규. 의자 QR(SEAT_QR)을 지우고
on_table_occupancy 가 빈자리(VACANT_CHECK)를, tick 이 vacant_sec 뒤
end_use('OCCUPANCY')를 맡는다. 이 판정은 occupancy_guide·occupancy_gate
스위치와 무관하게 관측이 오면 동작한다.
"""
from frybot_control.restaurant import Restaurant
from frybot_control.restaurant import RestaurantIO

VACANT, VALID = 8.0, 5.0


class _IO(RestaurantIO):
    """임무 요청·기록을 모으는 RestaurantIO 대역."""

    def __init__(self) -> None:
        self.tasks, self.logs = [], []

    def submit_task(self, cb, **kw):
        """임무 요청을 모으고 번호를 준다."""
        self.tasks.append(kw)
        cb(f'X{len(self.tasks):04d}')

    def fleet_command(self, cmd, target, arg=''):
        """관제 명령은 버린다."""

    def log(self, event, **f):
        """기록을 모은다."""
        self.logs.append((event, f))

    def persist(self, table, row):
        """저장은 버린다."""


def _seated(gate: bool = False):
    """2명이 T1(2인석)에 앉은 매장(지금 시각 100, 착석 시각 100)."""
    io = _IO()
    r = Restaurant(io, vacant_sec=VACANT, tables={1: {'seats': 2}},
                   occupancy_valid_sec=VALID, occupancy_gate=gate)
    r.now = 100.0
    ok, vid, tid, _ = r.check_in(2)
    assert ok and tid == 1
    r.on_task_event(dict(task_id='X0001', task_type='GUIDE', state='ARRIVED',
                         robot_id='pinky1', visit_id=vid, order_id=0,
                         item_id=0, table_id=1))
    # [수정 2026-12-05] 착석 확인(편집장 요청): 도착 뒤 관리자 착석 확인
    assert r.admin('SEAT_CONFIRM', '1')[0]
    assert r.tables[1]['state'] == 'IN_USE'
    return r, io


def _run(r: Restaurant, sec: float, occupied: int | None) -> None:
    """sec 초 동안 1초마다 관측(None 이면 관측 없음)을 받고 tick 한다."""
    for _ in range(int(sec)):
        r.now += 1.0
        if occupied is not None:
            r.on_table_occupancy(1, 2, occupied)
        r.tick(r.now)


def _end_uses(io: _IO) -> list[str]:
    return [f['result'] for e, f in io.logs if e == 'END_USE']


def test_empty_then_end_use():
    """사람 없음이 vacant_sec 이어지면 end_use('OCCUPANCY'), 테이블 비움."""
    r, io = _seated()
    _run(r, 6, 2)                                # 착석 5초 지남
    _run(r, 1, 0)
    assert r.tables[1]['state'] == 'VACANT_CHECK'
    _run(r, VACANT - 2, 0)
    assert r.tables[1]['state'] == 'VACANT_CHECK' and not _end_uses(io)
    _run(r, 2, 0)
    assert _end_uses(io) == ['OCCUPANCY']
    assert r.tables[1]['state'] == 'AVAILABLE'   # 음식 없음: 회수 없이 비움


def test_brief_absence_returns_to_in_use():
    """잠깐 자리를 비웠다 돌아오면 IN_USE 로 돌아가고 종료하지 않음."""
    r, io = _seated()
    _run(r, 6, 2)
    _run(r, 3, 0)
    assert r.tables[1]['state'] == 'VACANT_CHECK'
    _run(r, 1, 1)
    assert r.tables[1]['state'] == 'IN_USE'
    assert r.tables[1]['vacant_since'] is None
    _run(r, VACANT + 2, 1)
    assert not _end_uses(io)


def test_lost_observation_cancels_vacancy():
    """빈자리 확인 중 관측이 끊기면 IN_USE 로 되돌리고 종료하지 않음."""
    r, io = _seated()
    _run(r, 6, 2)
    _run(r, 2, 0)
    assert r.tables[1]['state'] == 'VACANT_CHECK'
    _run(r, VALID + 1, None)
    assert r.tables[1]['state'] == 'IN_USE'
    _run(r, VACANT + 5, None)
    assert not _end_uses(io)


def test_ignore_first_five_seconds_after_seating():
    """착석 5초 안의 '사람 없음'(손님이 앉는 중)은 무시."""
    r, io = _seated()
    _run(r, 4, 0)
    assert r.tables[1]['state'] == 'IN_USE'
    _run(r, 2, 0)
    assert r.tables[1]['state'] == 'VACANT_CHECK'


def test_undelivered_food_restarts_timer():
    """음식이 남아 end_use 가 거절되면 판정 시각을 다시 셈."""
    r, io = _seated()
    ok, _, _ = r.place_order(1, [('FRIED', 1)])
    assert ok
    _run(r, 6, 2)
    _run(r, VACANT + 2, 0)
    assert not _end_uses(io)
    assert r.tables[1]['state'] == 'VACANT_CHECK'


def test_gate_on_goes_straight_to_release():
    """occupancy_gate 가 켜져 있어도 이미 사람 없음이 확인돼 바로 비움."""
    r, io = _seated(gate=True)
    _run(r, 6, 2)
    _run(r, VACANT + 2, 0)
    assert _end_uses(io) == ['OCCUPANCY']
    assert r.tables[1]['state'] == 'AVAILABLE'
    assert not [e for e, _ in io.logs if e == 'WAIT_EMPTY']
