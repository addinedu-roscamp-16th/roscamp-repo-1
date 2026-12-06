"""자리 점유 카메라 값으로 인원수에 맞는 빈자리 배정 확인(작업 지시 33).

[수정 2026-12-05] 작업 지시 33 신규. test_map_v07 의 테이블(1·2·5·6 2인석,
3·4 4인석)에 2026-12-05 실물 카메라가 본 값(1·4·5 사람 있음)을 넣고,
occupancy_guide 배정이 사람 없는 테이블 중 인원에 맞는 작은 테이블을 고르는지
본다. Restaurant 규칙은 바꾸지 않음(확인용).
"""
from frybot_control.restaurant import Restaurant
from frybot_control.restaurant import RestaurantIO

SEATS = {1: 2, 2: 2, 3: 4, 4: 4, 5: 2, 6: 2}


class _IO(RestaurantIO):
    """임무 요청·기록만 모으는 대역."""

    def __init__(self) -> None:
        self.logs = []

    def submit_task(self, cb, **kw):
        """임무 요청은 받았다고만 한다."""
        cb('G0001')

    def fleet_command(self, cmd, target, arg=''):
        """관제 명령은 버린다."""

    def log(self, event, **f):
        """기록을 모은다."""
        self.logs.append((event, f))

    def persist(self, table, row):
        """저장은 버린다."""


def _rest(occupied: set) -> Restaurant:
    r = Restaurant(_IO(), tables={k: {'seats': v} for k, v in SEATS.items()},
                   occupancy_guide=True)
    r.now = 100.0
    for tid, seats in SEATS.items():
        r.on_table_occupancy(tid, seats, 1 if tid in occupied else 0)
    return r


def _table(r: Restaurant, party: int):
    return r.check_in(party)


def test_camera_values_pick_free_table_for_party_size():
    """1·4·5 사람 있음: 2명 → 2번(빈 2인석 중 작은 번호), 3명 → 3번."""
    r = _rest({1, 4, 5})
    ok, vid, table, msg = _table(r, 2)
    assert ok and table == 2, msg
    ok, vid, table, msg = _table(r, 3)
    assert ok and table == 3, msg


def test_two_people_use_four_seat_table_when_two_seats_taken():
    """2인석이 모두 사람 있음이면 2명도 빈 4인석(3번)."""
    r = _rest({1, 2, 4, 5, 6})
    ok, _, table, msg = _table(r, 2)
    assert ok and table == 3, msg


def test_no_matching_free_table_is_refused():
    """맞는 빈자리가 없으면 거절 문구(카메라가 있음으로 본 테이블은 안 씀)."""
    r = _rest({3, 4})
    ok, _, table, msg = _table(r, 3)
    assert not ok and table == 0
    assert '빈 테이블' in msg
