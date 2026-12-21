"""작업 지시 45 B-16(T-104): 조리 팔 기기 상태(관리자 화면).

보고를 한 번도 받지 못한 팔은 "연결 안 됨", 보고 뒤에는 대기, 끊기면
연결 두절(OFFLINE).
"""
import pytest

from frybot_control.fleet_core import FleetCore

pytestmark = pytest.mark.usefixtures('v06b_map_env')


class _IO:
    """아무것도 하지 않는 FleetIO 대역."""

    def __getattr__(self, name):
        return lambda *a, **k: None


def _core(cooking: bool = True) -> FleetCore:
    """실측 지도 관제 코어(cooking 이면 COOK 접수)."""
    c = FleetCore(_IO(), robot_ids=['pinky1'], pv_base=0, cooking=cooking)
    c.now = 100.0
    return c


@pytest.fixture
def core():
    """조리를 받는 관제 코어."""
    return _core()


def _arm_a(c):
    """스냅숏의 cook_arm_a 기기 상태."""
    return c.snapshot()['cooking']['arms']['cook_arm_a']


def test_never_reported_is_not_connected(core):
    """보고가 없으면 대기가 아니라 연결 안 됨(통신 이상 오류)."""
    dev = _arm_a(core)
    assert dev['state'] == 'OFFLINE'
    assert dev['ko'] == '연결 안 됨'
    assert dev['never_reported'] is True
    assert dev['error'] == 'COMMUNICATION_ERROR'
    assert dev['since'] == 100.0


def test_reported_idle(core):
    """보고를 받으면 대기."""
    core.on_arm_status('cook_arm_a', 'IDLE')
    dev = _arm_a(core)
    assert dev['state'] == 'IDLE'
    assert dev['ko'] == '대기'
    assert dev['error'] == 'NO_ERROR'
    assert 'never_reported' not in dev
    assert 'since' not in dev


def test_report_lost_is_offline(core):
    """보고가 3초 넘게 끊기면 연결 두절."""
    core.on_arm_status('cook_arm_a', 'IDLE')
    core.now += 3.5
    dev = _arm_a(core)
    assert dev['state'] == 'OFFLINE'
    assert dev['ko'] == '연결 두절'
    assert dev['error'] == 'COMMUNICATION_ERROR'
    assert 'never_reported' not in dev


def test_never_reported_without_cooking_is_not_error():
    """조리를 받지 않는 실측 지도(cooking 꺼짐)는 오류로 치지 않음."""
    dev = _arm_a(_core(cooking=False))
    assert dev['state'] == 'OFFLINE'
    assert dev['ko'] == '연결 안 됨'
    assert dev['error'] == ''
    assert 'since' not in dev
