"""관리자 명령 target 검증(A-5, 11-28 백로그).

[수정 2026-12-05] 작업 지시 28 10.1 신규. 숫자가 아닌 target·없는 테이블·
없는 로봇/임무/노드 이름이 와도 예외 없이 (False, 안내 문구)를 돌려주는지
본다. central_control 의 서비스 콜백은 ROS 없이 메서드만 불러 본다.
"""
import itertools
import threading
import types

import pytest

from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel
from frybot_control.restaurant import Restaurant
from frybot_control.restaurant import RestaurantIO

pytestmark = pytest.mark.usefixtures('v06b_map_env')

BAD_TABLES = ['', 'x1', '1.5', 'T1', '99', '-1', ' ']


class _IO(RestaurantIO):
    """기록만 하는 RestaurantIO 대역."""

    def submit_task(self, cb, **kw):
        """임무 요청은 버린다."""

    def fleet_command(self, cmd, target, arg=''):
        """관제 명령은 버린다."""

    def log(self, event, **f):
        """기록은 버린다."""

    def persist(self, table, row):
        """저장은 버린다."""


def _rest() -> Restaurant:
    """테이블 1(4인석), 2(2인석)인 매장."""
    r = Restaurant(_IO(), tables={1: {'seats': 4}, 2: {'seats': 2}})
    r.now = 100.0
    return r


@pytest.mark.parametrize('cmd,target', itertools.product(
    ['SET_TABLE', 'END_USE'], BAD_TABLES))
def test_restaurant_admin_bad_table_is_refused(cmd: str, target: str):
    """숫자가 아니거나 없는 테이블: 예외 없이 거절과 안내 문구."""
    ok, msg = _rest().admin(cmd, target, 'CLOSED')
    assert ok is False and msg


def test_restaurant_admin_bad_set_table_value_is_refused():
    """SET_TABLE 값이 AVAILABLE·CLOSED 가 아니면 거절."""
    ok, msg = _rest().admin('SET_TABLE', '1', 'OPEN')
    assert ok is False and 'AVAILABLE' in msg


def test_restaurant_admin_good_target_still_works():
    """정상 target 은 예전처럼(문자열 숫자, 앞뒤 공백 허용)."""
    r = _rest()
    assert r.admin('SET_TABLE', '1', 'CLOSED')[0]
    assert r.tables[1]['state'] == 'CLOSED'
    assert r.admin('SET_TABLE', ' 1 ', 'AVAILABLE')[0]
    assert r.admin('END_USE', '2')[0] is False      # 이용 중이 아님
    assert r.admin('NOPE', '1') is None             # 매장 명령이 아님


def test_central_admin_callback_turns_errors_into_failure():
    """매장 명령 처리에서 예외가 나도 서비스 콜백은 실패 응답을 돌려줌."""
    from frybot_control import central_control_node as ccn

    class _Boom:
        """admin 이 ValueError 를 내는 매장 대역."""

        now = 0.0

        def admin(self, cmd, target, arg=''):
            """늘 ValueError."""
            raise ValueError('boom')
    fake = types.SimpleNamespace(log=lambda *a, **k: None,
                                 lock=threading.Lock(), rest=_Boom())
    req = types.SimpleNamespace(command='SET_TABLE', target='x', arg='')
    res = types.SimpleNamespace(ok=True, message='')
    out = ccn.CentralControl._admin(fake, req, res)
    assert out.ok is False and 'boom' in out.message


def test_fleet_command_bad_targets_do_not_raise():
    """관제 명령: 없는 로봇·임무·노드·알고리즘 이름에 예외 없이 거절."""
    # [수정 2026-12-05] 작업 지시 28(확인은 세 대): pinky3 도 H3 에
    w = MockFleet(['pinky1', 'pinky2', 'pinky3'], TimeModel('ideal', 0.08),
                  dt=0.1, pv_base=0)
    w.place('pinky1', 'H1')
    w.place('pinky2', 'H2')
    w.place('pinky3', 'H3')
    for _ in range(5):
        w.step()
    cmds = ['GO_HOME', 'MOVE_TO_VERTEX', 'SET_SCHEDULER', 'SET_PLANNER',
            'PAUSE', 'ESTOP', 'SET_STANDBY', 'RESUME', 'RETRY_TASK',
            'REASSIGN', 'CANCEL_TASK', 'NOPE']
    for cmd, target, arg in itertools.product(
            cmds, ['', 'nope', 'S9999', 'x1'], ['', 'nope', 'B9']):
        ok, msg = w.core.command(cmd, target, arg)
        assert isinstance(ok, bool) and isinstance(msg, str)
        w.step()
