"""모터 초기화의 재시도와 실패 로그(작업 지시 84, T-147).

[수정 2026-12-17] 신규. 실제 initialize_motors 를 돌리고 직렬 통신과 시계만
대역이다.
"""
import types

import pytest
from test_driver_shutdown import dyn, pinky_driver

TIMEOUT = -3001  # dynamixel_sdk 의 COMM_RX_TIMEOUT
MODE, TORQUE, GOAL, ACCEL = 11, 64, 104, 108


class _Motors:
    """모터 두 개의 PacketHandler 대역. bad 는 (ID, 동작) -> 실패할 횟수."""

    def __init__(self, bad=None, goal=0, err=0, raises=False) -> None:
        self.bad, self.err, self.raises = dict(bad or {}), err, raises
        self.mem = {i: {GOAL: goal, TORQUE: 1} for i in (1, 2)}
        self.writes, self.stuck = [], False

    def _result(self, dxl_id, what):
        left = self.bad.get((dxl_id, what), 0)
        if left > 0:
            self.bad[dxl_id, what] = left - 1
            if self.raises:
                raise OSError('포트 쓰기 실패')
            return TIMEOUT, 0
        return dyn.COMM_SUCCESS, self.err

    def reboot(self, _port, dxl_id):
        """재부팅."""
        return self._result(dxl_id, 'reboot')

    def ping(self, _port, dxl_id):
        """응답 확인."""
        return 1060, *self._result(dxl_id, 'ping')

    def _write(self, dxl_id, addr, value):
        res = self._result(dxl_id, addr)
        if res[0] == dyn.COMM_SUCCESS:
            if addr == TORQUE and value:
                assert self.mem[dxl_id][GOAL] == 0, '옛 속도로 토크를 켬'
            if not (addr == GOAL and self.stuck):
                self.mem[dxl_id][addr] = value
            self.writes.append((dxl_id, addr, value))
        return res

    def write1ByteTxRx(self, _port, dxl_id, addr, value):
        """1바이트 쓰기."""
        return self._write(dxl_id, addr, value)

    def write4ByteTxRx(self, _port, dxl_id, addr, value):
        """4바이트 쓰기."""
        return self._write(dxl_id, addr, value)

    def read4ByteTxRx(self, _port, dxl_id, addr):
        """4바이트 읽기."""
        return self.mem[dxl_id][addr], *self._result(dxl_id, 'read')

    def getTxRxResult(self, result):
        """결과 설명."""
        return f'[{result}]'


@pytest.fixture
def run(monkeypatch):
    """모터 대역으로 초기화하고 (성공, 로그, 걸린 시간)을 준다."""
    clock = {'t': 0.0}
    monkeypatch.setattr(dyn, 'time', types.SimpleNamespace(
        monotonic=lambda: clock['t'],
        sleep=lambda s: clock.update(t=clock['t'] + s)))
    monkeypatch.setattr(dyn.DynamixelDriver, 'set_double_rpm',
                        lambda _self, left, right: True)

    def go(motors):
        d = dyn.DynamixelDriver('/dev/null', 1000000, [1, 2])
        d.packetHandler, lines = motors, []
        return d.initialize_motors(log=lines.append), lines, clock['t']

    return go


def test_normal_start_is_quiet(run):
    """정상이면 로그 없이 두 모터의 토크가 켜진다."""
    m = _Motors()
    ok, lines, took = run(m)
    assert ok and lines == [] and took == pytest.approx(1.0)
    for i in (1, 2):
        assert m.mem[i][MODE] == 1 and m.mem[i][TORQUE] == 1
        assert m.mem[i][ACCEL] == 200


@pytest.mark.parametrize('what', [MODE, ACCEL, TORQUE, 65, 'read'])
def test_one_failure_is_retried(run, what):
    """한 번이나 두 번 실패하면 다시 써서 성공하고 이유를 남긴다."""
    ok, lines, _ = run(_Motors({(1, what): 2}))
    assert ok and len(lines) == 2
    assert all('모터 1' in s and str(TIMEOUT) in s for s in lines)


def test_three_failures_give_up(run):
    """세 번 실패하면 False, 그 모터의 토크는 켜지지 않는다."""
    m = _Motors({(2, MODE): 99})
    ok, lines, _ = run(m)
    assert not ok and len(lines) == 3
    assert '모터 2 운영 모드 실패 3/3' in lines[-1]
    assert (2, TORQUE, 1) not in m.writes


def test_waits_for_the_motor_to_come_back(run):
    """재부팅이 늦은 모터는 응답할 때까지 기다린다."""
    ok, lines, took = run(_Motors({(1, 'ping'): 10}))
    assert ok and lines == [] and 1.4 < took < 1.6


def test_no_answer_after_reboot(run):
    """2초 동안 응답이 없으면 아무것도 쓰지 않고 실패."""
    m = _Motors({(1, 'ping'): 9999})
    ok, lines, took = run(m)
    assert not ok and m.writes == [] and 2.5 <= took < 2.7
    assert '모터 1 ping 실패' in lines[-1]


def test_failed_reboot_goes_on(run):
    """재부팅에 실패해도 토크를 끄고 이어 간다(전처럼 알리기만)."""
    m = _Motors({(1, 'reboot'): 1})
    ok, lines, _ = run(m)
    assert ok and len(lines) == 1 and '모터 1 재부팅' in lines[0]
    assert m.writes[0] == (1, TORQUE, 0)


def test_old_goal_velocity_is_cleared_first(run):
    """남아 있던 목표 속도는 토크를 켜기 전에 0 으로 만든다."""
    m = _Motors(goal=300)
    ok, lines, _ = run(m)
    assert ok and lines == []
    assert m.writes.index((1, GOAL, 0)) < m.writes.index((1, TORQUE, 1))


def test_goal_velocity_that_stays_keeps_torque_off(run):
    """목표 속도가 0 이 되지 않으면 토크를 켜지 않고 실패."""
    m = _Motors(goal=300)
    m.stuck = True
    ok, lines, _ = run(m)
    assert not ok and '목표 속도가 0 이 아님' in lines[-1]
    assert (1, TORQUE, 1) not in m.writes


def test_motor_error_is_a_failure_but_the_alert_bit_is_not(run):
    """쓰기를 거절한 오류(7)는 실패, 경고 표시(0x80)만이면 알리고 간다."""
    ok, lines, _ = run(_Motors(err=7))
    assert not ok and '오류 7' in lines[-1]
    ok, lines, _ = run(_Motors(err=0x80))
    assert ok and all('하드웨어 경고' in s for s in lines)


# [수정 2026-12-17] T-147 후속
@pytest.mark.parametrize('answer', [True, False, OSError('끊김')])
def test_wheels_are_stopped_before_the_reboot(run, monkeypatch, answer):
    """맨 먼저 속도 0 을 한 번 보내고, 실패해도 초기화는 이어 간다."""
    m, order = _Motors(), []

    def zero(_self, left, right):
        order.append((left, right))
        if isinstance(answer, OSError):
            raise answer
        return answer

    reboot = m.reboot
    m.reboot = lambda port, i: order.append(i) or reboot(port, i)
    monkeypatch.setattr(dyn.DynamixelDriver, 'set_double_rpm', zero)
    ok, lines, _ = run(m)
    assert ok and order == [(0, 0), 1, 2]
    assert len(lines) == (answer is not True)


def test_port_exception_is_retried(run):
    """직렬 포트 예외도 세 번까지 다시 해 본다."""
    ok, lines, _ = run(_Motors({(1, MODE): 1}, raises=True))
    assert ok and '포트 쓰기 실패' in lines[0]
    ok, _, _ = run(_Motors({(1, MODE): 9}, raises=True))
    assert not ok


def test_node_stays_without_wheels_and_says_why(monkeypatch):
    """초기화에 실패한 노드는 토크를 끄고 토픽 없이 남는다."""
    said, ended = [], []
    log = types.SimpleNamespace(info=lambda s: None, warning=said.append,
                                error=said.append)

    class _Driver:
        def __init__(self, *a):
            pass

        def begin(self):
            return True

        def initialize_motors(self, log):
            log('모터 1 운영 모드 실패 3/3')
            return False

        def terminate(self):
            ended.append(True)

    value = types.SimpleNamespace(double_value=0.03)
    param = types.SimpleNamespace(value='/dev/null',
                                  get_parameter_value=lambda: value)
    monkeypatch.setattr(pinky_driver, 'DynamixelDriver', _Driver)
    monkeypatch.setattr(pinky_driver.Node, '__init__', lambda *a, **k: None)
    for name, func in (('get_logger', lambda self: log),
                       ('declare_parameter', lambda *a, **k: param),
                       ('get_parameter', lambda *a: param)):
        monkeypatch.setattr(pinky_driver.Pinky, name, func, raising=False)
    node = pinky_driver.Pinky()
    assert ended == [True] and not node.is_initialized
    assert '모터 1' in said[0] and not hasattr(node, 'odom_pub')
