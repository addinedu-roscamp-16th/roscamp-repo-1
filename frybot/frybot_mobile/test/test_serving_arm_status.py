"""작업 지시 47 D(T-110): 서빙 팔 상태 보고.

팔 구동부(실물 serving_arm_driver, 대역 serving_arm_sim)가
/<robot>/serving_arm/status 로 상태를 내고, mobile_controller 가 그것을
/fleet/arm_status·RobotStatus.arm_state 로 넘긴다. 받은 적 없으면 OFFLINE
(연결 안 됨), 3초 넘게 끊기면 OFFLINE(연결 두절, COMMUNICATION_ERROR),
OFFLINE 이면 팔 작업(접기 포함)은 기다리지 않고 ARM_OFFLINE.
"""
import sys
import threading
import time
import types

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from frybot_interfaces.msg import ArmStatus
from frybot_mobile import mobile_controller as mcm
from frybot_mobile.serving_arm_sim import ServingArmSim

if 'pymycobot.mycobot280' not in sys.modules:
    _pkg = types.ModuleType('pymycobot')
    _mod = types.ModuleType('pymycobot.mycobot280')
    _mod.MyCobot280 = object
    sys.modules.setdefault('pymycobot', _pkg)
    sys.modules['pymycobot.mycobot280'] = _mod

from frybot_mobile import serving_arm_driver as sad  # noqa: E402


class _Pub:
    def __init__(self) -> None:
        self.msgs = []

    def publish(self, m) -> None:
        self.msgs.append(m)


class _Clock:
    def now(self):
        return types.SimpleNamespace(to_msg=lambda: None)


class _NoServer:
    """팔 액션 클라이언트 대역: 불리면 실패(오프라인이면 부르지 않아야 함)."""

    def __init__(self) -> None:
        self.waited = 0

    def wait_for_server(self, timeout_sec=0.0):
        self.waited += 1
        time.sleep(timeout_sec)
        return False


def _ctrl(msg=None, age=0.0):
    c = mcm.MobileController.__new__(mcm.MobileController)
    c.rid, c.measured_map, c.have_truth = 'pinky1', False, True
    c.serving_arm = ''  # [수정 2026-12-24] virtual 추가로 필요
    c.arm_link_msg = msg
    c.arm_link_t = None if msg is None else time.monotonic() - age
    c.pub_arm_status, c.get_clock = _Pub(), _Clock
    c.arm_cli, c.arm_wait = _NoServer(), 2.0
    c.arm_lock = threading.Lock()
    c.arm_state, c.arm_posture = 'IDLE', 'REST'
    return c


def _st(state='IDLE', job='', task='', error=''):
    return types.SimpleNamespace(state=state, job=job, task_id=task,
                                 error=error)


def test_never_received_is_offline_not_connected():
    c = _ctrl()
    assert c._arm_link() == ('OFFLINE', '', '', '')
    c._publish_arm()
    m = c.pub_arm_status.msgs[-1]
    assert (m.arm_id, m.state, m.error) == ('pinky1', 'OFFLINE', '')


def test_stale_report_is_offline_lost():
    c = _ctrl(_st(), age=mcm.ARM_STATUS_TIMEOUT_SEC + 0.5)
    assert c._arm_link() == ('OFFLINE', '', '', 'COMMUNICATION_ERROR')
    assert c._arm_offline()


def test_fresh_report_is_relayed():
    c = _ctrl(_st('ARM_OPERATING', 'LOAD', 'S1'), age=0.5)
    c._publish_arm()
    m = c.pub_arm_status.msgs[-1]
    assert (m.state, m.job, m.task_id) == ('ARM_OPERATING', 'LOAD', 'S1')
    assert not c._arm_offline()


def test_driver_offline_report_counts_as_offline():
    c = _ctrl(_st('OFFLINE', error='COMMUNICATION_ERROR'))
    assert c._arm_offline()


def test_offline_arm_call_returns_at_once_without_waiting():
    """접기(_arm_call)는 구동부를 기다리지 않고 바로 ARM_OFFLINE."""
    c = _ctrl()
    t0 = time.monotonic()
    assert c._arm_call('REST', lambda: False) == 'ARM_OFFLINE'
    assert time.monotonic() - t0 < 0.5
    assert c.arm_cli.waited == 0


def test_offline_forwarded_job_returns_at_once():
    """관제 팔 작업(_arm_relay)도 바로 ARM_OFFLINE."""
    c = _ctrl()
    gh = types.SimpleNamespace(request=types.SimpleNamespace(job='LOAD'))
    t0 = time.monotonic()
    res = c._arm_relay(gh)
    assert (res.success, res.reason) == (False, 'ARM_OFFLINE')
    assert time.monotonic() - t0 < 0.5 and c.arm_cli.waited == 0


def test_driver_status_idle_busy_and_unresponsive():
    d = sad.ServingArmDriver.__new__(sad.ServingArmDriver)
    d.rid, d.pub_status, d.get_clock = 'pinky1', _Pub(), _Clock
    d.cur, d.q_deg, d.q_t = None, [0.0] * 6, time.time()
    d._publish_status()
    assert d.pub_status.msgs[-1].state == 'IDLE'
    d.cur = ('LOAD', 'S1')
    d._publish_status()
    m = d.pub_status.msgs[-1]
    assert (m.state, m.job, m.task_id) == ('ARM_OPERATING', 'LOAD', 'S1')
    d.cur, d.q_t = None, time.time() - 3.0
    d._publish_status()
    m = d.pub_status.msgs[-1]
    assert (m.state, m.error) == ('OFFLINE', 'COMMUNICATION_ERROR')


def test_sim_publishes_status_topic():
    """대역 노드가 /pinky1/serving_arm/status 로 IDLE 을 2 Hz 로 냄."""
    rclpy.init()
    try:
        sim = ServingArmSim()
        sub = Node('serving_arm_status_test')
        got = []
        sub.create_subscription(ArmStatus, '/pinky1/serving_arm/status',
                                got.append, 10)
        ex = MultiThreadedExecutor(num_threads=2)
        ex.add_node(sim)
        ex.add_node(sub)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        t0 = time.time()
        while len(got) < 2 and time.time() - t0 < 5.0:
            time.sleep(0.05)
        ex.shutdown()
        sim.destroy_node()
        sub.destroy_node()
    finally:
        rclpy.shutdown()
    assert len(got) >= 2
    assert (got[0].arm_id, got[0].state) == ('pinky1', 'IDLE')


# [수정 2026-12-24] 신규: 팔 없는 로봇을 팔이 있는 것으로 봄(pinky3)
@pytest.mark.parametrize('mode, want', [('virtual', 'IDLE'),
                                        ('real', 'OFFLINE'),
                                        ('', 'OFFLINE')])
def test_virtual_arm_never_reports_offline(mode, want):
    """virtual 은 팔 보고가 없거나 끊겨도 IDLE, 나머지는 예전대로."""
    for msg, age in ((None, 0.0), (_st(), 100.0), (_st('OFFLINE'), 0.0)):
        c = _ctrl(msg, age)
        c.serving_arm = mode
        assert c._arm_link()[0] == want
