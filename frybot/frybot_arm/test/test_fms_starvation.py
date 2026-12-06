"""조리 팔 구동부의 생존 신호 처리가 백엔드 잠금에 막히지 않는지 시험.

[수정 2026-12-05] 작업 지시 35 A(T-99) 신규: 3차 연동테스트에서 오른팔이
궤적 재생 중 관제 생존 신호를 정상으로 받는데도 FMS_LOST 로 멈춘 것의 재현.
관절값 읽기(직렬 통신)가 느리면 백엔드 잠금을 기다리는 _publish 가 실행기
스레드를 모두 붙잡아 생존 신호 콜백이 3 s 넘게 돌지 못했다. 여기서는 작업
스레드가 잠금을 오래 쥐는 상황을 만들고, 실제 main() 과 같은
MultiThreadedExecutor(4) 로 돌린다.
"""
import os
import sys
import threading
import time

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.executors import SingleThreadedExecutor

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm.cook_arm_driver import CookArmDriver  # noqa: E402
from frybot_interfaces.msg import FleetHeartbeat  # noqa: E402


@pytest.fixture
def running_arm():
    """가짜 백엔드 오른팔 구동부 + 생존 신호 5 Hz 송신기를 띄운다."""
    rclpy.init(args=['--ros-args', '-p', 'backend:=fake',
                     '-p', 'arm_id:=cook_arm_a'])
    node = CookArmDriver()
    pub_node = rclpy.create_node('fms_test_pub')
    pub = pub_node.create_publisher(FleetHeartbeat, '/fms/heartbeat', 10)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    ex2 = SingleThreadedExecutor()
    ex2.add_node(pub_node)
    threads = [threading.Thread(target=ex.spin, daemon=True),
               threading.Thread(target=ex2.spin, daemon=True)]
    for t in threads:
        t.start()
    sending = threading.Event()
    sending.set()
    done = threading.Event()

    def beat():
        while not done.is_set():
            if sending.is_set():
                pub.publish(FleetHeartbeat())
            time.sleep(0.2)

    bt = threading.Thread(target=beat, daemon=True)
    bt.start()
    # 첫 생존 신호를 받을 때까지
    t0 = time.time()
    while not node.fms.ever and time.time() - t0 < 5.0:
        time.sleep(0.05)
    assert node.fms.ever
    yield node, sending
    done.set()
    bt.join(1.0)
    ex.shutdown()
    ex2.shutdown()
    node.destroy_node()
    pub_node.destroy_node()
    rclpy.shutdown()


def test_heartbeat_not_starved_while_backend_busy(running_arm):
    """작업이 잠금을 4.5 s 쥐어도(느린 직렬 통신) FMS_LOST 가 나지 않는다."""
    node, _ = running_arm
    reasons = []
    with node.lock:   # 작업 스레드가 직렬 통신으로 잠금을 쥔 상태
        t0 = time.time()
        while time.time() - t0 < 4.5:
            reasons.append(node.fms.reason())
            time.sleep(0.1)
    assert not any(reasons), set(reasons)


def test_real_heartbeat_loss_still_stops(running_arm):
    """생존 신호가 실제로 끊기면 약 3 s 뒤 FMS_LOST(안전 방향 유지)."""
    node, sending = running_arm
    sending.clear()
    t0 = time.time()
    while not node.fms.reason() and time.time() - t0 < 6.0:
        time.sleep(0.05)
    lost_after = time.time() - t0
    assert node.fms.reason() == 'FMS_LOST'
    assert 2.7 <= lost_after <= 4.0, lost_after
