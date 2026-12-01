"""서빙 팔 대역 노드 serving_arm_sim(ROS 액션으로 확인).

[수정 2026-12-01] 신규: mobile_controller 안의 대역을 별도 노드로 뺀 것.
같은 프로세스에서 노드와 액션 클라이언트를 띄워 성공·피드백·취소를 본다.
"""
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from frybot_interfaces.action import ArmJob
from frybot_mobile.serving_arm_sim import ServingArmSim


@pytest.fixture()
def arm():
    """대역 노드와 클라이언트 노드를 띄운 실행기(별도 스레드)."""
    rclpy.init()
    sim = ServingArmSim()
    cli_node = Node('serving_arm_sim_test_client')
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(sim)
    ex.add_node(cli_node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    cli = ActionClient(cli_node, ArmJob, '/pinky1/serving_arm/arm_job')
    assert cli.wait_for_server(timeout_sec=5.0)
    yield cli
    ex.shutdown()
    sim.destroy_node()
    cli_node.destroy_node()
    rclpy.shutdown()


def _wait(future, timeout=5.0):
    """future 가 끝날 때까지 기다린다."""
    t0 = time.time()
    while not future.done() and time.time() - t0 < timeout:
        time.sleep(0.01)
    assert future.done()
    return future.result()


def _goal(job='LOAD', duration=0.3):
    """ArmJob 목표."""
    return ArmJob.Goal(task_id='S0001', arm_id='pinky1', job=job,
                       duration=duration, params_json='{}')


def test_job_succeeds_after_duration_with_feedback(arm):
    """duration 이 지나면 성공(OK), 그동안 진행률 피드백."""
    fbs = []
    t0 = time.time()
    gh = _wait(arm.send_goal_async(
        _goal(), feedback_callback=lambda f: fbs.append(f.feedback)))
    assert gh.accepted
    res = _wait(gh.get_result_async()).result
    assert res.success and res.reason == 'OK'
    assert time.time() - t0 >= 0.3
    assert fbs and fbs[0].phase == 'LOAD'
    assert all(0.0 <= f.progress < 1.0 for f in fbs)


def test_cancel_stops_job(arm):
    """취소하면 멈추고 CANCELED."""
    gh = _wait(arm.send_goal_async(_goal(duration=5.0)))
    time.sleep(0.2)
    _wait(gh.cancel_goal_async())
    res = _wait(gh.get_result_async())
    assert not res.result.success and res.result.reason == 'CANCELED'


def test_zero_duration_uses_minimum(arm):
    """duration 0(접기·펴기 등)은 최소 0.2 s 뒤 성공."""
    t0 = time.time()
    gh = _wait(arm.send_goal_async(_goal(job='REST', duration=0.0)))
    res = _wait(gh.get_result_async()).result
    assert res.success and time.time() - t0 >= 0.2
