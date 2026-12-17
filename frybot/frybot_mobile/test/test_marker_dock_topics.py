"""마커 도킹 명령·상태가 자기 로봇 것만 오가는지 시험(T-127).

[수정 2026-12-16] 작업 지시 64 신규: 전역 /dock/cmd 하나에 켜져 있는 도킹
프로그램이 모두 움직이던 문제. 실제 MobileController 노드를 만들고, 도킹
프로그램 자리에는 토픽만 듣고 말하는 대역 노드를 둔다.
"""
import threading
import time
import types

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String

from frybot_mobile import mobile_controller as mcm

# 대역 이름 -> 토픽 앞부분. old 는 전역 토픽을 쓰는 옛 도킹 프로그램
PREFIX = {'pinky1': '/pinky1', 'pinky3': '/pinky3', 'old': ''}


class _World:
    """pinky1 의 제어기와 도킹 프로그램 대역들."""

    def __init__(self) -> None:
        self.ctl = mcm.MobileController()
        # [수정 2026-12-17] T-133: 시뮬 대역이 듣지 않게 뺌(여기서는 직접 둠)
        self.ctl.destroy_subscription(self.ctl.sim.sub_dock)
        self.node = rclpy.create_node('fake_docks')
        self.heard = {k: [] for k in PREFIX}
        self.state, self.subs = {}, {}
        self.ex = MultiThreadedExecutor(num_threads=4)
        self.ex.add_node(self.ctl)
        self.ex.add_node(self.node)
        self.thread = threading.Thread(target=self.ex.spin)
        self.thread.start()

    def listen(self, *names: str) -> None:
        """이름의 도킹 프로그램 대역을 켜고 연결을 기다린다."""
        for k in names:
            self.state[k] = self.node.create_publisher(
                String, f'{PREFIX[k]}/dock/state', 10)
            self.subs[k] = self.node.create_subscription(
                String, f'{PREFIX[k]}/dock/cmd',
                lambda m, k=k: self.heard[k].append(m.data), 10)
        time.sleep(1.0)
        # [수정 2026-12-17] 작업 지시 71(T-134): 새로 켠 제어기가 남은 도킹을
        # 세우려고 자기 프로그램에만 stop 을 한 번 보냄
        assert self.heard == {'pinky1': ['stop'] * ('pinky1' in names),
                              'pinky3': [], 'old': []}
        self.heard['pinky1'].clear()

    def say(self, name: str, text: str) -> None:
        """대역이 상태를 낸다."""
        self.state[name].publish(String(data=text))
        time.sleep(0.3)

    def dock(self):
        """_marker_dock 을 따로 돌린다. (목표 대역, 결과 목록, 스레드)."""
        gh, out = types.SimpleNamespace(is_cancel_requested=False), []
        self.ctl.cur = gh
        t = threading.Thread(
            target=lambda: out.append(self.ctl._marker_dock(gh, 0.02, 5)))
        t.start()
        end = time.monotonic() + 5.0
        while not self.heard['pinky1'] and time.monotonic() < end:
            time.sleep(0.02)
        return gh, out, t

    def close(self) -> None:
        """실행기와 노드를 끈다."""
        self.ctl.estop = True  # 남은 _marker_dock 을 끝냄
        self.ex.shutdown()
        self.thread.join(5.0)
        self.node.destroy_node()
        self.ctl.destroy_node()


@pytest.fixture
def world(monkeypatch):
    """다른 실행과 섞이지 않는 도메인의 제어기와 대역."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('MARKER_DOCK', '1')
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v07')
    rclpy.init(args=['--ros-args', '-p', 'robot_id:=pinky1',
                     '-p', 'drive:=kinematic',
                     # [수정 2026-12-17] 작업 지시 69: 관제·위치 추정이
                     # 없는 시험이라 끊김을 보지 않음
                     '-p', 'fms_timeout:=0.0', '-p', 'tf_stale_sec:=0.0'],
               domain_id=78)
    w = _World()
    yield w
    w.close()
    rclpy.try_shutdown()


def test_dock_moves_only_this_robot_and_hears_only_its_state(world):
    """명령은 자기 로봇에게만 가고, 남의 DONE·FAIL 로 끝나지 않는다."""
    world.listen(*PREFIX)
    _, out, t = world.dock()
    assert world.heard == {'pinky1': ['dock 5'], 'pinky3': [], 'old': []}
    world.say('pinky1', 'SEARCH')
    for other in ('pinky3', 'old'):
        for text in ('SEARCH', 'DONE gap 2.0', 'FAIL x', 'stop'):
            world.say(other, text)
    assert out == [] and t.is_alive()
    world.say('pinky1', 'DONE gap 2.0')
    t.join(3.0)
    assert out == ['OK']


@pytest.mark.parametrize('why', ['estop', 'cancel', 'preempt', 'void'])
def test_stop_goes_to_its_own_docking_program(world, why):
    """비상 정지·취소·선점 때 stop 이 자기 로봇에게만 간다."""
    world.listen(*PREFIX)
    gh, out, t = world.dock()
    if why == 'estop':
        world.ctl.estop = True
    elif why == 'cancel':
        gh.is_cancel_requested = True
    elif why == 'preempt':
        world.ctl.cur = object()
    else:
        world.ctl.void = gh
    t.join(5.0)
    assert out == ['STOPPED']
    assert world.heard == {
        'pinky1': ['dock 5', 'stop'], 'pinky3': [], 'old': []}


# [수정 2026-12-17] T-133
def test_chargers_come_from_the_map(world):
    """충전소는 지도의 홈이면서 도크인 노드이고 조리대는 들지 않는다."""
    assert world.ctl.chargers == {'H1', 'H2', 'H3'}


def test_old_docking_program_counts_as_not_running(world):
    """전역 토픽을 듣는 옛 프로그램만 있으면 원래 이동으로 간다."""
    world.listen('old', 'pinky3')
    assert not world.ctl._md_ready(object())
    world.listen('pinky1')
    assert world.ctl._md_ready(object())
