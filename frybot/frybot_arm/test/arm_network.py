"""Installed drivers and Master in separate processes. Run via test_arm_network.py."""
import json
import math
import os
from pathlib import Path
import time
import unittest
import uuid

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
import launch
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rclpy.utilities import get_rmw_implementation_identifier
from sensor_msgs.msg import JointState
import yaml

from frybot_arm import ARM_IDS
from frybot_arm.core import wok_sync
from frybot_arm.core.arm_check import check_state
from frybot_arm.arm_motion import JOINTS
from frybot_arm.core.joint_motion import TRANSFER_ARM
from frybot_interfaces.action import ArmJob
from frybot_interfaces.msg import ArmStatus

ARMS = (*ARM_IDS, TRANSFER_ARM)
MASTER = 'frybot_arm'
STATUS = '/fleet/arm_status'
PREFIX = '/offline_' + uuid.uuid4().hex


def generate_test_description():
    if (os.environ.get('ROS_DOMAIN_ID') != '92'
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or 'ARM_TEST_REPORT' not in os.environ):
        raise RuntimeError('Use test_arm_network.py with loopback enabled')
    paths = [STATUS, '/fms/heartbeat', '/frybot_arm/arm_job', wok_sync.TOPIC]
    paths += [f'/{arm}/{suffix}' for arm in ARMS for suffix in ('arm_job', 'joint_states')]
    remaps = [(path, PREFIX + path) for path in paths]
    options = {}
    if os.environ.get('ARM_TEST_WOK') == '1':
        # 별도 임시 YAML로 가상 시작 상태만 설정한다. 준비 이동 없음.
        config = Path(get_package_share_directory('frybot_arm'))/'config'
        data = yaml.safe_load((config/'cook_arm_poses.yaml').read_text())
        for arm, rows in wok_sync.tracks().items():
            data['arms'][arm]['base'] = rows[0]
        data['motions'] = {k: str(config/v) for k, v in data['motions'].items()}
        poses = Path(os.environ['ARM_TEST_REPORT']).with_name('fake_poses.yaml')
        poses.write_text(yaml.safe_dump(data))
        options = dict(poses_file=str(poses), fake_move_sec=.05)
    nodes = [Node(package='frybot_arm', executable='cook_arm_driver', namespace=arm,
                  parameters=[dict(backend='fake', arm_id=arm, named_motions=True, **options)],
                  remappings=remaps) for arm in ARMS]
    nodes.append(Node(package='frybot_arm', executable='master_controller', remappings=remaps))
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()])


class TestArmNetwork(unittest.TestCase):
    def wait(self, future):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=6)
        self.assertTrue(future.done(), 'Action timed out')
        return future.result()

    def read(self, name, client):
        arm = ARMS[0] if name == MASTER else name
        goal = ArmJob.Goal(arm_id=arm, job='MOTION_READ_STATE',
                           task_id=uuid.uuid4().hex, params_json='{}')
        start = time.monotonic()
        handle = self.wait(client.send_goal_async(goal))
        self.assertTrue(handle.accepted)
        response = self.wait(handle.get_result_async())
        elapsed = time.monotonic() - start
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(response.result.success)
        self.assertTrue(response.result.reason.startswith('OK '))
        check_state(json.loads(response.result.reason[3:]))
        return round(elapsed * 1000, 3)

    def check_wok(self, client):
        history = {arm: [] for arm in ARMS}
        for arm in ARMS:
            self.node.create_subscription(
                JointState, PREFIX + f'/{arm}/joint_states',
                lambda msg, a=arm: history[a].append((time.monotonic(), list(msg.position))), 5)
        goal = ArmJob.Goal(arm_id='cook_cell', job=wok_sync.PAIR, task_id='offline-pair')
        start = time.monotonic()
        handle = self.wait(client.send_goal_async(goal))
        self.assertTrue(handle.accepted)
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result, timeout_sec=45)
        self.assertTrue(result.done())
        response = result.result()
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED, response.result.reason)
        self.assertTrue(response.result.success)
        # 수신된 관절각이 0.1도 이상 변한 표본끼리 150ms 안에 겹치는지 검사.
        changed = {}
        for arm, series in history.items():
            self.assertGreater(len(series), 100)
            changed[arm] = [t-start for (_, p), (t, q) in zip(series, series[1:])
                            if max(abs(x-y) for x, y in zip(p, q)) > math.radians(.1)]
        self.assertFalse(changed[TRANSFER_ARM])
        both = [round(t, 3) for t in changed[ARM_IDS[0]]
                if any(abs(t-u) < .15 for u in changed[ARM_IDS[1]])]
        self.assertTrue(any(8 < t < 11 for t in both), both)
        self.assertTrue(any(26 < t < 31 for t in both), both)
        self.assertFalse(any(22.3 < t < 24.3 for t in both), both)
        return dict(samples={a: len(s) for a, s in history.items()}, overlap_s=both)

    def test_state(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        self.node = rclpy.create_node('arm_network_test')
        self.addCleanup(self.node.destroy_node)
        rmw = get_rmw_implementation_identifier()
        self.assertEqual(rmw, os.environ['RMW_IMPLEMENTATION'])
        joints, statuses = {}, {}
        for arm in ARMS:
            self.node.create_subscription(
                JointState, PREFIX + f'/{arm}/joint_states',
                lambda msg, key=arm: joints.update({key: msg}), 1)
        self.node.create_subscription(
            ArmStatus, PREFIX + STATUS, lambda msg: statuses.update({msg.arm_id: msg}), 20)
        clients = {}
        start = time.monotonic()
        for name in (*ARMS, MASTER):
            client = ActionClient(self.node, ArmJob, PREFIX + f'/{name}/arm_job')
            self.addCleanup(client.destroy)
            clients[name] = client
        for name, client in clients.items():
            self.assertTrue(client.wait_for_server(timeout_sec=10), name)
        discovery = time.monotonic() - start
        for name, client in clients.items():
            self.read(name, client)  # warm-up
        samples = {name: [] for name in clients}
        for _ in range(int(os.environ['ARM_TEST_SAMPLES'])):
            for name, client in clients.items():
                samples[name].append(self.read(name, client))
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and (len(joints) < 3 or len(statuses) < 3):
            rclpy.spin_once(self.node, timeout_sec=.1)
        for arm in ARMS:
            self.assertEqual(list(joints[arm].name), list(JOINTS))
            self.assertEqual(len(joints[arm].position), 6)
            self.assertEqual(statuses[arm].error, '')
        for topic, count in [(STATUS, len(ARMS)), *((f'/{a}/joint_states', 1) for a in ARMS)]:
            publishers = self.node.get_publishers_info_by_topic(PREFIX + topic)
            self.assertEqual(len(publishers), count, topic)
            for pub in publishers:
                self.assertEqual(pub.qos_profile.reliability, ReliabilityPolicy.RELIABLE)
                self.assertEqual(pub.qos_profile.durability, DurabilityPolicy.VOLATILE)
        report = dict(rmw=rmw, discovery_ms=round(discovery*1000, 3), response_ms=samples)
        if os.environ.get('ARM_TEST_WOK') == '1':
            report['wok'] = self.check_wok(clients[MASTER])
        Path(os.environ['ARM_TEST_REPORT']).write_text(json.dumps(report))


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
