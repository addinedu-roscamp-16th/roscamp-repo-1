"""가상 시리얼 응답을 실제 SDK에 전달해 로컬 ROS 2 Action·관절 토픽을 검사한다."""
from contextlib import ExitStack
import json
import os
import threading
import time
from unittest.mock import patch
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState

from check_sdk_transport import MemoryPort
from frybot_arm.cook_arm_driver import MyCobotBackend
from frybot_interfaces.action import ArmJob
from stage3_fake_actions import SimArm, get, wait


def main():
    if (not __debug__ or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'OFF'
            or os.environ.get('ROS_DOMAIN_ID') != '90'):
        raise RuntimeError('local only: domain 90 and discovery OFF required')
    with ExitStack() as stack:
        port = MemoryPort()
        stack.enter_context(patch('serial.Serial', return_value=port))
        from pymycobot.common import ProtocolCode as C
        sdk = MyCobotBackend('mock-only', 1000000)
        assert sdk.version == '4.0.7' and sdk.mc._serial_port is port
        port.replies = {
            C.IS_POWER_ON: [1], C.IS_ALL_SERVO_ENABLE: [1], C.IS_MOVING: [0],
            C.GET_ANGLES: [0]*12, C.GET_ERROR_INFO: [0], C.STOP: b'',
            C.POWER_ON: b'', C.SEND_ANGLES: b'', C.SET_GRIPPER_VALUE: b'',
            C.GET_GRIPPER_VALUE: [100], C.IS_GRIPPER_MOVING: [0],
        }
        prefix = '/sdk_' + uuid.uuid4().hex
        ros = ['--ros-args']
        for path in ('/cook_arm_a/arm_job', '/cook_arm_a/joint_states',
                     '/fms/heartbeat', '/fleet/arm_status'):
            ros.extend(['-r', path + ':=' + prefix + path])
        rclpy.init(args=ros)
        stack.callback(rclpy.try_shutdown)
        arm = SimArm('cook_arm_a')
        arm.backend = arm.runner.b = sdk
        client = rclpy.create_node('sdk_observer')
        samples = []
        client.create_subscription(JointState, '/cook_arm_a/joint_states',
                                   lambda msg: samples.append(time.monotonic()), 10)
        action = ActionClient(client, ArmJob, '/cook_arm_a/arm_job')
        executor = MultiThreadedExecutor(num_threads=4)
        for node in (arm, client):
            executor.add_node(node)
            stack.callback(node.destroy_node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        stack.callback(thread.join, 3)
        stack.callback(executor.shutdown, timeout_sec=3)
        assert action.wait_for_server(timeout_sec=4)
        wait(lambda: len(samples) >= 3)
        for label in ('pose:first', 'gripper:100', 'gripper:0'):
            port.writes.clear()
            start = len(samples)-1
            params = dict(play='steps', speed=10, keyframes=[dict(label=label, q=[0]*6)])
            goal = ArmJob.Goal(task_id='sim_only', arm_id='cook_arm_a', job='TOOL_STEP',
                               params_json=json.dumps(params))
            handle = get(action.send_goal_async(goal))
            assert handle.accepted
            reply = get(handle.get_result_async(), timeout=10)
            end = len(samples)
            wait(lambda: len(samples) >= end+2)
            gap = max(y-x for x, y in zip(samples[start:], samples[start+1:]))
            print(json.dumps(dict(label=label, reason=reply.result.reason, status=reply.status,
                                  max_gap_sec=round(gap, 3), gripper=port.writes[C.SET_GRIPPER_VALUE],
                                  power_on=port.writes[C.POWER_ON], stop=port.writes[C.STOP])))
            assert port.writes[C.POWER_ON] == 0
            assert port.writes[C.SET_GRIPPER_VALUE] == int(label.startswith('gripper'))
            assert port.writes[C.SEND_ANGLES] == int(label == 'pose:first')
            if label == 'gripper:0':
                assert reply.status == GoalStatus.STATUS_ABORTED and not reply.result.success
                assert reply.result.reason.startswith('GRIPPER_UNCONFIRMED')
                assert port.writes[C.STOP] == 3
            else:
                assert gap < 2.0 and reply.status == GoalStatus.STATUS_SUCCEEDED
                assert reply.result.success and not port.writes[C.STOP]


if __name__ == '__main__':
    main()
