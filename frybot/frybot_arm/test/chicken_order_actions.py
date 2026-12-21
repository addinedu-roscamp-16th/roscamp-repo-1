"""격리한 Task Manager → Master → 가상 양팔 주문 시험. CHICKEN_ORDER_SIM.md 참고."""
import argparse
from contextlib import ExitStack
import json
import os
import threading
from unittest.mock import patch
import uuid

import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String

from frybot_arm import ARM_IDS, MASTER_ACTION, cook_arm_driver, tool_motion
from frybot_arm.master_controller import ArmMasterController
from frybot_control.task_manager_node import TaskManager
from frybot_interfaces.srv import SubmitTask
from stage3_fake_actions import CONFIG, SimArm, get, wait


def run(case):
    if (not __debug__ or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'OFF'
            or os.environ.get('ROS_DOMAIN_ID') != '89'):
        raise RuntimeError('가상 시험은 domain 89, discovery OFF에서만 실행합니다.')
    os.environ['FRYBOT_MAP_ID'] = 'test_map_v06b'
    prefix = '/sim_' + uuid.uuid4().hex
    ros = ['--ros-args', '-p', 'cooking:=true', '-p', 'auto_home:=false',
           '-p', 'cook_time_scale:=300.0']
    paths = [MASTER_ACTION, '/fms/heartbeat', '/fleet/arm_status', '/fms/submit_task',
             '/fms/task_events', '/frybot/event_log', '/fms/command']
    paths += [f'/{a}/{name}' for a in ARM_IDS for name in ('arm_job', 'joint_states')]
    for path in paths:
        ros.extend(['-r', f'{path}:={prefix}{path}'])
    with ExitStack() as stack:
        stack.enter_context(patch.object(cook_arm_driver, 'MyCobotBackend',
                                         side_effect=RuntimeError('real backend forbidden')))
        rclpy.init(args=ros)
        stack.callback(rclpy.try_shutdown)
        client = rclpy.create_node('chicken_order_probe')
        events = []
        client.create_subscription(String, '/frybot/event_log',
                                   lambda msg: events.append(json.loads(msg.data)), 100)
        submit = client.create_client(SubmitTask, '/fms/submit_task')
        manager = TaskManager()
        master = ArmMasterController()
        a, b = [SimArm(arm) for arm in ARM_IDS]
        executor = MultiThreadedExecutor(num_threads=10)
        for node in (client, manager, master, a, b):
            executor.add_node(node)
            stack.callback(node.destroy_node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        stack.callback(thread.join, 3)
        stack.callback(executor.shutdown, timeout_sec=3)
        assert submit.wait_for_service(timeout_sec=4)
        assert manager.arm['cook_arm_a'].wait_for_server(timeout_sec=4)
        wait(lambda: master._fms.ever and a.fms.ever and b.fms.ever)
        menu = 'FRIED' if case in ('drift', 'fault') else case
        if case == 'fault':
            a.backend.error_code = 19
        res = get(submit.call_async(SubmitTask.Request(
            task_type='COOK', menu=menu, table_id=1, order_id=1, item_id=1)))
        assert res.accepted, res.message
        task = manager.core.tasks[res.task_id]

        def logs(event):
            return [e for e in events if e.get('task_id') == res.task_id and e['event'] == event]

        def moves(node):
            return [entry[:2] for entry in node.backend.log
                    if entry[0] in ('send_angles', 'gripper', 'stream')]

        if case not in ('fault', 'FRIED_RICE'):
            wait(lambda: any(e['result'] == 'FRYING' for e in logs('COOK_STEP'))
                 or task.state == 'SUSPENDED', timeout=35)
            assert task.state != 'SUSPENDED', task.reason
            assert len(moves(a)) == 11
            if case == 'drift':
                # 대기 중 다른 작업으로 자세가 바뀐 경우를 가상 관절에만 주입한다.
                with a.backend._lock:
                    a.backend._to[0] += 10
            wait(lambda: bool(logs('DONENESS')), timeout=12)
        wait(lambda: task.state in ('SUSPENDED', 'DONE'), timeout=90)
        wait(lambda: logs('COOK_READY') if task.state == 'DONE'
             else logs('COOK_STEP'))
        jobs = [e['result'] for e in logs('COOK_STEP')]
        print('RESULT', case, task.state, task.reason, jobs, len(moves(a)), len(moves(b)),
              flush=True)
        config = tool_motion.load_config(str(CONFIG / 'cell_motions.yaml'))
        if case == 'FRIED_RICE':
            assert jobs == ['COOK_FRIED_RICE']
            assert task.state == 'DONE' and len(logs('COOK_READY')) == 1
            assert (len(moves(a)), len(moves(b))) == (44, 6)
            return
        common = ['LOAD_BASKET', 'DROP_IN_FRYER', 'FRYING', 'LIFT_DRAIN']
        if case == 'FRIED':
            assert jobs == common + ['PLATE', 'PLACE_HANDOFF']
            assert task.state == 'DONE' and len(logs('COOK_READY')) == 1
            assert logs('COOK_READY')[0]['zone_id'] == 'FRY_PICKUP'
            count = 31
        else:
            assert task.state == 'SUSPENDED' and not logs('COOK_READY')
            expected, reason, count = {
                'SEASONED': (common + ['TO_WOK'], 'NO_POSE', 13),
                'drift': (common, 'ENTRY_MISMATCH', 11),
                'fault': (['LOAD_BASKET'], 'COLLISION_PROTECTION', 0),
            }[case]
            assert jobs == expected and task.reason.startswith(reason), task.reason
        if case != 'fault':
            steps = logs('COOK_STEP')
            # 600초 / 300배 + 익힘 응답 대기. 팔에서 이 시간을 다시 기다리지 않는다.
            assert steps[3]['timestamp'] - steps[2]['timestamp'] >= 2.0
            assert steps[2]['timestamp'] < logs('DONENESS')[0]['timestamp'] <= steps[3]['timestamp']
        source = config['FRIED_CHICKEN_1215_02_STEPS']['steps'][:count]
        assert moves(a) == [('send_angles' if k == 'pose' else k, v) for _, k, v in source]
        assert not moves(b)
        assert not any(e[0] == 'clear_error_information' for e in a.backend.log)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('case', choices=['FRIED', 'SEASONED', 'drift', 'fault', 'FRIED_RICE'])
    run(parser.parse_args().case)
