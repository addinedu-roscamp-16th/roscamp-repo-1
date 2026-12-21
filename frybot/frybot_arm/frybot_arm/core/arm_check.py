"""설치 후 현장 점검. 기본은 ROS 초기화조차 하지 않는 계획 출력이다."""
import argparse
import json
import os
from pathlib import Path
import threading
import time
import uuid

from frybot_arm import MASTER_ACTION
from frybot_arm.core import joint_motion


def home_target(arm, start):
    joint_motion.check_angles(start)
    steps = joint_motion.record(joint_motion.jobs_for(arm)['home'])
    plan = joint_motion.plan(steps, start, arm == 'cook_arm_a')
    if any(kind != 'moveJ' or max(abs(x-y) for x, y in zip(q, start)) > 15
           for kind, q in plan):
        raise ValueError('HOME 접근 범위 밖 또는 관절 이동 외 단계 포함')
    return plan[-1][1]


def check_state(state, expected=None, tolerance=.5):
    angles = state['angles_deg']
    joint_motion.check_angles(angles)
    for key, value in dict(error=0, moving=0, servo_link=1, power=1, free_mode=0).items():
        if type(state.get(key)) is not int or state[key] != value:
            raise ValueError(f'{key}={state.get(key)!r}')
    if state.get('servo_status') != [0]*6 or state.get('last_servo_command') == 'RELEASE_SENT':
        raise ValueError('서보 상태 확인 필요')
    if expected is not None and max(abs(a-b) for a, b in zip(angles, expected)) >= tolerance:
        raise ValueError('자세 불일치')
    return angles


def run_check(arm, request, expected=None, *, gripper=False):
    """request는 ArmJob 하나를 한 번 전송하고 성공 사유를 반환한다."""
    def read():
        return json.loads(request('MOTION_READ_STATE', {})[3:])

    if gripper:
        if arm != 'cook_arm_a' or expected is not None:
            raise ValueError('aa85 그리퍼 조회 전용')
        state = read()
        check_state(state)
        sample = state.get('gripper')
        if not isinstance(sample, dict) or sample.get('valid') is not True or (
                type(sample.get('value')) is not int or not 0 <= sample['value'] <= 100
                or type(sample.get('moving')) is not int or sample['moving'] != 0):
            raise ValueError(f'그리퍼 위치 또는 정지 미확인 {sample!r}')
        return
    target = home_target(arm, expected) if expected is not None else None
    check_state(read(), expected)
    if request(joint_motion.READY_JOB, {}) != joint_motion.READY_OK:
        raise ValueError('준비 확인 미지원')
    if target is not None:
        request('MOTION_HOME', dict(speed=5, expected_start_deg=expected))
        check_state(read(), target, tolerance=3.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('arm', choices=joint_motion.DEVICE_IDS)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--state', action='store_true')
    mode.add_argument('--gripper', action='store_true', help='aa85 위치와 정지 상태만 조회')
    mode.add_argument('--execute-home', action='store_true')
    parser.add_argument('--expect-deg', type=float, nargs=6)
    parser.add_argument('--master', action='store_true')
    parser.add_argument('--log-dir', type=Path,
                        default=Path.home()/'.local/state/frybot/checks')
    args = parser.parse_args()
    arm = joint_motion.DEVICE_IDS[args.arm]
    if args.gripper and (args.arm != 'aa85' or args.master):
        parser.error('--gripper는 aa85 직접 조회 전용입니다.')
    if arm == joint_motion.TRANSFER_ARM and (args.master or args.execute_home):
        parser.error('aa1f는 직접 상태 조회만 지원합니다. HOME 동작은 등록되지 않았습니다.')
    if args.execute_home != (args.expect_deg is not None):
        parser.error('--execute-home 과 --expect-deg 6개를 함께 지정하세요.')
    if not args.state and not args.execute_home and not args.gripper:
        print(f'{arm} PLAN ONLY. ROS 연결 없음. --state는 조회.'
              + (' --execute-home은 실물 이동 가능.' if arm != joint_motion.TRANSFER_ARM else ''))
        return
    if args.execute_home:
        home_target(arm, args.expect_deg)
    if not os.environ.get('ROS_DOMAIN_ID'):
        parser.error('ROS_DOMAIN_ID 명시 필요')
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from frybot_interfaces.action import ArmJob
    from frybot_arm.core.action_wait import dispatch

    endpoint = MASTER_ACTION if args.master else f'/{arm}/arm_job'
    run = uuid.uuid4().hex
    args.log_dir.mkdir(parents=True, exist_ok=True)
    path = args.log_dir / f'{args.arm}-{run}.jsonl'
    print(path, flush=True)
    with path.open('x', encoding='utf-8') as log:
        def record(**data):
            line = json.dumps(dict(time=time.time(), arm=arm, endpoint=endpoint,
                                   domain=os.environ['ROS_DOMAIN_ID'], **data), ensure_ascii=False)
            print(line, file=log, flush=True)
            print(line, flush=True)

        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('arm_check_' + run[:8])
        client = ActionClient(node, ArmJob, endpoint)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()

        def request(job, params):
            task = uuid.uuid4().hex
            record(job=job, task=task, params=params)
            goal = ArmJob.Goal(arm_id=arm, job=job, task_id=task, params_json=json.dumps(params))
            why, results = dispatch({arm: client}, {arm: (goal, None)}, lambda: '',
                                    node.get_logger(), server_wait=5, accept_sec=5,
                                    result_sec=45 if job == 'MOTION_HOME' else 10)
            if why:
                raise RuntimeError(why)
            reason = results[arm].reason
            record(job=job, task=task, result=reason)
            return reason

        try:
            run_check(arm, request, args.expect_deg, gripper=args.gripper)
            record(outcome='OK')
        except (Exception, KeyboardInterrupt) as exc:
            record(outcome='FAILED', reason=f'{type(exc).__name__} {exc}')
            raise SystemExit(1) from exc
        finally:
            executor.shutdown(timeout_sec=2.)
            thread.join(2.)
            client.destroy()
            node.destroy_node()
            rclpy.try_shutdown()
