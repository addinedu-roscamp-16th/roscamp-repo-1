"""Offline ROS 2 ArmJob integration checks. Run as a script from frybot_arm."""
import argparse
from concurrent.futures import Future
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import threading
import time
from unittest.mock import Mock, patch
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient, ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.executors import MultiThreadedExecutor

from frybot_arm import ARM_IDS, MASTER_ACTION
from frybot_arm.core import joint_motion
from frybot_arm import cook_arm_driver as driver
from frybot_arm.master_controller import ArmMasterController
from frybot_interfaces.action import ArmJob
from frybot_interfaces.msg import ArmStatus
from sensor_msgs.msg import JointState
from frybot_arm.core import arm_check, wok_sync
from frybot_arm.arm_motion import JOINTS

A, B = ARM_IDS
CELL = 'cook_cell'
TRANSFER = 'jetcobot_aa1f'
CONFIG = Path(get_package_share_directory('frybot_arm')) / 'config'


class SimArm(driver.CookArmDriver):
    def __init__(self, arm):
        self.settings = dict(backend='fake', arm_id=arm, named_motions=True,
                             fake_move_sec=0.05, poses_file=str(CONFIG / 'cook_arm_poses.yaml'))
        super().__init__()
        assert type(self.backend) is driver.FakeBackend

    def declare_parameter(self, name, value=None, *args, **kwargs):
        return super().declare_parameter(name, self.settings.get(name, value), *args, **kwargs)


def wait(predicate, timeout=5):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            raise TimeoutError('stage3 wait')
        time.sleep(.01)


def get(future, timeout=5):
    wait(future.done, timeout)
    return future.result()


def reset(node, q=None):
    b = node.backend
    with b._lock:
        b._from = b._to = list(q if q is not None else node.cfg['base'])
        b._t0 = 0.
        b.error_code = 0
    node.runner.last_t = 0.


class Suite:
    def __init__(self, stack, devices=ARM_IDS):
        self.arms = {arm: SimArm(arm) for arm in devices}
        self.master = ArmMasterController()
        client = rclpy.create_node('stage3_client')
        self.states, self.positions = {}, {}
        client.create_subscription(ArmStatus, '/fleet/arm_status',
                                   lambda m: self.states.update({m.arm_id: m}), 10)
        for arm in devices:
            client.create_subscription(JointState, f'/{arm}/joint_states',
                                       lambda m, a=arm: self.positions.update({a: m}), 10)
        self.clients = {a: ActionClient(client, ArmJob, f'/{a}/arm_job') for a in devices}
        self.clients[CELL] = ActionClient(client, ArmJob, MASTER_ACTION)
        self.executor = MultiThreadedExecutor(num_threads=12)
        for n in [*self.arms.values(), self.master, client]:
            self.executor.add_node(n)
            stack.callback(n.destroy_node)
        thread = threading.Thread(target=self.executor.spin, daemon=True)
        thread.start()
        stack.callback(thread.join, 3)
        stack.callback(self.executor.shutdown, timeout_sec=3)
        self.count = 0
        for c in self.clients.values():
            assert c.wait_for_server(timeout_sec=4)

    def call(self, arm, job, params=None, *, via=False, expect='OK', hook=None,
             case='', limit=75):
        self.count += 1
        start = time.monotonic()
        feedback = []
        logs = {a: len(n.backend.log) for a, n in self.arms.items()}
        req = ArmJob.Goal(task_id=f'stage3-{self.count}', arm_id=arm, job=job,
                          params_json=json.dumps(params or {}))
        c = self.clients[CELL if via else arm]
        handle = get(c.send_goal_async(req, feedback_callback=lambda f: feedback.append(
            (f.feedback.phase, f.feedback.progress))))
        assert handle.accepted, (arm, job, 'rejected')
        future = handle.get_result_async()
        if hook:
            hook(handle)
        reply = get(future, limit)
        reason = reply.result.reason
        events = {a: n.backend.log[logs[a]:] for a, n in self.arms.items()}
        moves = {a: [e for e in items if e[0] in ('send_angles', 'gripper', 'stream')]
                 for a, items in events.items()}
        row = dict(case=case or job, arm=arm, route='master' if via or arm == CELL else 'direct',
                   status=reply.status, result=reason.split()[0].rstrip(':'), feedback=len(feedback),
                   actions=[len(moves[a]) for a in self.arms], sec=round(time.monotonic()-start, 2))
        print('RESULT', json.dumps(row))
        expected_status = {'OK': GoalStatus.STATUS_SUCCEEDED,
                           'CANCELED': GoalStatus.STATUS_CANCELED}.get(expect, GoalStatus.STATUS_ABORTED)
        assert reply.status == expected_status and reply.result.success == (expect == 'OK'), reason
        assert reason.split()[0].rstrip(':') == expect, reason
        assert all(0 <= p <= 1 for _, p in feedback)
        if expect == 'OK' and job != joint_motion.READY_JOB:
            assert feedback, job
        if arm in self.arms:
            assert all(not events[a] for a in self.arms if a != arm)
        if expect in ('J6_BOUNDARY', 'SERVO_RELEASED', 'ARM_OFFLINE'):
            assert not any(events.values()), events
        return reason, events, moves

    def transfer(self):
        """aa1f의 접시 명령은 양팔에 보낼 수 없다.

        [수정 2026-12-18] aa1f transfer_plate 는 카메라 동작이 됨: 초기 자세가 아니면
        움직이지 않음(ENTRY_MISMATCH). 고정값 13단계는 이 동작이 대체함.
        """
        job = 'MOTION_TRANSFER_PLATE'
        for arm in ARM_IDS:
            req = ArmJob.Goal(arm_id=arm, job=job, params_json='{}')
            assert not get(self.clients[arm].send_goal_async(req)).accepted
        for target, other in [(CELL, job), (TRANSFER, 'TOOL_STEP'),
                              (TRANSFER, 'MOTION_COOK_FRIED_CHICKEN')]:
            req = ArmJob.Goal(arm_id=TRANSFER, job=other, params_json='{}')
            assert not get(self.clients[target].send_goal_async(req)).accepted

        def read(name, params):
            req = ArmJob.Goal(arm_id=TRANSFER, job=name, params_json=json.dumps(params))
            handle = get(self.clients[TRANSFER].send_goal_async(req))
            assert handle.accepted
            reply = get(handle.get_result_async())
            assert reply.status == GoalStatus.STATUS_SUCCEEDED and reply.result.success
            return reply.result.reason

        arm_check.run_check(TRANSFER, read)
        assert not any(n.backend.log for n in self.arms.values())
        _, _, moves = self.call(TRANSFER, job, expect='ENTRY_MISMATCH')
        assert not moves[TRANSFER], moves[TRANSFER]
        wait(lambda: TRANSFER in self.states and TRANSFER in self.positions)

    def graph_loss(self):
        """실제 rclpy 하위 서버가 수락 후 결과를 보내지 않고 사라지는 경우."""
        endpoint = '/lost_' + uuid.uuid4().hex
        peer = rclpy.create_node('transient_arm')
        pending = []
        server = ActionServer(peer, ArmJob, endpoint, execute_callback=lambda _: None,
                              handle_accepted_callback=pending.append)
        executor = SingleThreadedExecutor()
        executor.add_node(peer)
        client = ActionClient(self.master, ArmJob, endpoint)
        try:
            def drop(_):
                deadline = time.monotonic() + 3.
                while not pending and time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.05)
                assert len(pending) == 1
                # 결과 서비스 요청을 받아 실제 수락 응답 전달을 확인한다.
                for _ in range(4):
                    executor.spin_once(timeout_sec=.05)
                executor.remove_node(peer)
                server.destroy()
                wait(lambda: not client.server_is_ready(), 2)
            with patch.dict(self.master._arms, {A: client}):
                self.call(A, 'MOTION_HOME', via=True, expect='ARM_OFFLINE',
                          case='rclpy_server_destroy', hook=drop, limit=7)
                assert A in self.master._unconfirmed
        finally:
            client.destroy()
            executor.shutdown(timeout_sec=1.)
            peer.destroy_node()

    def transition(self):
        # [수정 2026-12-19] aa85 serve_rice_2(옛 POSE_60) 폐기로 'serve_rice_2 -> PICK_PLATE' J6 막힘 경우를 뺌
        # 잘못된 시작각, 검증 전 서보 해제 이력 모두 명령 전 차단.
        reset(self.arms[A])
        with patch.object(self.arms[B], 'servo_cmd', driver.SERVO_RELEASE_SENT):
            _, events, _ = self.call(CELL, 'CELL_HOME', expect='SERVO_RELEASED',
                                     case='cell_partner_released')
            assert not any(events.values())

    def wok_fault(self):
        tracks = wok_sync.tracks()

        def prepare():
            for a, n in self.arms.items():
                reset(n, tracks[a][0])
                n.backend.log.clear()

        def started(handle):
            wait(lambda: all(any(e[0] == 'stream' for e in n.backend.log)
                             for n in self.arms.values()), 4)
            duplicate = ArmJob.Goal(arm_id=CELL, job=wok_sync.PAIR)
            assert not get(self.clients[CELL].send_goal_async(duplicate)).accepted

        prepare()
        reset(self.arms[A])
        _, _, moves = self.call(CELL, wok_sync.PAIR, case='wok_wrong_start',
                                expect='ENTRY_MISMATCH')
        assert not any(moves.values())
        prepare()
        self.arms[B].backend.error_code = 19
        _, events, _ = self.call(CELL, wok_sync.PAIR, case='wok_fault_before',
                                  expect='COLLISION_PROTECTION')
        assert not any(events.values())

        def fault(handle):
            started(handle)
            self.arms[B].backend.error_code = 19

        def cancel(handle):
            started(handle)
            assert get(handle.cancel_goal_async()).goals_canceling

        def disconnect(handle):
            started(handle)
            with self.arms[A].wok_clock.cv:
                self.arms[A].wok_clock.session = None

        for case, hook, why in [('wok_fault_during', fault, 'COLLISION_PROTECTION'),
                                ('wok_cancel', cancel, 'CANCELED'),
                                ('wok_lost_clock', disconnect, 'WOK_CLOCK_LOST')]:
            prepare()
            _, events, _ = self.call(CELL, wok_sync.PAIR, hook=hook, case=case,
                                      expect=why, limit=8)
            for arm, log in events.items():
                index = log.index(('stop',))
                assert not any(e[0] == 'stream' for e in log[index:])
                assert self.arms[arm].backend.get_fresh_mode() == 0

        # 시작 자세로 되돌아오는 동작도 중간에 추종하지 못하면 실패해야 한다.
        prepare()
        with patch.object(self.arms[B].backend, 'get_angles', return_value=tracks[B][0]):
            _, events, _ = self.call(CELL, wok_sync.PAIR, case='wok_stalled',
                                      expect='WOK_TRACKING_ERROR', limit=15)
        assert all(('stop',) in e for e in events.values())
        prepare()
        _, _, moves = self.call(CELL, wok_sync.PAIR, {'speed': 31},
                                case='wok_speed_limit', expect='BAD_PARAMS')
        assert not any(moves.values())

    def wok_full(self):
        self.wok(True)

    def wok_order(self):
        """관제 주문 1건을 실제 ArmJob 클라이언트와 가짜 구동부로 끝까지 보낸다."""
        from frybot_control.fleet_core import FleetCore, FleetIO
        from frybot_control.task_manager_node import TaskManager

        job = 'COOK_FRIED_RICE'
        assert self.master._motions[job]['wok_preview']
        # 한쪽이라도 FakeBackend 확인에 실패하면 원본 1단계도 보내지 않는다.
        with patch.object(self.arms[B], 'backend', Mock(log=self.arms[B].backend.log)):
            _, _, moves = self.call(CELL, job, expect='SIM_ONLY', case='mixed_backend')
            assert not any(moves.values())
        io = Mock(spec=FleetIO)
        io.arm = {CELL: self.clients[CELL]}
        io.arm_goal = {}
        io.arm_job.side_effect = lambda *args: TaskManager.arm_job(io, *args)
        core = io.core = FleetCore(io, robot_ids=(), pv_base=0, cooking=True)
        task = core.submit_task('COOK', menu='FRIED_RICE', table_id=1)

        def order():
            start = time.monotonic()
            core.tick(1.)
            io.arm_job.assert_called_once()
            assert io.arm_job.call_args.args[:3] == (CELL, task, job)
            assert core.res_owner['ARM_A'] == core.res_owner['ARM_B'] == task
            wait(lambda: not core.cook_jobs[0].busy, 155)
            elapsed = time.monotonic() - start
            assert elapsed < core.cook_jobs[0].deadline - 1.
            core.tick(1. + elapsed)
            assert core.tasks[task].state == 'DONE', core.tasks[task].reason
            io.arm_job.assert_called_once()
            assert not io.arm_goal
            assert any(c.args[0] == 'COOK_READY' for c in io.log.call_args_list)
            self.count += 1
            print('ORDER', task, job, 'DONE', round(elapsed, 2))

        self.wok(True, order)

    def wok(self, preview=False, order=None):
        job = 'COOK_FRIED_RICE' if order else (wok_sync.PREVIEW if preview else wok_sync.PAIR)
        rows = wok_sync.tracks(preview)
        samples = {a: [] for a in ARM_IDS}
        with ExitStack() as stack:
            for arm, node in self.arms.items():
                if not preview:
                    reset(node, rows[arm][0])

                def trace(q, speed, a=arm, original=node.backend.stream_angles):
                    samples[a].append((time.monotonic(), q))
                    original(q, speed)

                stack.enter_context(patch.object(node.backend, 'stream_angles', trace))
            if order:
                for node in self.arms.values():
                    node.backend.log.clear()
                order()
                events = {a: n.backend.log for a, n in self.arms.items()}
                moves = {a: [e for e in log if e[0] in ('send_angles', 'gripper', 'stream')]
                         for a, log in events.items()}
            else:
                _, events, moves = self.call(CELL, job, limit=155)
        if preview:
            steps = self.master._motions['COOK_FRIED_RICE']['steps']
            for arm in ARM_IDS:
                ordinary = [(e[0], e[1]) for e in moves[arm] if e[0] != 'stream']
                assert ordinary == [('send_angles' if kind == 'pose' else kind, v)
                                    for a, kind, v in steps if a == arm]
                first_stream = next(i for i, e in enumerate(moves[arm]) if e[0] == 'stream')
                assert first_stream == sum(a == arm for a, _, _ in steps[:19])
        else:
            assert all(e[0] == 'stream' for arm in ARM_IDS for e in moves[arm])
        for arm in ARM_IDS:
            assert samples[arm][-1][1] == rows[arm][-1]
            assert self.arms[arm].backend.get_fresh_mode() == 0
            assert not any(e[0] == 'stop' for e in events[arm])
        skew = abs(samples[A][0][0]-samples[B][0][0])
        assert skew < .1, skew
        first = samples[B][0][0] + (5 if preview else 0)
        # 두 팔의 목표가 같은 0.1초 구간 안에 실제로 바뀐 횟수
        moving = [{int((t-first)*10) for t, q in samples[a]} for a in ARM_IDS]
        overlap = sorted(moving[0] & moving[1] & set(range(308)))
        print('WOK', job, 'start_ms', round(skew*1000, 2),
              'stream', [len(samples[a]) for a in ARM_IDS], 'overlap_bins', overlap)
        assert any(81 <= i < 104 for i in overlap)
        assert any(263 <= i < 304 for i in overlap)
        assert not any(219 <= i < 243 for i in overlap)

    def smoke(self):
        wait(lambda: len(self.positions) == len(self.states) == 2)
        for a, node in self.arms.items():
            msg = self.positions[a]
            assert msg.name == JOINTS
            assert math.dist([math.degrees(v) for v in msg.position], node.cfg['base']) < .001
            assert self.states[a].state == 'IDLE' and not self.states[a].error
            print('TOPIC', a, self.states[a].state, list(msg.position))
            def request(job, params):
                return self.call(a, job, params, via=True, case='check_' + job)[0]
            arm_check.run_check(a, request, list(node.cfg['base']))
            assert sum(e[0] == 'send_angles' for e in node.backend.log) == 2
            assert not any(e[0] == 'gripper' for e in node.backend.log)
            wrong = ArmJob.Goal(arm_id=B if a == A else A, job='TOOL_STEP')
            assert not get(self.clients[a].send_goal_async(wrong)).accepted
        _, events, _ = self.call(A, 'MOTION_HOME', dict(expected_start_deg=[10.]*6),
                                 via=True, expect='START_CHANGED', case='stale_home')
        assert not any(events.values())
        goals = [ArmJob.Goal(arm_id=a, job='MOTION_HOME', task_id='concurrent_'+a)
                 for a in ARM_IDS]
        handles = [get(self.clients[CELL].send_goal_async(g)) for g in goals]
        assert all(h.accepted for h in handles)
        assert not get(self.clients[CELL].send_goal_async(goals[0])).accepted
        for h in handles:
            result = get(h.get_result_async())
            assert result.status == GoalStatus.STATUS_SUCCEEDED and result.result.success
        print('CONCURRENT independent arms OK, overlap rejected')
        with patch.object(self.arms[B].backend, 'is_all_servo_enable', return_value=-1):
            _, events, _ = self.call(CELL, 'CELL_HOME', expect='SERVO_LINK_UNCONFIRMED',
                                     case='cell_link_loss')
            assert not any(events.values())

    def named(self):
        for a, node in self.arms.items():
            for name, action in joint_motion.jobs_for(a).items():
                job = 'MOTION_' + name.upper()
                steps = joint_motion.plan(joint_motion.record(action),
                                           node.backend.get_angles(), node.cfg['gripper'])
                _, events, moves = self.call(a, job)
                assert events[a][0] == ('focus_all_servos',)
                expected = []
                first = True
                for kind, value in steps:
                    if kind == 'moveJ':
                        expected.append(('send_angles', value, 20 if first else node.cfg['speed']))
                        first = False
                    if kind == 'gripper':
                        expected.append(('gripper', value, node.cfg['speed']))
                assert moves[a] == expected
                if not first:
                    target = [s[1] for s in expected if s[0] == 'send_angles'][-1]
                    assert max(abs(x-y) for x, y in zip(target, node.backend.get_angles())) < .01

    def cell(self):
        for a in ARM_IDS:
            self.call(a, 'MOTION_HOME', via=True)
        for job, m in self.master._motions.items():
            if job in wok_sync.JOBS:
                # 시간 동기화 작업은 별도 wok / wok_full에서 두 팔의 동시 이동까지 검사한다.
                continue
            for node in self.arms.values():
                reset(node)
            _, _, moves = self.call(CELL, job)
            for a in ARM_IDS:
                expected = [('send_angles' if k == 'pose' else 'gripper', v)
                            for arm, k, v in m['steps'] if arm == a]
                assert [e[:2] for e in moves[a]] == expected, (job, a)

    def loss(self):
        """After acceptance, simulate disappearance without dropping the test executor."""
        for arm, job in [(CELL, 'PICK_PLATE'), (B, 'MOTION_HOME')]:
            result = Future()
            accepted = Future()
            child = Mock(accepted=True)
            child.get_result_async.return_value = result
            accepted.set_result(child)
            client = Mock()
            client.wait_for_server.return_value = True
            client.server_is_ready.return_value = False
            lost = A if arm == CELL else arm
            real = self.master._arms[lost]
            client.send_goal_async.side_effect = lambda g, **kw: (
                real.send_goal_async(g, **kw) if g.job == joint_motion.READY_JOB else accepted)

            with patch.dict(self.master._arms, {lost: client}):
                self.call(arm, job, via=True, expect='ARM_OFFLINE', case='loss_' + arm, limit=5)
                print('LOSS', arm, 'watchdog_used', result.done(),
                      'checks', client.server_is_ready.call_count,
                      'cancel', child.cancel_goal_async.call_count)
                assert not result.done() and client.server_is_ready.called
                child.cancel_goal_async.assert_called_once_with()
                assert lost in self.master._unconfirmed
                repeat = ArmJob.Goal(arm_id=lost, job='MOTION_HOME')
                assert not get(self.clients[CELL].send_goal_async(repeat)).accepted

    def legacy(self):
        _, _, moves = self.call(A, 'PLACE_HANDOFF', via=True)
        assert [x[0] for x in moves[A]] == ['send_angles', 'gripper', 'send_angles']
        _, _, moves = self.call(B, 'PLATE', {'menu': 'SEASONED'}, via=True)
        assert any(x[0] == 'stream' for x in moves[B])
        for a in ARM_IDS:
            _, _, moves = self.call(a, 'RECOVER', via=True)
            assert moves[a][-1] == ('send_angles', self.arms[a].cfg['base'], 20)
            assert len(moves[a]) == (2 if a == A else 1)

    def diagnostics(self):
        for a, node in self.arms.items():
            b = node.backend
            b.error_code = 19
            why, log, _ = self.call(a, 'MOTION_READ_STATE')
            assert not log[a] and json.loads(why[3:])['error'] == 19
            _, log, _ = self.call(a, 'MOTION_HOME', expect='COLLISION_PROTECTION',
                                  case='fault_before')
            assert not log[a]
            why, log, _ = self.call(a, 'MOTION_CLEAR_ERROR')
            assert 'after=0 recheck=0' in why and log[a] == [('clear_error_information',)]
            _, log, _ = self.call(a, 'MOTION_SERVO_RELEASE')
            assert log[a] == [('release_all_servos',)]
            self.call(a, 'MOTION_HOME', expect='SERVO_RELEASED', case='released')
            _, log, _ = self.call(a, 'MOTION_SERVO_FOCUS')
            assert log[a] == [('focus_all_servos',)]
            self.call(a, 'MOTION_HOME', case='after_focus')
        n = self.arms[A]
        b = n.backend
        for suffix, params, delta in [
                ('XY', dict(dx_mm=4, dy_mm=0), [4, 0, 0]),
                ('Z', dict(dz_mm=4), [0, 0, 4])]:
            reset(n, [-67.06, -1.66, -56.42, -22.41, -7.11, 2.9])
            job = 'MOTION_MOVE_' + suffix
            why, log, _ = self.call(A, job, params, case=job + '_preview')
            data = json.loads(why[3:])
            assert not data['executed'] and not log[A]
            params.update(execute=True, start_deg=data['start_deg'])
            why, _, moves = self.call(A, job, params, case=job + '_execute')
            end = json.loads(why[3:])
            assert end['executed'] and len(moves[A]) == data['segments']
            assert math.dist(delta, end['measured_model_delta_mm']) < 1
            print('MODEL', suffix, end['measured_model_delta_mm'])
            why, log, _ = self.call(A, job, params, case=job + '_stale',
                                    expect='CARTESIAN_FAILED')
            assert 'START_CHANGED' in why and not log[A]

        def interrupted(case, expected, interrupt, via=False):
            reset(n)
            before = len(b.log)

            def hook(handle):
                wait(lambda: any(e[0] == 'send_angles' for e in b.log[before:]))
                interrupt(handle)
            with patch.object(b, 'move_sec', 4.):
                why, log, moves = self.call(A, 'MOTION_PICK_PLATE', hook=hook,
                                            via=via, expect=expected, case=case)
            assert ('stop',) in log[A] and len(moves[A]) == 1, why

        interrupted('fault_during', 'COLLISION_PROTECTION',
                    lambda h: setattr(b, 'error_code', 19))
        interrupted('cancel_via_master', 'CANCELED', lambda h: get(h.cancel_goal_async()), True)
        with patch.dict(n.cfg, move_timeout=.35):
            interrupted('arrival_timeout', 'ARM_TIMEOUT', lambda h: None)
        with patch.object(b, 'get_angles', return_value=None):
            self.call(A, 'MOTION_HOME', case='missing_angles', expect='ARM_OFFLINE')
        reset(n)
        with patch.object(self.master._arms[A], 'wait_for_server', return_value=False):
            self.call(A, 'MOTION_HOME', via=True, case='missing_server', expect='ARM_OFFLINE')
        self.arms[B].backend.error_code = 19
        _, events, moves = self.call(CELL, 'CELL_HOME', case='cell_child_fault',
                                     expect='COLLISION_PROTECTION')
        assert not any(events.values()), events
        self.arms[B].backend.error_code = 0
        self.call(CELL, 'CELL_HOME', case='cell_recovery')
        interrupted('estop', 'E_STOP', lambda h: n.fms.beat([A]))
        n.fms.beat([])
        with patch.object(n.fms, 'timeout', .4):
            interrupted('heartbeat_loss', 'FMS_LOST', lambda h: n.fms.beat([]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('suite', choices=['wok', 'wok_full', 'wok_order', 'wok_fault', 'transfer', 'named', 'cell', 'diagnostics', 'legacy', 'loss', 'smoke', 'transition', 'graph_loss'])
    args = parser.parse_args()
    if (not __debug__ or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'OFF'
            or int(os.environ.get('ROS_DOMAIN_ID', '73')) == 73):
        raise RuntimeError('Use normal Python with ROS_AUTOMATIC_DISCOVERY_RANGE=OFF')
    prefix = '/sim_' + uuid.uuid4().hex
    devices = (*ARM_IDS, TRANSFER) if args.suite == 'transfer' else ARM_IDS
    endpoints = [MASTER_ACTION, wok_sync.TOPIC, '/fms/heartbeat', '/fleet/arm_status']
    endpoints += [f'/{a}/{suffix}' for a in devices for suffix in ('arm_job', 'joint_states')]
    ros = ['--ros-args', '-p', f'poses_file:={CONFIG}/cook_arm_poses.yaml',
           '-p', f'cell_motions:={CONFIG}/cell_motions.yaml']
    if args.suite == 'wok_order':
        ros.extend(['-p', 'wok_order_sim:=true'])
    for path in endpoints:
        ros.extend(['-r', path + ':=' + prefix + path])
    with ExitStack() as stack:
        stack.enter_context(patch.object(driver, 'MyCobotBackend',
                                         side_effect=RuntimeError('real backend forbidden')))
        rclpy.init(args=ros)
        stack.callback(rclpy.try_shutdown)
        suite = Suite(stack, devices)
        getattr(suite, args.suite)()
        print('COMPLETED', args.suite, suite.count)


if __name__ == '__main__':
    main()
