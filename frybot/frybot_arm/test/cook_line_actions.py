"""[신규 2026-12-22] 관제(TaskManager) → 마스터 → 가짜 두 팔을 실제 ROS 통신으로 한 바퀴.

LOCALHOST 와 가상 시험 도메인(181~189)에서만 돈다. 팔은 카메라 동작을 흉내 낼 수 없어 시간만 재는 대역이다.
"""
import json
import os
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from frybot_arm.master_controller import ArmMasterController
from frybot_control.task_manager_node import TaskManager
from frybot_interfaces.action import ArmJob

SPEED = 25.0      # 동작 예상 시간을 이만큼 줄여서 흉내 냄


def wait(pred, sec):
    end = time.monotonic() + sec
    while not pred():
        assert time.monotonic() < end, '시간 초과'
        time.sleep(.02)


class Arm:
    def __init__(self, node, arm, log):
        self.arm, self.log, self.busy = arm, log, False
        self.server = ActionServer(node, ArmJob, f'/{arm}/arm_job', self.run,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())

    def run(self, gh):
        g = gh.request
        if g.job == 'MOTION_CHECK_READY':
            gh.succeed()
            return ArmJob.Result(success=True, reason='OK READY')
        if g.job == 'RECOVER_PLAN':     # [수정 2026-12-23] 읽기만: 중간에 멈춘 적이 있으면 사람의 RECOVER 를 기다림
            rest = not any(e[2] == 'canceled' for e in self.log)
            gh.succeed()
            return ArmJob.Result(success=True, reason='PLAN ' + json.dumps(dict(
                holding=None, stage='', auto=rest, parts=[] if rest else ['base'], need_person='', at_rest=rest)))
        assert not self.busy, f'{self.arm} 작업 겹침 {g.job}'
        self.busy = True
        self.log.append((self.arm, g.job, 'start'))
        end = time.monotonic() + g.duration / SPEED
        try:
            while time.monotonic() < end:
                if gh.is_cancel_requested:
                    gh.canceled()
                    self.log.append((self.arm, g.job, 'canceled'))
                    return ArmJob.Result(success=False, reason='CANCELED')
                gh.publish_feedback(ArmJob.Feedback(phase=g.job, progress=.5))
                time.sleep(.02)
            gh.succeed()
            self.log.append((self.arm, g.job, 'end'))
            return ArmJob.Result(success=True, reason='OK')
        finally:
            self.busy = False


def main():
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    assert 181 <= int(os.environ['ROS_DOMAIN_ID']) <= 189
    # [수정 2026-12-23] 설치된 옛 설정이 아니라 이 저장소의 순서로 확인
    cell = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'cell_motions.yaml')
    rclpy.init(args=['--ros-args', '-p', f'cell_motions:={cell}', '-p', 'cooking:=true', '-p', 'auto_home:=false', '-p', 'cook_time_scale:=300.0'])
    node, log = rclpy.create_node('fake_arms'), []
    arms = [Arm(node, a, log) for a in ('cook_arm_a', 'cook_arm_b')]
    manager, master = TaskManager(), ArmMasterController()
    ex = MultiThreadedExecutor(num_threads=16)
    for n in (node, manager, master):
        ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    core = manager.core
    assert manager.arm['cook_cell'].wait_for_server(timeout_sec=5)
    wait(lambda: master._fms.ever, 5)

    def add(menu):
        tid = core.submit_task('COOK', menu=menu, table_id=1)
        return core.tasks[tid]
    # 1) 접시 잡는 중에 튀김: 접시 → 튀김(웍질 함께) → 주걱
    rice = add('FRIED_RICE')
    wait(lambda: ('cook_arm_a', 'MOTION_PICK_PLATE', 'start') in log, 10)
    fry = add('FRIED')
    wait(lambda: fry.state == 'DONE' and rice.state == 'DONE'
         or 'SUSPENDED' in (fry.state, rice.state), 45)
    assert (rice.state, fry.state) == ('DONE', 'DONE'), (rice.reason, fry.reason)
    a = [j for arm, j, k in log if arm == 'cook_arm_a' and k == 'end']
    # [수정 2026-12-23] 튀김 앞에 1번 칸 접시 준비
    want = ['MOTION_PICK_PLATE', 'MOTION_PLACE_PLATE', 'MOTION_READY_FRY_PLATE', 'MOTION_COOK_FRIED_CHICKEN',
            'MOTION_CELL_RETURN',
            'MOTION_PICK_TURNER', 'MOTION_SERVE_RICE', 'MOTION_PLACE_TURNER', 'MOTION_MOVE_FOOD_PLATE',
            'MOTION_CELL_RETURN']
    assert a == want, a
    i, k = log.index(('cook_arm_a', 'MOTION_COOK_FRIED_CHICKEN', 'start')), log.index(
        ('cook_arm_a', 'MOTION_COOK_FRIED_CHICKEN', 'end'))
    assert any(e[1] == 'MOTION_WOK_TOSS_SOLO_TWICE' for e in log[i:k])
    print('1 순서 OK', a, flush=True)
    # 2) 큐에서 기다리는 튀김의 취소는 도는 볶음밥을 건드리지 않음. 전체 정지는 도는 것·기다리는 것 모두 멈춤
    core.slots.update(dict.fromkeys(core.slots, 0))
    log.clear()
    rice = add('FRIED_RICE')
    wait(lambda: ('cook_arm_a', 'MOTION_PICK_PLATE', 'start') in log, 10)
    fry = add('FRIED')
    time.sleep(1.3)
    assert ('cook_cell', rice.id) in manager.arm_goal
    # [수정 2026-12-23] 관제는 한 번씩만 보냈고 튀김은 마스터 큐에 있음
    fry2 = add('FRIED')
    wait(lambda: len(master._order.waiting()) == 2, 2)
    assert core.command('CANCEL_TASK', fry2.id)[0]
    wait(lambda: fry2.state == 'CANCELED' and len(master._order.waiting()) == 1, 2)
    assert rice.state == 'IN_PROGRESS' and not any(e[2] == 'canceled' for e in log)
    # 생존 신호의 정지 목록이 아니라 관제가 보낸 취소로 멈추는지만 보려고 정지 목록은 비워 둠
    core.estopped = lambda: []
    assert core.command('ESTOP', 'ALL')[0]
    wait(lambda: not master._busy and master._order.idle() and not any(x.busy for x in arms), 6)
    assert ('cook_arm_a', 'MOTION_PICK_PLATE', 'canceled') in log
    n = len(log)
    assert core.command('RESUME', 'ALL')[0]
    time.sleep(2.5)
    assert len(log) == n, log[n:]
    assert {rice.state, fry.state} == {'SUSPENDED'}
    print('2 정지 OK', rice.reason, fry.reason, flush=True)
    os._exit(0)


if __name__ == '__main__':
    main()
