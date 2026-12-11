"""양팔 조리 셀 시연: 관제 대신 작업을 차례로 보내고 기록·요약한다.

  ros2 run frybot_arm cell_demo                       # 기본 순서
  ros2 run frybot_arm cell_demo --record DIR          # 관절값·상태 기록
  ros2 run frybot_arm cell_demo --jobs cook_cell:STIR_ASSIST
  ros2 run frybot_arm cell_demo --jobs cook_cell:COOK_FRIED_RICE   # 볶음밥 셀 동작

기본 순서([수정 2026-12-04] 정정 3: 관제의 볶음밥 셀 공정과 같음):
  STIR_FRY(cook_arm_b, 웍질 1) → STIR_ASSIST(cook_cell, 젓기, Master 시간표)
  → STIR_FRY(cook_arm_b, 웍질 2) → PLATE(cook_cell) → PLACE_HANDOFF(cook_cell)
작업은 /frybot_arm/arm_job(Master Controller)로 보냅니다. --record 를 주면
두 팔 관절값(joints.csv), /fleet/arm_status(arm_status.csv), 장면 상태
(cell_state.jsonl), 결과(results.json)와 요약(summary.json)을 남깁니다.
요약의 stir_check 는 오른팔 그리퍼 끝이 웍 안(테두리 원 안, 테두리 면
아래)에 있던 구간과 그 동안 웍 팔 관절이 움직인 최대값(도)입니다.
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 1단계(시뮬)의 시연·기록 도구

import argparse
import csv
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from frybot_arm import MASTER_ACTION
from frybot_arm.arm_motion import JOINTS
from frybot_arm.cook_cell import CookCell
from frybot_arm.cook_cell import load_config
from frybot_interfaces.action import ArmJob
from frybot_interfaces.msg import ArmStatus

# [수정 2026-12-04] 정정 3: 관제 5단계와 같은 순서로 되돌림(정정 1 의 셀
# STIR_FRY 묶음 폐기)
DEFAULT_JOBS = ('cook_arm_b:STIR_FRY,cook_cell:STIR_ASSIST,'
                'cook_arm_b:STIR_FRY,cook_cell:PLATE,cook_cell:PLACE_HANDOFF')


class Recorder(Node):
    """관절값·팔 상태·장면 상태를 모으는 노드."""

    def __init__(self, arms: list[str]) -> None:
        super().__init__('cell_demo')
        self.lock = threading.Lock()
        self.t0 = time.time()
        self.joints, self.status, self.scene = [], [], []
        for arm in arms:
            self.create_subscription(
                JointState, f'/{arm}/joint_states',
                lambda m, a=arm: self._js(a, m), 50)
        self.create_subscription(ArmStatus, '/fleet/arm_status',
                                 self._st, 50)
        qos = QoSProfile(depth=1,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/frybot_arm/cell_state',
                                 self._sc, qos)
        self.client = ActionClient(self, ArmJob, MASTER_ACTION)

    def _js(self, arm: str, msg: JointState) -> None:
        pos = dict(zip(msg.name, msg.position, strict=False))
        if all(j in pos for j in JOINTS):
            with self.lock:
                self.joints.append((time.time() - self.t0, arm,
                                    [math.degrees(pos[j]) for j in JOINTS]))

    def _st(self, m: ArmStatus) -> None:
        with self.lock:
            self.status.append((time.time() - self.t0, m.arm_id, m.state,
                                m.job, m.error))

    def _sc(self, m: String) -> None:
        with self.lock:
            self.scene.append((time.time() - self.t0, m.data))


# [수정 2026-12-04] menu 인자 추가(메뉴별 동작 시험, 예: SEASONED)
def run_job(node: Recorder, arm_id: str, job: str, duration: float,
            timeout: float = 120.0, cancel_after: float = 0.0,
            menu: str = 'fried_rice') -> dict:
    """작업 하나를 보내고 결과를 기다린다.

    Args:
        node: 액션 클라이언트를 가진 노드.
        arm_id: cook_cell 또는 팔 id.
        job: 작업 이름.
        duration: 작업 시간(초).
        timeout: 결과를 기다릴 최대 시간(초).
        cancel_after: 0 보다 크면 보낸 뒤 이 시간(초)에 취소 요청.
        menu: params_json 의 menu.

    Returns:
        {arm_id, job, accepted, success, reason, t_start, t_end}.
    """
    out = dict(arm_id=arm_id, job=job, accepted=False, success=False,
               reason='', t_start=round(time.time() - node.t0, 2))
    if not node.client.wait_for_server(timeout_sec=10.0):
        out['reason'] = 'NO_MASTER'
        return out
    goal = ArmJob.Goal(task_id='demo', arm_id=arm_id, job=job,
                       duration=float(duration),
                       params_json=json.dumps({'cook_task_id': 'demo',
                                               'menu': menu}))
    out['goal'] = dict(arm_id=arm_id, job=job, duration=float(duration),
                       params_json=goal.params_json)
    out['feedback'] = []

    def on_fb(fb):
        ph = fb.feedback.phase
        lst = out['feedback']
        if not lst or lst[-1][1] != ph:
            lst.append((round(time.time() - node.t0, 2), ph,
                        round(float(fb.feedback.progress), 2)))
    fut = node.client.send_goal_async(goal, feedback_callback=on_fb)
    t0 = time.time()
    while not fut.done() and time.time() - t0 < 10.0:
        time.sleep(0.05)
    if not fut.done() or not fut.result().accepted:
        out['reason'] = 'REJECTED'
        return out
    out['accepted'] = True
    res = fut.result().get_result_async()
    cancel_sent = False
    while not res.done() and time.time() - t0 < timeout:
        if cancel_after > 0 and not cancel_sent \
                and time.time() - t0 >= cancel_after:
            fut.result().cancel_goal_async()
            cancel_sent = True
            out['cancel_at'] = round(time.time() - node.t0, 2)
        time.sleep(0.05)
    if res.done():
        r = res.result().result
        out.update(success=r.success, reason=r.reason)
    else:
        out['reason'] = 'TIMEOUT'
    out['t_end'] = round(time.time() - node.t0, 2)
    return out


def stir_check(cell: CookCell, joints: list) -> dict:
    """그리퍼 끝이 웍 안에 있던 구간과 그 동안 웍 팔 관절 변화.

    Args:
        cell: 셀 배치(FK 용).
        joints: (시각, 팔, 관절값 도) 기록.

    Returns:
        dict: intervals([시작, 끝] 초), inside_samples, left_max_change_deg
        (구간마다 웍 팔 관절의 최대 변화 중 가장 큰 값), left_samples.
    """
    r = cell.cfg['wok']['rim_radius_m']
    tip = cell.cfg['gripper']['tip_m']
    last_left = None
    inside = []
    for t, arm, q in joints:
        if arm == cell.left:
            last_left = q
            continue
        if last_left is None:
            continue
        rim, n = cell.wok_rim(last_left)
        fl = cell.flange_cell(cell.right, q)
        p = (fl @ np.array([0.0, 0.0, tip, 1.0]))[:3]
        d = p - rim
        below = float(d @ n)
        radial = float(np.linalg.norm(d - n * below))
        inside.append((t, radial < r and below < 0.0))
    intervals, start = [], None
    for t, flag in inside:
        if flag and start is None:
            start = t
        if not flag and start is not None:
            intervals.append([round(start, 2), round(t, 2)])
            start = None
    if start is not None:
        intervals.append([round(start, 2), round(inside[-1][0], 2)])
    worst, count = 0.0, 0
    for a, b in intervals:
        qs = [q for t, arm, q in joints if arm == cell.left and a <= t <= b]
        count += len(qs)
        if qs:
            arr = np.array(qs)
            worst = max(worst, float(np.max(arr.max(0) - arr.min(0))))
    return dict(intervals=intervals,
                inside_samples=sum(1 for _, f in inside if f),
                left_samples=count, left_max_change_deg=round(worst, 4))


def main(argv: list[str] | None = None) -> int:
    """명령줄 진입점.

    Args:
        argv: 인자 목록(None 이면 sys.argv, ROS 인자 제외).

    Returns:
        모든 작업이 성공하면 0, 아니면 1.
    """
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--jobs', default=DEFAULT_JOBS,
                    help='arm_id:JOB[:초] 를 쉼표로')
    ap.add_argument('--record', help='기록 폴더')
    ap.add_argument('--config', help='cook_cell.yaml 경로(요약 FK 용)')
    # [수정 2026-12-01] 2단계 PC 확인: 중간 취소
    ap.add_argument('--cancel-after', type=float, default=0.0,
                    help='마지막 작업을 보낸 뒤 이 시간(초)에 취소 요청')
    # [수정 2026-12-04] 메뉴(params_json 의 menu)
    ap.add_argument('--menu', default='fried_rice',
                    help='params_json 의 menu(예: SEASONED)')
    args = ap.parse_args(argv if argv is not None else
                         remove_ros_args(sys.argv)[1:])
    cell = CookCell(load_config(args.config))
    rclpy.init()
    node = Recorder([cell.left, cell.right])
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    time.sleep(1.0)
    results = []
    items = args.jobs.split(',')
    for n, item in enumerate(items):
        parts = item.strip().split(':')
        arm_id, job = parts[0], parts[1]
        dur = float(parts[2]) if len(parts) > 2 else 0.0
        print(f'-> {arm_id} {job} ({dur:.0f} s)', flush=True)
        r = run_job(node, arm_id, job, dur,
                    cancel_after=args.cancel_after
                    if n == len(items) - 1 else 0.0, menu=args.menu)
        print(f'   {"OK" if r["success"] else "FAIL"} reason={r["reason"]}'
              f' {r["t_start"]}~{r.get("t_end", "-")} s', flush=True)
        results.append(r)
        if not r['success']:
            break
    time.sleep(1.0)
    with node.lock:
        joints, status = list(node.joints), list(node.status)
        scene = list(node.scene)
    summary = dict(
        results=results,
        all_ok=all(r['success'] for r in results),
        arm_status_arms=sorted({s[1] for s in status}),
        arm_status_states={a: sorted({s[2] for s in status if s[1] == a})
                           for a in sorted({s[1] for s in status})},
        stir_check=stir_check(cell, joints),
        right_base=cell.right_base, t0_epoch=node.t0)
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    if args.record:
        os.makedirs(args.record, exist_ok=True)
        with open(os.path.join(args.record, 'joints.csv'), 'w',
                  newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['t', 'arm'] + [f'j{i + 1}_deg' for i in range(6)])
            w.writerows([round(t, 3), a] + [round(v, 4) for v in q]
                        for t, a, q in joints)
        with open(os.path.join(args.record, 'arm_status.csv'), 'w',
                  newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['t', 'arm_id', 'state', 'job', 'error'])
            w.writerows([round(s[0], 3), *s[1:]] for s in status)
        with open(os.path.join(args.record, 'cell_state.jsonl'), 'w',
                  encoding='utf-8') as f:
            for t, d in scene:
                f.write(json.dumps({'t': round(t, 3), 'state': d},
                                   ensure_ascii=False) + '\n')
        with open(os.path.join(args.record, 'summary.json'), 'w',
                  encoding='utf-8') as f:
            json.dump(summary, f, ensure_ascii=False, indent=1)
    ex.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if summary['all_ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
