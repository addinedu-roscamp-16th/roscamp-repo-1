"""
젯코봇 도구 ↔ ROS 연결 프로그램 (2026-12-10).

도구 서버(player/server.py)가 이 노트북에서 띄움. Pi 의 agent.py 와 같은 말
(stdin 으로 JSON 명령 한 줄씩, stdout 으로 JSON 메시지 한 줄씩)을 쓰지만,
로봇 포트를 직접 잡지 않고 Pi 에서 도는 ROS 구동부(frybot_arm
cook_arm_driver)에 ArmJob 액션을 보냄. 그래서 도구와 ROS(Master)가 로봇
포트를 다투지 않음.

  python3 -u ros_agent.py --arm cook_arm_a      (ROS 환경을 source 한 뒤)

지원: connect · state · angles · home · gripper · stop
  - angles/gripper 는 구동부의 자세 단위 실행(params_json play = "steps",
    키프레임 하나)으로 보냄. 구동부가 send_angles 1번 → 닿을 때까지 기다림.
  - 각도는 /<arm>/joint_states(라디안)를 받아 도로 바꿔 state 로 보냄.
아직 안 됨: release(힘 빼기)·focus·coords(TCP)·exec(터미널)·record·play_traj
  (ROS 구동부에 그 기능이 없음 → 오류로 알림).
"""
import argparse
import json
import math
import os
import queue
import signal
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from frybot_interfaces.action import ArmJob

_out_lock = threading.Lock()
LIMITS_DEG = ((-168, 168), (-135, 135), (-150, 150), (-145, 145), (-165, 165), (-180, 180))
RESULT_TIMEOUT = 60.0          # 자세 하나 결과를 기다리는 최대 시간(초)


def emit(**msg):
    with _out_lock:
        sys.stdout.write(json.dumps(msg, ensure_ascii=False) + "\n")
        sys.stdout.flush()


def say(text):
    emit(type="out", text=text + "\n")


class Abort(Exception):
    pass


class RosArm(Node):
    def __init__(self, arm):
        super().__init__(f"jetcobot_tool_{arm}")
        self.arm = arm
        self.client = ActionClient(self, ArmJob, f"/{arm}/arm_job")
        self.angles = None                 # 도
        self.angles_t = 0.0
        self.create_subscription(JointState, f"/{arm}/joint_states", self._js, 10)
        self.gh = None                     # 지금 보낸 목표
        self.n = 0
        self.first = True                  # 연결 뒤 첫 자세는 서보 켜고 천천히(pose:first)

    def _js(self, m):
        if len(m.position) >= 6:
            self.angles = [round(math.degrees(v), 2) for v in m.position[:6]]
            self.angles_t = time.time()

    def run(self, label, q, speed):
        """키프레임 하나를 보내고 결과 사유를 돌려줌('OK' 이면 성공)."""
        self.n += 1
        goal = ArmJob.Goal()
        goal.task_id = f"tool-{self.n}"
        goal.arm_id = self.arm
        goal.job = "TOOL_STEP"
        goal.duration = 0.0
        goal.params_json = json.dumps({"play": "steps", "speed": int(speed),
                                       "keyframes": [{"t": 0.0, "q": [float(v) for v in q], "label": label}]})
        fut = self.client.send_goal_async(goal)
        if not _wait_future(fut, 10.0):
            raise Abort("ROS 구동부가 명령을 받지 않았어요 (응답 없음)")
        gh = fut.result()
        if not gh.accepted:
            raise Abort("ROS 구동부가 명령을 거절했어요 (다른 작업 중이거나 관제 정지 상태)")
        self.gh = gh
        try:
            rf = gh.get_result_async()
            if not _wait_future(rf, RESULT_TIMEOUT):
                raise Abort(f"결과가 {RESULT_TIMEOUT:.0f}초 안에 오지 않았어요")
            r = rf.result().result
            return r.reason if not r.success else "OK"
        finally:
            self.gh = None

    def cancel(self):
        gh = self.gh
        if gh is not None:
            gh.cancel_goal_async()


def _wait_future(fut, sec):
    t0 = time.time()
    while not fut.done():
        if time.time() - t0 > sec:
            return False
        time.sleep(0.02)
    return True


node_ref = []


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", required=True)
    a = ap.parse_args()
    rclpy.init()
    # 도구 서버가 끄면(SIGTERM) 바로 끝냄 (rclpy 가 신호를 받아도 stdin 읽기에서 안 빠져나와 남던 문제)
    signal.signal(signal.SIGTERM, lambda *_: (node_ref and node_ref[0].cancel(), os._exit(0)))
    node = RosArm(a.arm)
    node_ref.append(node)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    jobs = queue.Queue()
    linked = {"on": False}

    def state():
        emit(type="state", angles=node.angles, coords=None)

    def need():
        if not linked["on"]:
            raise Abort("먼저 연결하세요")

    def check(q):
        if len(q) != 6 or not all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS_DEG)):
            raise Abort(f"관절 한계를 벗어난 값이에요: {q}")

    def go(q, speed):
        need()
        q = [float(v) for v in q]
        check(q)
        label = "pose:first" if node.first else "pose"
        reason = node.run(label, q, speed)
        node.first = False
        say(f"결과: {reason}")
        state()
        if reason != "OK":
            raise Abort(f"ROS 결과: {reason}")

    def do_connect(_):
        say(f"ROS 로 연결: /{a.arm}/arm_job (ROS 구동부)")
        if not node.client.wait_for_server(timeout_sec=8.0):
            raise Abort(f"ROS 구동부 /{a.arm} 를 찾지 못했어요. Pi 에서 구동부(cook_arm.launch.py)가 켜져 있는지, "
                        "ROS_DOMAIN_ID 가 같은지 확인하세요.")
        t0 = time.time()
        while node.angles is None and time.time() - t0 < 3.0:
            time.sleep(0.05)
        linked["on"], node.first = True, True
        say(f"연결됨: ROS {a.arm}" + ("" if node.angles else " (관절값은 아직 안 옴)"))
        state()

    def do_disconnect(_):
        linked["on"] = False
        say("연결 해제됨")

    def do_angles(c):
        go(c["values"], c.get("speed", 30))

    def do_home(c):
        go([0, 0, 0, 0, 0, 0], c.get("speed", 30))

    def do_gripper(c):
        need()
        v = int(c["value"])
        q = node.angles or [0, 0, 0, 0, 0, 0]
        reason = node.run(f"gripper:{v}", q, c.get("speed", 50))
        say(f"그리퍼 값: {v}" if reason == "OK" else f"그리퍼 결과: {reason}")
        if reason != "OK":
            raise Abort(f"ROS 결과: {reason}")

    def unsupported(name):
        def f(_):
            raise Abort(f"ROS 방식에서는 아직 「{name}」을 쓸 수 없어요 (ROS 구동부에 그 기능이 없음). "
                        "필요하면 연결 방식을 SSH 로 바꾸세요.")
        return f

    handlers = {
        "connect": do_connect, "disconnect": do_disconnect, "state": lambda _: state(),
        "angles": do_angles, "home": do_home, "gripper": do_gripper,
        "release": unsupported("힘 빼기(서보 풀기)"), "focus": unsupported("고정(서보 고정)"),
        "coords": unsupported("TCP 이동"), "exec": unsupported("터미널 명령"),
        "record": unsupported("손으로 따기"), "play_traj": unsupported("점 단위 재생"),
        "play": unsupported("점 단위 재생"), "enc_cal": unsupported("엔코더 보정"),
    }

    def worker():
        while True:
            c = jobs.get()
            ok, err = True, None
            try:
                handlers[c["cmd"]](c)
            except Abort as e:
                ok, err = False, f"{e}\n"
            except Exception as e:      # noqa: BLE001
                ok, err = False, f"{type(e).__name__}: {e}\n"
            emit(type="done", id=c.get("id"), cmd=c["cmd"], ok=ok, error=err)

    def ticker():                        # 각도 표시용: 1초마다 지금 관절값
        while True:
            time.sleep(1.0)
            if linked["on"] and node.angles is not None:
                state()

    threading.Thread(target=worker, daemon=True).start()
    threading.Thread(target=ticker, daemon=True).start()
    emit(type="ready")
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            c = json.loads(line)
        except ValueError:
            continue
        if c.get("cmd") == "stop":       # 정지: 대기열 비우고 지금 목표 취소
            while not jobs.empty():
                try:
                    jobs.get_nowait()
                except queue.Empty:
                    break
            node.cancel()
            say("■ 정지 명령 전송 (ROS 취소)")
        elif c.get("cmd") in handlers:
            jobs.put(c)
    # stdin 이 닫힘(도구 서버가 끝남·연결 끊기) → 지금 목표 취소하고 끝냄
    node.cancel()
    time.sleep(0.3)
    os._exit(0)


if __name__ == "__main__":
    main()
