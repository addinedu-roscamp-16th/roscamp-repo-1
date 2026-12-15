"""조리 팔 구동부 종료 신호 처리 시험(작업 지시 54, T-122).

[수정 2026-12-14] 신규. 종료 표시(stopping) 뒤 자세 명령이 나가지 않는지,
종료 중 목표 거절, 종료로 멈춘 작업의 결과(abort, SHUTDOWN), launch 의
SIGINT 넘기기를 실물·실행기 없이 본다.
"""
import importlib.util
import json
import os
import sys
import threading
import time

import pytest
import rclpy

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm import cook_arm_driver as cad  # noqa: E402
from frybot_arm import tool_motion  # noqa: E402

HERE = os.path.dirname(__file__)
POSES_STEPS = os.path.join(HERE, 'data', 'cook_arm_poses_steps.yaml')
LAUNCH = os.path.join(HERE, '..', 'launch', 'cook_arm.launch.py')


class _GH:
    """액션 목표 핸들 대역: 자세 단위(steps) 하위 작업 하나."""

    def __init__(self, q, label: str = '') -> None:
        params = {'play': tool_motion.PLAY_STEPS, 'speed': 30,
                  'keyframes': [{'t': 0.0, 'q': list(q), 'label': label}]}
        self.request = type('Goal', (), {
            'job': 'COOK_FRIED_RICE', 'task_id': 'C1', 'duration': 2.0,
            'arm_id': 'cook_arm_a', 'params_json': json.dumps(params)})()
        self.is_cancel_requested = False
        self.ended = ''

    def publish_feedback(self, fb) -> None:
        pass

    def succeed(self) -> None:
        self.ended = 'succeed'

    def canceled(self) -> None:
        # rclpy 는 취소 요청이 없는 목표에 canceled() 를 부르면 RCLError
        if not self.is_cancel_requested:
            raise RuntimeError('EXECUTING -> CANCELED 전이 불가')
        self.ended = 'canceled'

    def abort(self) -> None:
        self.ended = 'abort'


@pytest.fixture
def arm_node():
    """가짜 백엔드 조리 팔 노드(cook_arm_a, 이동 1 s)."""
    rclpy.init(args=['--ros-args', '-p', 'backend:=fake', '-p',
                     'arm_id:=cook_arm_a', '-p', f'poses_file:={POSES_STEPS}',
                     '-p', 'fake_move_sec:=1.0'])
    node = cad.CookArmDriver()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _far(node) -> list:
    """base 에서 J1 만 30도 돌린 자세(한 번 이동에 fake_move_sec 걸림)."""
    q = list(node.cfg['base'])
    q[0] += 30.0
    return q


def _sends_after(log: list, t_mark: int) -> list:
    """백엔드 기록에서 t_mark 번째 뒤의 자세·그리퍼 명령."""
    return [c for c in log[t_mark:] if c[0] in ('send_angles', 'gripper',
                                                  'stream')]


def _run_job(node, gh, results: list) -> None:
    from rclpy.action import GoalResponse
    assert node._goal(gh.request) == GoalResponse.ACCEPT
    results.append(node._job(gh))


def test_stopping_before_pose_sends_nothing(arm_node):
    """멈춤 표시가 이미 서 있으면 자세 명령을 하나도 보내지 않는다.

    수정 전에는 _settle 이 확인 없이 send_angles 를 먼저 보냈음.
    """
    arm_node.stopping.set()
    gh = _GH(_far(arm_node))
    reason = arm_node.runner.step(
        json.loads(gh.request.params_json)['keyframes'], 30,
        lambda: arm_node._stop_requested(gh))
    assert reason == 'CANCELED'
    assert _sends_after(arm_node.backend.log, 0) == []


def test_shutdown_mid_pose_stops_and_no_more_commands(arm_node):
    """자세 이동 중 종료 표시 → 바로 정지, 그 뒤 자세 명령 0건, SHUTDOWN."""
    gh = _GH(_far(arm_node))
    out = []
    th = threading.Thread(target=_run_job, args=(arm_node, gh, out))
    th.start()
    time.sleep(0.3)
    mark = len(arm_node.backend.log)
    t0 = time.monotonic()
    arm_node.stopping.set()
    th.join(timeout=3.0)
    assert not th.is_alive()
    log = arm_node.backend.log[mark:]
    assert ('stop',) in log
    assert time.monotonic() - t0 < 1.0
    assert _sends_after(arm_node.backend.log, mark) == []
    assert out[0].reason == cad.SHUTDOWN_REASON and not out[0].success
    assert gh.ended == 'abort'
    assert not arm_node.busy.locked()


def test_begin_shutdown_halts_and_rejects_new_goal(arm_node):
    """종료 신호 처리: 팔 정지 명령, 이후 새 목표 거절(잠금 안 잡음)."""
    from rclpy.action import GoalResponse
    assert arm_node.begin_shutdown('SIGINT') is True
    assert arm_node.backend.log[-1] == ('stop',)
    assert arm_node.begin_shutdown('SIGTERM') is False   # 두 번째도 정지만
    assert arm_node._goal(_GH(_far(arm_node)).request) == GoalResponse.REJECT
    assert not arm_node.busy.locked()


def test_goal_rejected_when_stopping_flag_set(arm_node):
    """멈춤 표시만 켜져도(신호 처리 전 경로) 새 목표는 받지 않는다."""
    from rclpy.action import GoalResponse
    arm_node.stopping.set()
    assert arm_node._goal(_GH(_far(arm_node)).request) == GoalResponse.REJECT


def test_cancel_request_still_ends_canceled(arm_node):
    """관제 취소(취소 요청 있음)는 예전처럼 CANCELED, canceled()."""
    gh = _GH(_far(arm_node))
    out = []
    th = threading.Thread(target=_run_job, args=(arm_node, gh, out))
    th.start()
    time.sleep(0.3)
    gh.is_cancel_requested = True
    th.join(timeout=3.0)
    assert out[0].reason == 'CANCELED' and gh.ended == 'canceled'


def test_shutdown_ready_waits_for_job(arm_node, monkeypatch):
    """종료 뒤 작업 잠금이 0.3 s 비면, 잡혀 있으면 유예 시간 뒤 끝냄."""
    assert not arm_node.shutdown_ready()          # 신호 전
    arm_node.begin_shutdown('SIGINT')
    assert not arm_node.shutdown_ready()          # 빈 지 0.3 s 전
    time.sleep(0.35)
    assert arm_node.shutdown_ready()
    monkeypatch.setattr(cad, 'SHUTDOWN_GRACE_SEC', 0.3)
    arm_node._stop_t = time.monotonic()
    arm_node.busy.acquire()
    try:
        assert not arm_node.shutdown_ready()
        time.sleep(0.35)
        assert arm_node.shutdown_ready()          # 유예 시간 지남
    finally:
        arm_node.busy.release()


def _launch_module():
    spec = importlib.util.spec_from_file_location('cook_arm_launch', LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.parametrize('due_to_sigint,noninteractive,sent', [
    (True, False, True),     # 터미널 있는 launch 에 Ctrl+C(launch 가 안 넘김)
    (True, True, False),     # 터미널 없음: launch 가 직접 넘김
    (False, False, False),   # 다른 이유의 종료: launch 가 넘김
])
def test_launch_forwards_sigint_only_when_launch_skips(
        monkeypatch, due_to_sigint, noninteractive, sent):
    """cook_arm.launch.py: launch 가 SIGINT 를 넘기지 않는 경우에만 보냄."""
    mod = _launch_module()
    proc = type('P', (), {'process_details': {'pid': 4321}})()
    action = mod.forward_sigint(proc)
    handler = action.event_handler
    kills = []
    monkeypatch.setattr(mod.os, 'kill', lambda pid, sig: kills.append(
        (pid, sig)))
    event = type('E', (), {'due_to_sigint': due_to_sigint})()
    ctx = type('C', (), {'noninteractive': noninteractive,
                         'extend_locals': lambda self, d: None})()
    handler.handle(event, ctx)
    assert kills == ([(4321, mod.signal.SIGINT)] if sent else [])


def test_master_shutdown_reason_and_reject():
    """Master(R09-19): 종료 표시 뒤 정지 사유 SHUTDOWN, 새 작업 거절."""
    from rclpy.action import GoalResponse

    from frybot_arm import master_controller as mcm
    rclpy.init()
    try:
        node = mcm.ArmMasterController()
        gh = type('G', (), {'is_cancel_requested': False})()
        assert node._stop_reason(gh) == ''
        assert not node.shutdown_ready()
        assert node.begin_shutdown('SIGINT') is True
        assert node._stop_reason(gh) == mcm.SHUTDOWN_REASON
        goal = type('Goal', (), {'job': 'COOK_FRIED_RICE',
                                 'arm_id': 'cook_cell', 'task_id': 'C1',
                                 'params_json': ''})()
        assert node._on_goal(goal) == GoalResponse.REJECT
        assert node.shutdown_ready()          # 바깥 작업 없음
        gh.is_cancel_requested = True         # 관제 취소가 먼저
        assert node._stop_reason(gh) == 'CANCELED'
        node.destroy_node()
    finally:
        rclpy.shutdown()
