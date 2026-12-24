"""서빙 팔 겸용(aa1f) 시험: AMR 이 보낸 LOAD·UNLOAD·REST·HOME 을 구동부가 받는다.

[수정 2026-12-21] 신규. 관제 → AMR 제어기 → /<robot>/serving_arm/arm_job(I/F 24·28)
경로의 끝을 cook_arm_driver 가 받는지 본다. 실물·카메라 없이 가짜 백엔드로 돌고,
이름 동작 실행(_named)은 기록용 대역으로 바꿔 순서·잠금·결과만 확인한다.
"""
import json
import os
import sys
import threading
import time

import pytest
import rclpy
from rclpy.action import GoalResponse

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm.cook_arm_driver import CookArmDriver  # noqa: E402
from frybot_arm.cook_arm_driver import load_arm_config  # noqa: E402

POSES = os.path.join(os.path.dirname(__file__), '..', 'config',
                     'cook_arm_poses.yaml')
# [수정 2026-12-24] 주행용 접은 자세로 끝냄(이전 MOTION_REST)
LOAD = ['MOTION_TRAY_OBS', 'MOTION_TRANSFER_PLATE', 'MOTION_FOLD']
LOAD2 = ['MOTION_TRAY_OBS', 'MOTION_TRANSFER_PLATE2', 'MOTION_FOLD']   # 오른쪽 홈


class _GH:
    """서빙 목표 핸들 대역(AMR 제어기가 넘긴 목표)."""

    # [수정 2026-12-23] 짝 AMR 이 pinky2 로 바뀜(pinky1 사용 불가)에 맞춤
    def __init__(self, job: str, arm_id: str = 'pinky2') -> None:
        self.request = type('Goal', (), {
            'job': job, 'task_id': 'S1', 'duration': 3.0, 'arm_id': arm_id,
            'params_json': json.dumps({'table': 2})})()
        self.is_cancel_requested = False
        self.ended = ''
        self.feedback = []

    def publish_feedback(self, fb) -> None:
        self.feedback.append(fb)

    def succeed(self) -> None:
        self.ended = 'succeed'

    def canceled(self) -> None:
        self.ended = 'canceled'

    def abort(self) -> None:
        self.ended = 'abort'


def _start(extra=()):
    rclpy.init(args=['--ros-args', '-p', 'backend:=fake', '-p',
                     'arm_id:=jetcobot_aa1f', '-p', f'poses_file:={POSES}',
                     '-p', 'fake_move_sec:=0.05', *extra])
    return CookArmDriver()


@pytest.fixture
def node():
    """이름 동작을 켠 가짜 aa1f 노드. _named 는 호출만 기록하고 결과는 results 에서 꺼냄."""
    n = _start(['-p', 'named_motions:=true'])
    n.calls, n.results, n.during = [], {}, None

    def named(job, stop, feedback, params):
        n.calls.append(job)
        if n.during:
            n.during(job)
        if stop():
            return 'CANCELED'
        return n.results.get(job, 'OK')

    n._named = named
    n.fms.beat([])   # [수정 2026-12-24] AMR 이 보낸 작업은 관제 신호를 받은 뒤에 시작
    yield n
    n.destroy_node()
    rclpy.shutdown()


# [수정 2026-12-23] 짝 AMR 이 pinky2 로 바뀜(pinky1 사용 불가)에 맞춤
def _serve(n, job, arm_id='pinky2'):
    gh = _GH(job, arm_id)
    if n._serving_goal(gh.request) != GoalResponse.ACCEPT:
        return None, gh
    return n._serving_job(gh), gh


def test_config_serving_section():
    """자세 파일 aa1f 구역: 짝 AMR pinky2, LOAD = 대기 자세 → 이송 → 접은 자세."""
    cfg = load_arm_config(POSES, 'jetcobot_aa1f')['serving']
    # [수정 2026-12-23] 짝 AMR 이 pinky2 로 바뀜(pinky1 사용 불가)에 맞춤
    assert cfg['robot'] == 'pinky2'
    assert cfg['jobs'] == {'LOAD': LOAD, 'LOAD/slot2': LOAD2, 'UNLOAD': [], 'COLLECT_DISHES': ['MOTION_COLLECT_DISHES'],
                           'RETURN_DISHES': ['MOTION_RETURN_DISHES'], 'REST': ['MOTION_FOLD'],
                           'HOME': ['MOTION_STAND']}
    assert load_arm_config(POSES, 'cook_arm_a')['serving'] is None


@pytest.mark.parametrize('bad', [
    {'robot': '', 'jobs': {'LOAD': []}},
    {'robot': 'pinky1/x', 'jobs': {'LOAD': []}},
    {'robot': 'pinky1', 'jobs': {}},
    {'robot': 'pinky1', 'jobs': {'LOAD': 'MOTION_REST'}},
    {'robot': 'pinky1', 'jobs': {'LOAD': ['TOOL_STEP']}},
    ['pinky1'],
])
def test_config_serving_rejects_bad(tmp_path, bad):
    """잘못된 serving 값은 기동 전에 막는다."""
    import yaml
    p = tmp_path / 'poses.yaml'
    p.write_text(yaml.safe_dump({'arms': {'jetcobot_aa1f': {
        'gripper': True, 'jobs': {}, 'serving': bad}}}), encoding='utf-8')
    with pytest.raises(ValueError):
        load_arm_config(str(p), 'jetcobot_aa1f')


def test_serving_needs_named_motions():
    """이름 동작이 꺼져 있으면 LOAD 의 동작을 모르므로 기동하지 않는다."""
    try:
        with pytest.raises(ValueError, match='serving'):
            _start()
    finally:
        rclpy.shutdown()


def test_serving_topic_names(node):
    """예전 serving_arm_driver 와 같은 이름(AMR 제어기 수정 없음)."""
    # [수정 2026-12-23] 짝 AMR 이 pinky2 로 바뀜(pinky1 사용 불가)에 맞춤
    assert node.pub_serving_status.topic_name == '/pinky2/serving_arm/status'
    assert node.pub_serving_js.topic_name == '/pinky2/serving_arm/joint_states'
    names = [n for n, _ in node.get_topic_names_and_types()]
    assert '/pinky2/serving_arm/arm_job/_action/status' in names


def test_load_runs_transfer_in_order(node):
    """LOAD: 대기 자세 → 접시 이송 → 접은 자세를 차례로 하고 성공, 잠금을 놓는다."""
    res, gh = _serve(node, 'LOAD')
    assert res.success and res.reason == 'OK' and gh.ended == 'succeed'
    assert node.calls == LOAD
    assert not node.busy.locked() and node.serving_cur is None
    assert node.job == 'IDLE'


def test_load_stops_at_failed_step(node):
    """이송이 실패하면 접지 않고 그 동작과 사유로 실패한다."""
    node.results['MOTION_TRANSFER_PLATE'] = 'GROOVE_WAIT_TIMEOUT'
    res, gh = _serve(node, 'LOAD')
    assert not res.success and gh.ended == 'abort'
    assert res.reason == 'MOTION_TRANSFER_PLATE: GROOVE_WAIT_TIMEOUT'
    assert node.calls == LOAD[:2]
    assert not node.busy.locked()


def test_unload_does_not_move(node):
    """UNLOAD: aa1f 는 테이블에 가지 않으므로 움직이지 않고 성공."""
    res, gh = _serve(node, 'UNLOAD')
    assert res.success and gh.ended == 'succeed'
    assert node.calls == [] and not node.busy.locked()


@pytest.mark.parametrize('job, motion', [('REST', 'MOTION_FOLD'), ('HOME', 'MOTION_STAND')])
def test_rest_folds_home_stands(node, job, motion):
    """[수정 2026-12-24] AMR 의 접기(REST)는 접은 자세, 펴기(HOME)는 0도."""
    res, _ = _serve(node, job)
    assert res.success and node.calls == [motion]


@pytest.mark.parametrize('job, arm_id', [
    # [수정 2026-12-23] 짝 AMR 이 pinky2 로 바뀜(pinky1 사용 불가)에 맞춤
    ('NO_SUCH_JOB', 'pinky2'),
    ('MOTION_TRANSFER_PLATE', 'pinky2'), ('LOAD', 'pinky1'),
])
def test_unknown_job_or_robot_rejected(node, job, arm_id):
    """설정에 없는 작업·다른 AMR 의 목표는 수락 단계에서 거절, 잠금을 잡지 않는다."""
    res, _ = _serve(node, job, arm_id)
    assert res is None and not node.busy.locked() and node.calls == []


def test_cancel_mid_load(node):
    """이송 중 취소: 남은 동작을 하지 않고 CANCELED."""
    gh_box = {}

    def during(job):
        if job == 'MOTION_TRANSFER_PLATE':
            gh_box['gh'].is_cancel_requested = True

    node.during = during
    gh = _GH('LOAD')
    gh_box['gh'] = gh
    assert node._serving_goal(gh.request) == GoalResponse.ACCEPT
    res = node._serving_job(gh)
    assert res.reason == 'CANCELED' and gh.ended == 'canceled'
    assert node.calls == LOAD[:2] and not node.busy.locked()


def test_serving_and_cook_goals_exclusive(node):
    """서빙 작업 중에는 조리 쪽 목표를, 조리 작업 중에는 서빙 목표를 받지 않는다."""
    gate, go = threading.Event(), threading.Event()

    def during(job):
        gate.set()
        go.wait(5)

    node.during = during
    gh = _GH('LOAD')
    assert node._serving_goal(gh.request) == GoalResponse.ACCEPT
    th = threading.Thread(target=node._serving_job, args=(gh,))
    th.start()
    assert gate.wait(5)
    cook = _GH('MOTION_REST', 'jetcobot_aa1f').request
    assert node._goal(cook) == GoalResponse.REJECT
    assert node._serving_goal(_GH('REST').request) == GoalResponse.REJECT
    go.set()
    th.join(5)
    assert gh.ended == 'succeed'
    # 끝난 뒤에는 다시 받음
    assert node._serving_goal(_GH('REST').request) == GoalResponse.ACCEPT


def test_estop_rejects_serving(node):
    """관제 정지 목록에 이 팔이 있으면 서빙 작업도 거절."""
    node.fms.beat(['jetcobot_aa1f'])
    assert node._serving_goal(_GH('LOAD').request) == GoalResponse.REJECT
    assert not node.busy.locked()


def test_status_states(node):
    """상태: 관절값 없음 OFFLINE → 발행 뒤 IDLE → 서빙 중 ARM_OPERATING(job=LOAD)."""
    got = []
    node.pub_serving_status = type('P', (), {'publish': lambda self, m: got.append(m)})()
    node._serving_status()
    assert got[-1].state == 'OFFLINE' and got[-1].error == 'COMMUNICATION_ERROR'
    # [수정 2026-12-23] 짝 AMR 이 pinky2 로 바뀜(pinky1 사용 불가)에 맞춤
    assert got[-1].arm_id == 'pinky2'
    node._publish()
    node._serving_status()
    assert got[-1].state == 'IDLE'

    def during(job):
        node._serving_status()

    node.during = during
    _serve(node, 'LOAD')
    ops = [m for m in got if m.state == 'ARM_OPERATING']
    assert ops and all(m.job == 'LOAD' and m.task_id == 'S1' for m in ops)
    node._js_last = time.monotonic() - 3.0
    node._serving_status()
    assert got[-1].state == 'OFFLINE'


def test_success_then_failure_logs_both(node):
    """같은 노드에서 성공 뒤 실패해도 기록 줄에서 예외가 나지 않는다.

    12-21 가상 시험: 한 호출 자리에서 info·warning 을 번갈아 써 rclpy 가
    'Logger severity cannot be changed between calls' 로 실행 콜백을 끊었음.
    """
    res, _ = _serve(node, 'REST')
    assert res.success
    node.results['MOTION_FOLD'] = 'ARM_TIMEOUT'
    res, gh = _serve(node, 'REST')
    assert res.reason == 'MOTION_FOLD: ARM_TIMEOUT' and gh.ended == 'abort'


# [수정 2026-12-23] 작업 지시 99: 서빙 묶기의 쟁반 칸(tray_slot)
def _serve_slot(n, job, slot):
    """tray_slot 을 실은 서빙 목표를 보낸다."""
    gh = _GH(job)
    gh.request.params_json = json.dumps({'table_id': 2, 'tray_slot': slot})
    assert n._serving_goal(gh.request) == GoalResponse.ACCEPT
    return n._serving_job(gh), gh


def test_load_slot2_without_pose_is_refused(node):
    """두 번째 칸 동작이 설정에 없으면 움직이지 않고 NO_POSE."""
    del node.serving['jobs']['LOAD/slot2']   # [수정 2026-12-23] 설정에는 들어 있음(결정 12)
    res, gh = _serve_slot(node, 'LOAD', 2)
    assert not res.success and res.reason == 'NO_POSE'
    assert gh.ended == 'abort' and node.calls == []
    assert not node.busy.locked() and node.serving_cur is None


def test_load_slot2_uses_its_own_steps(node):
    """'LOAD/slot2' 가 있으면 그 동작(첫 칸 동작이 아님)."""
    res, _ = _serve_slot(node, 'LOAD', 2)
    assert res.success and node.calls == LOAD2


@pytest.mark.parametrize('slot', [1, None])
def test_load_slot1_or_no_slot_is_unchanged(node, slot):
    """칸 1 이나 칸이 없으면 예전 LOAD 그대로."""
    if slot is None:
        res, _ = _serve(node, 'LOAD')
    else:
        res, _ = _serve_slot(node, 'LOAD', slot)
    assert res.success and node.calls == LOAD


def test_unload_slot2_does_not_move(node):
    """움직이지 않는 작업은 칸과 관계없이 성공."""
    res, _ = _serve_slot(node, 'UNLOAD', 2)
    assert res.success and node.calls == []


@pytest.mark.parametrize('slot', [0, -1, '2', 2.0, True])
def test_bad_slot_is_refused(node, slot):
    """칸이 1 이상 정수가 아니면 움직이지 않고 NO_POSE."""
    res, _ = _serve_slot(node, 'LOAD', slot)
    assert res.reason == 'NO_POSE' and node.calls == []


# ---- [추가 2026-12-24] AMR 연계: 예전 serving_arm_driver 처럼 되는지 ----

@pytest.mark.parametrize('job', ['COLLECT_DISHES', 'RETURN_DISHES'])
def test_dishes_do_placeholder_motion(node, job):
    """회수·반납: 예전 자리 표시 동작을 하고 성공."""
    res, gh = _serve(node, job)
    assert res.success and gh.ended == 'succeed' and node.calls == [f'MOTION_{job}']


def test_amr_estop_stops_serving_job(node):
    """정지 목록에 짝 AMR 이름만 있어도 하던 작업을 멈추고, 풀리면 다시 접음."""
    node.during = lambda job: node.fms.beat(['pinky2'])
    res, gh = _serve(node, 'REST')
    assert not res.success and res.reason == 'MOTION_FOLD: E_STOP' and gh.ended == 'abort'
    assert _serve(node, 'REST')[0] is None      # 정지 중에는 받지 않음
    node.during = None
    node.fms.beat(['pinky3'])                   # 다른 AMR 의 정지는 상관없음
    assert _serve(node, 'REST')[0].success


def test_serving_needs_first_heartbeat(node, monkeypatch):
    """관제 신호를 한 번도 못 받았으면 AMR 의 작업을 시작하지 않고 잠금을 놓음."""
    from frybot_arm import cook_arm_driver as drv
    monkeypatch.setattr(drv, 'FIRST_WAIT', 0.1)
    node.fms._last = None
    res, gh = _serve(node, 'REST')
    assert res.reason == 'FMS_LOST' and gh.ended == 'abort'
    assert node.calls == [] and not node.busy.locked()


def test_link_loss_recovers_by_itself(node):
    """통신이 한 번 끊겼어도 관절값이 읽히면 상태가 돌아오고, 다음 접기가 준비 확인 뒤 됨."""
    node.results['MOTION_FOLD'] = 'ARM_OFFLINE'
    assert not _serve(node, 'REST')[0].success and node.error == 'ARM_OFFLINE'
    sent = []
    node.pub_serving_status.publish = sent.append
    node._publish()
    node._serving_status()
    assert (sent[-1].state, sent[-1].error) == ('IDLE', '')
    node.results.clear()
    assert _serve(node, 'REST')[0].success and node.error == ''
