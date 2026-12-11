"""조리 팔 실물 구동부(cook_arm_driver) 시험: 팔별 구역, 자리 표시 동작.

[수정 2026-12-01] 신규: 양팔 조리 셀 2단계(정정 5). 실물·ROS 액션 없이
JobRunner 와 가짜 백엔드(FakeBackend)로 돈다.
"""
import copy
import json
import os
import sys
import threading
import time

import pytest
import rclpy

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

# [수정 2026-12-01] 작업 지시 24: 노드 시험용 CookArmDriver
from frybot_arm.cook_arm_driver import CookArmDriver  # noqa: E402
from frybot_arm.cook_arm_driver import FakeBackend  # noqa: E402
from frybot_arm.cook_arm_driver import JobRunner  # noqa: E402
from frybot_arm.cook_arm_driver import load_arm_config  # noqa: E402

POSES = os.path.join(os.path.dirname(__file__), '..', 'config',
                     'cook_arm_poses.yaml')
# [수정 2026-12-04] 팀 동작 JSON 적용 뒤 config 의 젓기·웍질은 궤적 재생.
# 자세 목록(steps) 형식 시험은 2026-12-01 자리 표시 판 사본으로 함
POSES_STEPS = os.path.join(os.path.dirname(__file__), 'data',
                           'cook_arm_poses_steps.yaml')


# [수정 2026-12-04] path 인자(기본: steps 사본)
def _runner(arm: str, move_sec: float = 0.01, path: str = POSES_STEPS,
            **cfg_over):
    cfg = load_arm_config(path, arm)
    cfg.update(cfg_over)
    fake = FakeBackend(cfg['base'], move_sec)
    return JobRunner(fake, cfg), fake


def test_arm_sections_and_roles():
    """팔마다 역할과 작업 구역이 다름(웍 팔: 그리퍼 없음)."""
    b = load_arm_config(POSES, 'cook_arm_b')
    a = load_arm_config(POSES, 'cook_arm_a')
    assert b['role'] == '웍 팔' and not b['gripper']
    assert a['role'] == '보조 팔' and a['gripper']
    # [수정 2026-12-11] 작업 지시 48 E(T-115): 5단계 볶음밥 작업 값 삭제
    assert set(b['jobs']) == {'PLATE/SEASONED'}
    assert set(a['jobs']) == {'PLACE_HANDOFF'}
    with pytest.raises(ValueError):
        load_arm_config(POSES, 'cook_arm_x')


def test_job_outside_arm_section_is_no_pose():
    """그 팔의 구역에 없는 작업은 NO_POSE.

    [수정 2026-12-01] 작업 지시 24 arm A-9: LOAD_BASKET 은 빈 작업에서 없는
    작업이 됨(결과는 같은 NO_POSE).
    """
    rb, _ = _runner('cook_arm_b')
    assert rb.run('STIR_ASSIST', '', 1.0, lambda: False) == 'NO_POSE'
    ra, fake = _runner('cook_arm_a')
    assert ra.run('POUR', '', 1.0, lambda: False) == 'NO_POSE'
    assert ra.run('LOAD_BASKET', '', 1.0, lambda: False) == 'NO_POSE'
    assert not [c for c in fake.log if c[0] == 'send_angles']


# [수정 2026-12-01] 작업 지시 20 추가 1: 젓기는 J2 30 ↔ 0도 2번 왕복
# (예전 J1 +20 → -20 → 0)
def test_stir_assist_gripper_and_poses():
    """STIR_ASSIST: 그리퍼 닫기 → J2 30 → 0 → 30 → 0 → 그리퍼 열기."""
    r, fake = _runner('cook_arm_a')
    assert r.run('STIR_ASSIST', 'stir', 0.0, lambda: False) == 'OK'
    seq = [c for c in fake.log if c[0] in ('send_angles', 'gripper')]
    assert seq[0] == ('gripper', 0, r.cfg['speed'])
    assert [c[1] for c in seq[1:5]] == [[0, 30, 0, 0, 0, 0], [0] * 6,
                                        [0, 30, 0, 0, 0, 0], [0] * 6]
    assert seq[-1] == ('gripper', 100, r.cfg['speed'])


def test_wok_arm_skips_gripper_and_holds():
    """웍 팔: WOK_HOLD 는 움직이지 않고 시간만, 그리퍼 명령 없음."""
    r, fake = _runner('cook_arm_b')
    t0 = time.time()
    assert r.run('WOK_HOLD', 'stir', 0.3, lambda: False) == 'OK'
    assert time.time() - t0 >= 0.29
    assert not [c for c in fake.log if c[0] in ('send_angles', 'gripper')]


def test_phase_override_hold():
    """FETCH_BOWL@pour: 붓는 구간에서는 접시를 든 채 정지."""
    r, fake = _runner('cook_arm_a')
    assert r.run('FETCH_BOWL', 'pour', 0.1, lambda: False) == 'OK'
    assert not [c for c in fake.log if c[0] == 'send_angles']
    assert r.run('FETCH_BOWL', 'fetch', 0.1, lambda: False) == 'OK'
    # [수정 2026-12-01] 작업 지시 20 추가 1: 담기는 J3 60 ↔ 0도 2번 왕복
    # (예전 J1 +30 → 0)
    assert [c[1][2] for c in fake.log if c[0] == 'send_angles'] == [
        60, 0, 60, 0]
    assert [c[0] for c in fake.log if c[0] in (
        'send_angles', 'gripper')][:2] == ['send_angles', 'gripper']


# [수정 2026-12-01] 작업 지시 20 추가 1: 웍질은 J1 ±30도 2번 왕복 뒤 0도
# (횟수 고정, duration 을 쓰지 않음. 예전 ±10도를 duration 동안 반복)
def test_stir_fry_two_round_trips_then_base():
    """STIR_FRY: J1 +30 → -30 → +30 → -30 → 0, duration 과 무관."""
    for duration in (0.0, 5.0):
        r, fake = _runner('cook_arm_b', move_sec=0.05)
        t0 = time.time()
        assert r.run('STIR_FRY', 'toss', duration, lambda: False) == 'OK'
        assert time.time() - t0 < 3.0
        sent = [c[1][0] for c in fake.log if c[0] == 'send_angles']
        assert sent == [30, -30, 30, -30, 0]


def test_cancel_stops_in_place():
    """취소가 오면 그 자리에 세우고 CANCELED."""
    r, fake = _runner('cook_arm_a', move_sec=1.0)
    flag = threading.Event()
    threading.Timer(0.2, flag.set).start()
    assert r.run('PLACE_HANDOFF', '', 0.0, flag.is_set) == 'CANCELED'
    assert fake.log[-1] == ('stop',)
    q = fake.get_angles()[0]
    assert 0.0 < q < 45.0          # 가는 도중에 섬


def test_timeout_and_offline():
    """제시간에 못 닿으면 ARM_TIMEOUT, 응답이 없으면 ARM_OFFLINE."""
    r, fake = _runner('cook_arm_a', move_sec=5.0, move_timeout=0.2)
    assert r.run('PLACE_HANDOFF', '', 0.0, lambda: False) == 'ARM_TIMEOUT'
    assert fake.log[-1] == ('stop',)
    r2, fake2 = _runner('cook_arm_a')
    fake2.get_angles = lambda: None
    assert r2.run('PLACE_HANDOFF', '', 0.0, lambda: False) == 'ARM_OFFLINE'


def test_bad_pose_rejected(tmp_path):
    """관절 한계 밖 자세는 읽을 때 거부."""
    import yaml
    data = yaml.safe_load(open(POSES, encoding='utf-8'))
    data = copy.deepcopy(data)
    data['arms']['cook_arm_b']['jobs']['POUR'] = [[0, 170, 0, 0, 0, 0]]
    # [수정 2026-12-04] 동작 파일 경로는 자세 파일 기준이라 절대 경로로
    data['motions'] = {k: os.path.join(os.path.dirname(os.path.abspath(
        POSES)), v) for k, v in data.get('motions', {}).items()}
    p = tmp_path / 'bad.yaml'
    p.write_text(yaml.safe_dump(data, allow_unicode=True), encoding='utf-8')
    with pytest.raises(ValueError):
        load_arm_config(str(p), 'cook_arm_b')


# [수정 2026-12-01] 작업 지시 24 F4: speed 를 0 이 아닌 값으로 줘도 기동
def test_node_starts_with_nonzero_speed():
    """speed:=30, backend:=fake 로 노드가 뜨고 설정 속도가 30."""
    rclpy.init(args=['--ros-args', '-p', 'speed:=30', '-p', 'backend:=fake',
                     '-p', 'arm_id:=cook_arm_a'])
    try:
        node = CookArmDriver()
        assert node.cfg['speed'] == 30
        node.destroy_node()
    finally:
        rclpy.shutdown()


# [수정 2026-12-01] 작업 지시 24 F2: 노드 종료 표시가 서면 작업이 멈춤
def test_stopping_flag_stops_running_job():
    """stopping 이 서면 실행 중인 작업이 다음 자세를 보내지 않고 CANCELED."""
    node = CookArmDriver.__new__(CookArmDriver)
    node.stopping = threading.Event()
    gh = type('G', (), {'is_cancel_requested': False})()
    r, fake = _runner('cook_arm_a', move_sec=0.3)
    threading.Timer(0.15, node.stopping.set).start()
    reason = r.run('STIR_ASSIST', 'stir', 0.0,
                   lambda: node._stop_requested(gh))
    assert reason == 'CANCELED'
    sent = [c for c in fake.log if c[0] == 'send_angles']
    assert len(sent) <= 1


# [수정 2026-12-05] 작업 지시 28 10.2 2·3번: 생존 신호 감시, 동시 목표 거절
class _GH:
    """액션 목표 핸들 대역(요청, 끝낸 방식, 피드백)."""

    def __init__(self, job: str, phase: str = '') -> None:
        self.request = type('Goal', (), {
            'job': job, 'task_id': 'C1', 'duration': 0.0, 'arm_id': '',
            'params_json': json.dumps({'phase': phase})})()
        self.is_cancel_requested = False
        self.ended = ''

    def publish_feedback(self, fb) -> None:
        pass

    def succeed(self) -> None:
        self.ended = 'succeed'

    def canceled(self) -> None:
        self.ended = 'canceled'

    def abort(self) -> None:
        self.ended = 'abort'


@pytest.fixture
def arm_node():
    """가짜 백엔드 조리 팔 노드(cook_arm_a, 자세 목록 사본, 이동 0.3 s)."""
    rclpy.init(args=['--ros-args', '-p', 'backend:=fake', '-p',
                     'arm_id:=cook_arm_a', '-p', f'poses_file:={POSES_STEPS}',
                     '-p', 'fake_move_sec:=0.3', '-p', 'fms_timeout:=0.3'])
    node = CookArmDriver()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_second_goal_rejected_at_accept(arm_node):
    """3번: 수락 단계에서 잠금을 잡아 거의 동시에 온 두 번째 목표는 거절."""
    from rclpy.action import GoalResponse
    g = _GH('STIR_ASSIST', 'stir').request
    assert arm_node._goal(g) == GoalResponse.ACCEPT
    assert arm_node._goal(g) == GoalResponse.REJECT
    assert arm_node.busy.locked()


def test_concurrent_goals_only_one_accepted(arm_node):
    """3번: 스레드 8개가 동시에 수락을 요청해도 하나만 ACCEPT."""
    from rclpy.action import GoalResponse
    g = _GH('STIR_ASSIST', 'stir').request
    gate, out = threading.Barrier(8), []

    def ask():
        gate.wait()
        out.append(arm_node._goal(g))

    th = [threading.Thread(target=ask) for _ in range(8)]
    for t in th:
        t.start()
    for t in th:
        t.join()
    assert out.count(GoalResponse.ACCEPT) == 1


def _run_job(node, gh):
    """수락(잠금)을 거쳐 작업을 실행한다."""
    from rclpy.action import GoalResponse
    assert node._goal(gh.request) == GoalResponse.ACCEPT
    return node._job(gh)


def test_fms_lost_stops_job(arm_node):
    """2번: 한 번 받은 뒤 fms_timeout 넘게 끊기면 멈추고 FMS_LOST."""
    arm_node.fms.beat([])
    gh = _GH('STIR_ASSIST', 'stir')
    res = _run_job(arm_node, gh)
    assert res.reason == 'FMS_LOST' and gh.ended == 'abort'
    assert ('stop',) in arm_node.backend.log
    assert not arm_node.busy.locked()


def test_estop_list_stops_job(arm_node):
    """2번: 정지 목록에 자기 팔 이름이 오면 멈추고 E_STOP."""
    arm_node.fms.timeout = 10.0
    arm_node.fms.beat([])
    threading.Timer(0.2, lambda: arm_node.fms.beat(['cook_arm_a'])).start()
    gh = _GH('STIR_ASSIST', 'stir')
    res = _run_job(arm_node, gh)
    assert res.reason == 'E_STOP' and gh.ended == 'abort'


def test_goal_rejected_while_stopped(arm_node):
    """2번: 정지 목록에 있는 동안은 새 작업을 받지 않음."""
    from rclpy.action import GoalResponse
    arm_node.fms.beat(['cook_arm_a'])
    assert arm_node._goal(_GH('STIR_ASSIST').request) == GoalResponse.REJECT
    assert not arm_node.busy.locked()


def test_no_heartbeat_does_not_block(arm_node):
    """2번: 생존 신호를 한 번도 못 받았으면(단독 시험) 예전처럼 끝까지."""
    gh = _GH('STIR_ASSIST', 'stir')
    res = _run_job(arm_node, gh)
    assert res.reason == 'OK' and gh.ended == 'succeed'
    assert arm_node.fms_warned


# [수정 2026-12-05] 작업 지시 35 C: 대기 자세 복귀(RECOVER)
def test_recover_opens_gripper_then_goes_to_base_slowly():
    """오른팔: 그리퍼 열기 → base 로 속도 20 이동, 자세 파일과 무관."""
    from frybot_arm.cook_arm_driver import RECOVER_SPEED
    runner, fake = _runner('cook_arm_a', path=POSES)
    fake.send_angles([10, -40, -80, 30, 0, 0], 50)
    time.sleep(0.02)
    fake.log.clear()
    assert runner.run('RECOVER', '', 0.0, lambda: False) == 'OK'
    kinds = [x[0] for x in fake.log]
    grip = next(x for x in fake.log if x[0] == 'gripper')
    move = next(x for x in fake.log if x[0] == 'send_angles')
    assert kinds.index('gripper') < kinds.index('send_angles')
    assert grip[1] == runner.cfg['gripper_open']
    assert move[1] == runner.cfg['base'] and move[2] == RECOVER_SPEED
    assert max(abs(a - b) for a, b in zip(
        fake.get_angles(), runner.cfg['base'], strict=True)) < 0.5


def test_recover_wok_arm_has_no_gripper_command():
    """웍 팔(그리퍼 없음): 그리퍼 명령 없이 base 로."""
    runner, fake = _runner('cook_arm_b', path=POSES)
    assert runner.run('RECOVER', '', 0.0, lambda: False) == 'OK'
    assert not [x for x in fake.log if x[0] == 'gripper']
    assert [x for x in fake.log if x[0] == 'send_angles']


def test_recover_cancel_and_offline():
    """복귀도 취소되면 그 자리에 서고, 팔 응답이 없으면 ARM_OFFLINE."""
    runner, fake = _runner('cook_arm_a', move_sec=2.0, path=POSES)
    fake.send_angles([10, -40, -80, 30, 0, 0], 50)
    time.sleep(2.1)
    t0 = time.time()
    r = runner.run('RECOVER', '', 0.0, lambda: time.time() - t0 > 0.3)
    assert r == 'CANCELED' and fake.log[-1] == ('stop',)
    fake.get_angles = lambda: None
    assert runner.run('RECOVER', '', 0.0, lambda: False) == 'ARM_OFFLINE'


# [수정 2026-12-11] 작업 지시 48 C(R05-09, T-113): 작업 잠금이 풀리는지
@pytest.mark.parametrize('bad', ['[1, 2]', '3', '"x"', '{not json'])
def test_bad_params_json_fails_and_releases_lock(arm_node, bad):
    """(a) params_json 이 JSON 객체가 아니면 BAD_PARAMS, 잠금은 풀림."""
    gh = _GH('STIR_ASSIST', 'stir')
    gh.request.params_json = bad
    res = _run_job(arm_node, gh)
    assert res.reason == 'BAD_PARAMS' and gh.ended == 'abort'
    assert not arm_node.busy.locked()
    ok = _run_job(arm_node, _GH('STIR_ASSIST', 'stir'))
    assert ok.reason == 'OK'


def test_accepted_goal_never_executed_releases_lock(arm_node):
    """(b) 수락했는데 실행이 불리지 않으면 EXEC_START_SEC 뒤 잠금을 풂."""
    from rclpy.action import GoalResponse

    from frybot_arm.cook_arm_driver import EXEC_START_SEC
    g = _GH('STIR_ASSIST', 'stir').request
    assert arm_node._goal(g) == GoalResponse.ACCEPT
    now = time.monotonic()
    assert not arm_node._release_stale(now + EXEC_START_SEC - 1.0)
    assert arm_node.busy.locked()
    assert arm_node._release_stale(now + EXEC_START_SEC + 1.0)
    assert not arm_node.busy.locked()
    assert arm_node._goal(g) == GoalResponse.ACCEPT


def test_late_execute_after_release_still_runs_alone(arm_node):
    """(b) 잠금을 푼 뒤 늦은 실행은 다시 잡고, 다른 작업이 잡았으면 거절."""
    from rclpy.action import GoalResponse

    from frybot_arm.cook_arm_driver import EXEC_START_SEC
    gh = _GH('STIR_ASSIST', 'stir')
    assert arm_node._goal(gh.request) == GoalResponse.ACCEPT
    arm_node._release_stale(time.monotonic() + EXEC_START_SEC + 1.0)
    res = arm_node._job(gh)
    assert res.reason == 'OK' and not arm_node.busy.locked()
    other = _GH('STIR_ASSIST', 'stir')
    assert arm_node._goal(other.request) == GoalResponse.ACCEPT
    arm_node._release_stale(time.monotonic() + EXEC_START_SEC + 1.0)
    assert arm_node.busy.acquire(blocking=False)   # 새 작업이 잡은 것처럼
    res = arm_node._job(other)
    assert res.reason == 'REJECTED' and other.ended == 'abort'
    assert arm_node.busy.locked()
    arm_node.busy.release()
