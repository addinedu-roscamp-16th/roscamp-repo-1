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
            'job': job, 'task_id': 'C1', 'duration': 0.0, 'arm_id': 'cook_arm_a',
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


def test_late_execute_after_release_is_rejected(arm_node):
    """(b) 만료된 작업은 다른 작업의 유무와 관계없이 거절."""
    from rclpy.action import GoalResponse

    from frybot_arm.cook_arm_driver import EXEC_START_SEC
    gh = _GH('STIR_ASSIST', 'stir')
    assert arm_node._goal(gh.request) == GoalResponse.ACCEPT
    arm_node._release_stale(time.monotonic() + EXEC_START_SEC + 1.0)
    res = arm_node._job(gh)
    assert res.reason == 'REJECTED' and not arm_node.busy.locked()
    other = _GH('STIR_ASSIST', 'stir')
    assert arm_node._goal(other.request) == GoalResponse.ACCEPT
    arm_node._release_stale(time.monotonic() + EXEC_START_SEC + 1.0)
    assert arm_node.busy.acquire(blocking=False)   # 새 작업이 잡은 것처럼
    res = arm_node._job(other)
    assert res.reason == 'REJECTED' and other.ended == 'abort'
    assert arm_node.busy.locked()
    arm_node.busy.release()


# ── [수정 2026-12-14] 이름 동작(MOTION_*): joint_motion + JobRunner ──────────
# 검토: ~/Desktop/jetcobot_plate_grasp_lab/CLAUDE_ARM_REVIEW.md
from frybot_arm.arms.aa85 import aa85_motions  # noqa: E402
from frybot_arm.core import joint_motion  # noqa: E402

FAR = [-41.13, -60.55, -73.56, 60.38, 7.03, -51.06]   # 2026-12-14 aa85 실측


def _named(arm='cook_arm_a', start=FAR, move_sec=0.05):
    """실제 자세 파일(config) + 가짜 팔을 start 자세에 둔 JobRunner."""
    runner, fake = _runner(arm, move_sec=move_sec, path=POSES)
    fake._from = fake._to = list(start)
    return runner, fake


def _sends(fake):
    return [e for e in fake.log if e[0] == 'send_angles']


def _go(runner, name, arm='cook_arm_a', speed=40, canceled=lambda: False):
    return joint_motion.execute(runner, arm, name, canceled,
                                lambda *_: None, speed)


def test_named_home_from_far_pose_two_stage():
    """HOME: 홈 근처가 아니어도 됨. 1) J1·J6 유지·속도 51(20 x 2.55, [수정 2026-12-24]) 2) 홈, 끝은 POSE_1."""
    runner, fake = _named()
    assert _go(runner, 'home') == 'OK'
    s = _sends(fake)
    assert len(s) == 2
    first, second = s[0][1], s[1][1]
    assert first[0] == FAR[0] and first[5] == FAR[5]          # J1·J6 그대로
    assert first[1:5] == aa85_motions.POSE_1[1:5] and s[0][2] == 51
    assert second == aa85_motions.POSE_1 and s[1][2] == 100
    assert ('focus_all_servos',) in fake.log
    assert fake.log.index(('focus_all_servos',)) < fake.log.index(s[0])
    assert max(abs(a - b) for a, b in
               zip(fake.get_angles(), aa85_motions.POSE_1)) < 0.01


def test_scoop_segment_speeds():
    """[수정 2026-12-23] 결정 8: 쓸어 담기(serve_rice)는 이동마다 배수(1.2, 1.2, 0.8, 1.3, 0.8), 첫 이동은 SDK 20 기준."""
    runner, fake = _named()
    assert _go(runner, 'serve_rice') == 'OK'
    assert [x[2] for x in _sends(fake)] == [24, 48, 32, 52, 32]


def test_named_arrives_with_real_offset():
    """실측처럼 목표에서 1.2° 모자라게 멈춰도 OK(전에는 0.5° 기준이라 실패)."""
    runner, fake = _named()
    real = fake.send_angles

    def short(target, speed, _async=False):
        real([v - 1.2 for v in target], speed)
    fake.send_angles = short
    assert _go(runner, 'home') == 'OK'


def test_named_stops_far_is_timeout_and_stopped():
    """목표에서 10° 넘게 떨어져 멈추면 ARM_TIMEOUT, stop 보냄."""
    runner, fake = _named()
    real = fake.send_angles

    def short(target, speed, _async=False):
        real([target[0] - 20] + list(target[1:]), speed)
    fake.send_angles = short
    r = _go(runner, 'serve_rice')   # [수정 2026-12-18] pick_plate·pick_turner 는 카메라 동작(TRACKS)
    assert r.startswith('ARM_TIMEOUT') and ('stop',) in fake.log


def test_named_collision_protection_blocks_motion():
    """오류 19(충돌 보호)면 움직이지 않음. 지우기 뒤 0 이면 동작."""
    runner, fake = _named()
    fake.error_code = 19
    r = _go(runner, 'home')
    assert r.startswith('COLLISION_PROTECTION error=19')
    assert not _sends(fake) and ('focus_all_servos',) not in fake.log
    assert joint_motion.clear_error(runner).startswith('OK ERROR_CLEARED')
    assert _go(runner, 'home') == 'OK'


def test_named_error_not_cleared_reports():
    """지우기 뒤에도 오류가 남으면 ERROR_NOT_CLEARED(전원 재투입 안내)."""
    runner, fake = _named()
    fake.error_code = 19
    fake.clear_error_information = lambda: -1     # 지워지지 않는 팔
    r = joint_motion.clear_error(runner)
    assert r.startswith('ERROR_NOT_CLEARED') and 'after=19' in r


def test_named_error_after_move_stops():
    """이동 뒤 오류 코드가 생기면 다음 단계로 가지 않고 실패."""
    runner, fake = _named()
    real = fake.send_angles

    def collide(target, speed, _async=False):
        real(target, speed)
        fake.error_code = 17
    fake.send_angles = collide
    r = _go(runner, 'serve_rice')   # [수정 2026-12-18] pick_plate·pick_turner 는 카메라 동작(TRACKS)
    assert r.startswith('COLLISION_PROTECTION error=17')
    assert len(_sends(fake)) == 1


def test_named_unreadable_state_blocks():
    """오류 코드·전원·연결을 읽지 못하면(-1) 정상으로 보지 않음."""
    for attr, want in (('get_error_information', 'STATE_UNCONFIRMED'),
                       ('is_power_on', 'POWER_UNCONFIRMED'),
                       ('is_all_servo_enable', 'SERVO_LINK_UNCONFIRMED')):
        runner, fake = _named()
        setattr(fake, attr, lambda: -1)
        assert _go(runner, 'home').startswith(want), attr
        assert not _sends(fake)


def test_named_j6_boundary_rejected_before_moving():
    """1215_02의 첫 J6 목표 -0.61°로 진입할 때 180°를 넘으면 전체 거부."""
    runner, fake = _named(start=[0.] * 5 + [180.])
    r = _go(runner, 'cook_fried_chicken')
    assert r.startswith('J6_BOUNDARY') and not _sends(fake)


def test_named_plan_checks():
    """plan: 관절 한계, 그리퍼 없는 팔, only 로 일부 관절만."""
    steps = [('moveJ', ([0, 0, 0, 0, 0, 200], (1, 2, 3, 4, 5, 6)))]
    with pytest.raises(ValueError, match='JOINT_LIMIT'):
        joint_motion.plan(steps, [0] * 6, True)
    with pytest.raises(ValueError, match='NO_GRIPPER'):
        joint_motion.plan([('gripper', 0)], [0] * 6, False)
    out = joint_motion.plan([('moveJ', ([9] * 6, (2,)))], [1] * 6, True)
    assert out == [('moveJ', [1.0, 9.0, 1.0, 1.0, 1.0, 1.0])]


def test_named_gripper_checks_missing_ack():
    """응답이 없더라도 실제 개폐 위치와 정지 상태가 확인되면 계속한다."""
    from frybot_arm.cook_arm_driver import GripperUnconfirmed
    runner, fake = _named(start=aa85_motions.POSE_1)
    real = fake.set_gripper_value

    def grip(v, sp):
        real(v, sp)
        raise GripperUnconfirmed('GRIPPER_UNCONFIRMED sdk=-1')
    fake.set_gripper_value = grip
    assert _go(runner, 'open_start') == 'OK'
    assert [e for e in fake.log if e[0] == 'gripper'] == [
        ('gripper', 100, runner.cfg['speed'])]


def test_named_cancel_stops():
    """취소하면 CANCELED, stop 보냄."""
    runner, fake = _named(move_sec=2.0)
    t0 = time.time()
    r = _go(runner, 'home', canceled=lambda: time.time() - t0 > 0.3)
    assert r == 'CANCELED' and ('stop',) in fake.log


def test_named_wok_arm_home():
    """왼팔 HOME → POSE_2(구동부 base), 그리퍼 명령 없음."""
    from frybot_arm.arms.aab4 import aab4_motions
    runner, fake = _named('cook_arm_b')
    assert _go(runner, 'home', 'cook_arm_b') == 'OK'
    assert _sends(fake)[-1][1] == aab4_motions.POSE_2
    assert not [e for e in fake.log if e[0] == 'gripper']


@pytest.fixture
def named_node():
    """이름 동작을 켠 가짜 조리 팔 노드(cook_arm_a, config 자세 파일)."""
    rclpy.init(args=['--ros-args', '-p', 'backend:=fake', '-p',
                     'arm_id:=cook_arm_a', '-p', f'poses_file:={POSES}',
                     '-p', 'fake_move_sec:=0.05', '-p', 'named_motions:=true'])
    node = CookArmDriver()
    node.backend._from = node.backend._to = list(FAR)
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _motion(node, job, params=None):
    gh = _GH(job)
    gh.request.arm_id = 'cook_arm_a'
    gh.request.params_json = json.dumps(params or {})
    return _run_job(node, gh), gh


def test_node_servo_release_blocks_until_focus(named_node):
    """해제(-1 응답) 뒤 이동은 거부, 토크 켜기(-1 응답) 뒤에는 이동 가능."""
    res, gh = _motion(named_node, 'MOTION_SERVO_RELEASE')
    assert res.success and 'RELEASE_SENT sdk=-1 torque=unverified' in res.reason
    res, gh = _motion(named_node, 'MOTION_HOME')
    assert not res.success and res.reason.startswith('SERVO_RELEASED')
    assert not [e for e in named_node.backend.log if e[0] == 'send_angles']
    res, _ = _motion(named_node, 'MOTION_SERVO_RELEASE')   # 다시 보내도 됨
    assert res.success
    res, _ = _motion(named_node, 'MOTION_SERVO_FOCUS')
    assert res.success and 'FOCUS_SENT' in res.reason
    res, gh = _motion(named_node, 'MOTION_HOME', {'speed': 30})
    assert res.success and gh.ended == 'succeed', res.reason
    assert [e[2] for e in named_node.backend.log
            if e[0] == 'send_angles'] == [51, 76]   # [수정 2026-12-24] 20·30 x 2.55
    assert not named_node.busy.locked()


def test_node_read_state_and_clear_error(named_node):
    """READ_STATE 는 진단값(오류 설명·서보 상태) 포함, CLEAR_ERROR 는 재확인."""
    named_node.backend.error_code = 19
    res, _ = _motion(named_node, 'MOTION_READ_STATE')
    st = json.loads(res.reason[3:])
    assert res.success and st['error'] == 19
    assert st['error_text'].startswith('충돌 보호')
    assert st['servo_status'] == [0] * 6 and st['last_servo_command'] == 'UNKNOWN'
    res, _ = _motion(named_node, 'MOTION_HOME')
    assert not res.success and 'COLLISION_PROTECTION' in res.reason
    res, _ = _motion(named_node, 'MOTION_CLEAR_ERROR')
    assert res.success and 'after=0' in res.reason
    res, _ = _motion(named_node, 'MOTION_HOME')
    assert res.success, res.reason


def test_node_motion_speed_param_checked(named_node):
    """params_json speed 는 1~100 정수만, 모르는 동작은 수락 단계에서 거절."""
    from rclpy.action import GoalResponse
    for bad in ({'speed': 0}, {'speed': 101}, {'speed': 'x'}, {'speed': True}):
        gh = _GH('MOTION_HOME')
        gh.request.arm_id = 'cook_arm_a'
        gh.request.params_json = json.dumps(bad)
        assert named_node._goal(gh.request) == GoalResponse.REJECT, bad
    gh = _GH('MOTION_NOPE')
    gh.request.arm_id = 'cook_arm_a'
    assert named_node._goal(gh.request) == GoalResponse.REJECT
    assert not named_node.busy.locked()


def test_node_joint_states_during_motion(named_node):
    """작업이 잠금을 쥐고 있어도 방금 읽은 관절값으로 joint_states 발행."""
    got = []
    named_node.pub_js.publish = got.append
    named_node.runner.read_angles()            # 캐시 채움
    with named_node.lock:                      # 작업이 시리얼을 쓰는 중
        named_node._publish()
    assert len(got) == 1 and len(got[0].position) == 6


# [수정 2026-12-14] 독립 검토에서 재현된 실패 사례
@pytest.mark.parametrize('cell', [False, True])
def test_no_progress_eight_degrees(cell):
    runner, fake = _named()
    target = list(FAR)
    target[0] += 8
    fake.send_angles = lambda *args: None
    result = (runner.step([dict(q=target, label='pose')], 20, lambda: False) if cell
              else runner._settle(target, lambda: False, 20))
    assert result == 'ARM_TIMEOUT' and ('stop',) in fake.log


@pytest.mark.parametrize('job', ['home', 'open_start'])
def test_cancel_during_focus(job):
    runner, fake = _named()
    result = _go(runner, job, canceled=lambda: ('focus_all_servos',) in fake.log)
    assert result == 'CANCELED'
    assert fake.log == [('focus_all_servos',), ('stop',)]


def test_gripper_fault_is_not_success():
    runner, fake = _named()
    fake.set_gripper_value = lambda *_: setattr(fake, 'error_code', 19)
    assert _go(runner, 'open_start').startswith('COLLISION_PROTECTION error=19')
    assert ('stop',) in fake.log


@pytest.mark.parametrize('label', ['pose', 'pose:first', 'gripper:100'])
def test_tool_step_fault_blocks_before_write(label):
    runner, fake = _named()
    fake.error_code = 19
    result = runner.step([dict(q=[0]*6, label=label)], 20, lambda: False)
    assert result.startswith('COLLISION_PROTECTION error=19')
    assert not fake.log


@pytest.mark.parametrize('moving', [1, -1, 0])
def test_clear_rejects_motion_and_bad_feedback(moving):
    runner, fake = _named()
    fake.error_code = 19
    fake.is_moving = lambda: moving
    samples = iter([[0]*6, [1]*6])
    fake.get_angles = lambda: next(samples)
    assert joint_motion.clear_error(runner) == 'ARM_MOVING'
    assert not fake.log and fake.error_code == 19


# ── [수정 2026-12-14 2차] 재검토: 관절값 기준 판정, SDK 무응답·지연, 진단 ──────
def _seq(values, last):
    """values 를 차례로 돌려주고 끝나면 last 를 계속 돌려주는 함수."""
    it = iter(values)
    return lambda: next(it, last)


def test_settle_does_not_need_is_moving():
    """이동 중 is_moving 이 응답 없음(-1)이어도 관절값으로 도착 판정."""
    runner, fake = _named()
    fake.is_moving = lambda: -1
    target = list(FAR)
    target[0] += 10
    assert runner._settle(target, lambda: False, 20) == 'OK'
    assert ('stop',) not in fake.log


def test_settle_one_missed_error_read_is_retried_two_stop():
    """오류 코드 무응답 1번은 다시 읽고, 연달아 2번이면 멈추고 실패."""
    runner, fake = _named(move_sec=1.2)
    target = list(FAR)
    target[0] += 10
    fake.get_error_information = _seq([0, -1], 0)   # 보내기 전 0, 이동 중 1번 -1
    assert runner._settle(target, lambda: False, 20) == 'OK'
    runner, fake = _named(move_sec=3.0)
    fake.get_error_information = _seq([0], -1)      # 보낸 뒤 계속 -1
    assert runner._settle(target, lambda: False, 20) == 'STATE_UNCONFIRMED'
    assert fake.log[-1] == ('stop',)


def test_settle_collision_during_motion_stops():
    """이동 중 충돌 보호(19)가 나오면 바로 멈추고 그 사유로 끝남."""
    runner, fake = _named(move_sec=3.0)
    fake.get_error_information = _seq([0, 0], 19)
    target = list(FAR)
    target[0] += 30
    t0 = time.time()
    r = runner._settle(target, lambda: False, 20)
    assert r.startswith('COLLISION_PROTECTION error=19') and fake.log[-1] == ('stop',)
    assert time.time() - t0 < 2.5


def test_settle_with_slow_sdk_replies():
    """조회마다 0.08 s 걸리는(응답 지연) 팔에서도 HOME 이 끝남."""
    runner, fake = _named(move_sec=0.3)
    slow_a, slow_e = fake.get_angles, fake.get_error_information

    def angles():
        time.sleep(0.08)
        return slow_a()

    def error():
        time.sleep(0.08)
        return slow_e()
    fake.get_angles, fake.get_error_information = angles, error
    assert _go(runner, 'home') == 'OK'


def test_settle_already_at_target():
    """이미 목표에 있으면 send_angles 1번 뒤 곧 OK."""
    runner, fake = _named()
    t0 = time.time()
    assert runner._settle(list(FAR), lambda: False, 20) == 'OK'
    assert len(_sends(fake)) == 1 and time.time() - t0 < 2.0


def test_settle_bad_start_is_reason_not_exception():
    """지금 관절값이 한계 밖이면 예외 대신 사유(보내지 않음)."""
    runner, fake = _named(start=[200, 0, 0, 0, 0, 0])
    r = runner._settle([0] * 6, lambda: False, 20)
    assert r.startswith('JOINT_LIMIT J1') and not _sends(fake)


def test_clear_error_that_comes_back_is_not_cleared():
    """지운 직후 0 이어도 다시 읽어 19 면 ERROR_NOT_CLEARED."""
    runner, fake = _named()
    fake.error_code = 19
    reads = iter([19, 0, 19])            # 지우기 전, 0.5 s 뒤, 1.0 s 뒤
    fake.get_error_information = lambda: next(reads)
    r = joint_motion.clear_error(runner)
    assert r.startswith('ERROR_NOT_CLEARED') and 'recheck=19' in r


def test_read_state_extra_diagnostics():
    """READ_STATE: 관절별 이상·자유 모드, 펌웨어가 모르면 예외 이름."""
    runner, fake = _named()
    st = joint_motion.read_state(runner)
    assert st['joint_errors'] == [0] * 6 and st['free_mode'] == 0

    def boom():
        raise TimeoutError()
    fake.read_next_error = boom
    assert joint_motion.read_state(runner)['joint_errors'] == 'TimeoutError'


def test_node_job_exception_is_reason(named_node):
    """TOOL_STEP 처리 중 예외: 팔을 세우고 사유로 끝, 잠금·상태 원래대로."""
    def boom(*_a, **_k):
        raise RuntimeError('serial gone')
    named_node.runner.step = boom
    res, gh = _motion(named_node, 'TOOL_STEP', {'play': 'steps', 'keyframes': []})
    assert not res.success and res.reason == 'RuntimeError: serial gone'
    assert gh.ended == 'abort' and named_node.job == 'IDLE'
    assert not named_node.busy.locked()
    assert named_node.backend.log[-1] == ('stop',)


def test_node_tool_step_like_team_ros_agent(named_node):
    """젯코봇 도구 ros_agent.py 가 보내는 TOOL_STEP(첫 자세·자세·그리퍼)."""
    def goal(label, q, speed):
        return _motion(named_node, 'TOOL_STEP', {
            'play': 'steps', 'speed': speed,
            'keyframes': [{'t': 0.0, 'q': q, 'label': label}]})[0]
    q = [round(v + 5, 2) for v in FAR]
    assert goal('pose:first', q, 30).reason == 'OK'
    assert goal('pose', FAR, 30).reason == 'OK'
    assert goal('gripper:100', FAR, 50).reason == 'OK'
    sends = [e for e in named_node.backend.log if e[0] == 'send_angles']
    assert [s[2] for s in sends] == [20, 30]          # 첫 자세는 20 이하
    assert ('gripper', 100, named_node.cfg['speed']) in named_node.backend.log


class _P:
    """verify_device 시험용 Path 대역."""
    mac = '2c:cf:67:e5:aa:85'

    def __init__(self, p):
        self.p = str(p)

    def read_text(self):
        return _P.mac + '\n'

    def resolve(self, strict=False):
        return _P('/dev/ttyUSB0')

    def __eq__(self, other):
        return self.p == str(other.p if isinstance(other, _P) else other)

    def __str__(self):
        return self.p


@pytest.mark.parametrize('mac, fuser, err', [
    ('2c:cf:67:e5:aa:b4', (1, ''), 'Robot mismatch'),
    ('2c:cf:67:e5:aa:85', (0, ' 4321'), 'Serial busy'),
    ('2c:cf:67:e5:aa:85', (1, ''), None)])
def test_verify_device_mac_and_serial(monkeypatch, mac, fuser, err):
    """다른 로봇·시리얼 점유(젯코봇 도구 agent.py 등)면 시작하지 않음."""
    import subprocess as sp
    monkeypatch.setattr(joint_motion, 'Path', _P)
    monkeypatch.setattr(_P, 'mac', mac)
    monkeypatch.setattr(joint_motion.subprocess, 'run', lambda *a, **k:
                        sp.CompletedProcess(a, fuser[0], fuser[1], ''))
    if err is None:
        joint_motion.verify_device('cook_arm_a', '/dev/ttyJETCOBOT')
    else:
        with pytest.raises(RuntimeError, match=err):
            joint_motion.verify_device('cook_arm_a', '/dev/ttyJETCOBOT')


@pytest.mark.parametrize('mac,port,busy,error', [
    ('2c:cf:67:e5:aa:1f', '/dev/ttyUSB0', False, None),
    ('2c:cf:67:e5:aa:20', '/dev/ttyUSB0', False, 'Robot mismatch'),
    ('2c:cf:67:e5:aa:85', '/dev/ttyUSB0', False, 'Robot mismatch'),
    ('2c:cf:67:e5:aa:1f', '/dev/ttyUSB1', False, 'Port mismatch'),
    ('2c:cf:67:e5:aa:1f', '/dev/ttyUSB0', True, 'Serial busy')])
def test_transfer_device_guard(monkeypatch, mac, port, busy, error):
    from unittest.mock import Mock
    monkeypatch.setattr(joint_motion, 'Path', _P)
    monkeypatch.setattr(_P, 'mac', mac)
    monkeypatch.setattr(_P, 'resolve', lambda self, strict=False: _P(port))
    fuser = Mock(return_value=Mock(returncode=0 if busy else 1, stdout='', stderr=''))
    monkeypatch.setattr(joint_motion.subprocess, 'run', fuser)
    if error:
        with pytest.raises(RuntimeError, match=error):
            joint_motion.verify_device('jetcobot_aa1f', '/dev/ttyJETCOBOT')
    else:
        joint_motion.verify_device('jetcobot_aa1f', '/dev/ttyJETCOBOT')
    assert fuser.call_count == int(error in (None, 'Serial busy'))


@pytest.mark.parametrize('alias,usb,ok', [
    ('ttyUSB1', {'ttyUSB1': '7523'}, True),                        # 다시 꽂아 번호가 바뀜
    ('ttyUSB0', {'ttyUSB0': '7523', 'ttyUSB1': '6001'}, True),     # 다른 USB 장치가 함께 있음
    ('ttyUSB0', {'ttyUSB0': '7523', 'ttyUSB1': '7523'}, False),    # 같은 칩이 둘
    ('ttyUSB0', {'ttyUSB0': '6001', 'ttyUSB1': '7523'}, False)])   # 별칭이 다른 장치를 가리킴
def test_wok_port_follows_usb_number(tmp_path, alias, usb, ok):
    """[추가 2026-12-24] 웍 팔은 USB 번호가 아니라 별칭과 하나뿐인 CH340 으로 포트를 찾음."""
    dev, tty = tmp_path / 'dev', tmp_path / 'tty'
    dev.mkdir()
    for n, (name, chip) in enumerate(usb.items()):
        (dev / name).touch()
        port = tmp_path / f'usb{n}' / f'{n}-1:1.0' / name
        port.mkdir(parents=True)
        (tmp_path / f'usb{n}' / 'idVendor').write_text('1a86\n')
        (tmp_path / f'usb{n}' / 'idProduct').write_text(chip + '\n')
        (tty / name).mkdir(parents=True)
        (tty / name / 'device').symlink_to(port)
    (dev / 'ttyJETCOBOT').symlink_to(dev / alias)
    if ok:
        assert joint_motion._wok_port(dev, tty) == dev / alias
    else:
        with pytest.raises(RuntimeError, match='Port mismatch'):
            joint_motion._wok_port(dev, tty)


def test_sdk_missing_async_rejected_before_open(monkeypatch):
    from types import ModuleType
    from frybot_arm.cook_arm_driver import MyCobotBackend

    class OlderSDK:
        def __init__(self, *args):
            pytest.fail('Serial opened before SDK check')

        def send_angles(self, angles, speed):
            pytest.fail('Unexpected movement')

    sdk = ModuleType('pymycobot.mycobot280')
    sdk.MyCobot280 = OlderSDK
    monkeypatch.setitem(sys.modules, 'pymycobot', ModuleType('pymycobot'))
    monkeypatch.setitem(sys.modules, 'pymycobot.mycobot280', sdk)
    with pytest.raises(RuntimeError, match='_async'):
        MyCobotBackend('unused', 1000000)


def test_team_arrival_sampling():
    from frybot_arm.cook_arm_driver import TeamArrival
    team = TeamArrival()
    assert team.observe(0.39, FAR, 1.9) is None
    assert team.observe(0.4, FAR, 2.0) is None
    assert team.observe(0.5, FAR, 1.9) is None
    assert team.observe(0.61, FAR, 2.0) is None
    assert team.observe(0.82, FAR, 2.0) is None
    assert team.observe(1.03, FAR, 2.0) == 'settled'
    assert team.observe(1.24, FAR, 1.9) == 'reached'


def test_team_settled_requires_existing_tolerance():
    runner, fake = _named()
    fake.send_angles = lambda *_: None
    runner.trace = []
    for offset, expected in [(2.5, 'OK'), (5.0, 'ARM_TIMEOUT')]:
        target = [FAR[0] + offset, *FAR[1:]]
        assert runner._settle(target, lambda: False, 20) == expected
        row = runner.trace[-1]
        assert row['max_error_deg'] == offset
        if expected == 'OK':
            assert row['team'] == 'settled'
            assert row['old_ready_s'] < row['elapsed_s']


def test_compare_error_stages(named_node, monkeypatch):
    """이동 전·중·후 오류 19를 구분한다. 정상 재시도에는 이전 로그가 섞이지 않는다."""
    node = named_node
    fake = node.backend
    records = []
    logger = node.get_logger()
    original = logger.info

    def capture(message, **kwargs):
        if message.startswith('ARM_COMPARE '):
            records.append(json.loads(message.removeprefix('ARM_COMPARE ')))
        original(message, **kwargs)

    monkeypatch.setattr(logger, 'info', capture)
    fake.error_code = 19
    result, _ = _motion(node, 'MOTION_HOME')
    assert not result.success and not fake.log
    assert records[-1]['backend'] == 'FakeBackend'
    # [수정 2026-12-23] 움직이기 전에 팔 모듈의 guard 가 관절값을 먼저 봄
    assert [s['stage'] for s in records[-1]['stages']] == ['guard', 'entry', 'ready']
    assert records[-1]['stages'][-1]['error'] == 19

    fake.error_code = 0
    send = fake.send_angles

    def collide(target, speed):
        send(target, speed)
        fake.error_code = 19

    fake.send_angles = collide
    fake.move_sec = 3.0
    result, _ = _motion(node, 'MOTION_HOME')
    assert not result.success and len(_sends(fake)) == 1
    assert records[-1]['stages'][-1]['during'] == 19
    assert ('stop',) in fake.log

    fake.error_code = 0
    fake.move_sec = 0.01
    fake.send_angles = send
    result, _ = _motion(node, 'MOTION_HOME')
    assert result.success and node.runner.trace is None
    rows = records[-1]['stages']
    assert [s['team'] for s in rows if s['stage'] == 'moveJ'] == ['reached'] * 2
    assert [s['error'] for s in rows if s['stage'] == 'after_move'] == [0, 0]


def test_compare_error_after_move():
    runner, fake = _named()
    runner.trace = []
    settle = runner._settle

    # [수정 2026-12-21] aa85 home 은 first_read_delay 키워드를 받음(FIRST_READ_DELAY_JOBS)
    def fault_on_arrival(*args, **kw):
        result = settle(*args, **kw)
        assert result == 'OK'
        fake.error_code = 19
        return result

    runner._settle = fault_on_arrival
    result = _go(runner, 'home')
    assert result.startswith('COLLISION_PROTECTION error=19')
    row = runner.trace[-1]
    assert row['stage'] == 'after_move' and row['error'] == 19
    stop, = row['stops']
    assert stop['sdk'] is None and stop['seconds'] >= 0
    assert len(_sends(fake)) == 1 and ('stop',) in fake.log


@pytest.mark.parametrize('attr,value,why', [
    ('is_all_servo_enable', -1, 'SERVO_LINK_UNCONFIRMED'),
    ('is_power_on', 0, 'POWER_UNCONFIRMED'),
    ('is_moving', 1, 'ARM_MOVING'),
    ('get_error_information', 19, 'COLLISION_PROTECTION'),
    ('get_error_information', False, 'STATE_UNCONFIRMED'),
    ('get_servo_status', [0, 0, 0, 0, 0, 1], 'STATE_UNCONFIRMED'),
    ('is_free_mode', 1, 'STATE_UNCONFIRMED'),
    ('get_angles', [float('nan')] * 6, 'ARM_OFFLINE'),
    ('get_angles', None, 'ARM_OFFLINE'),
    ('get_angles', [0, 0, 0, 0, -156, 0], 'JOINT_LIMIT')])
def test_ready_read_only_failure(arm_node, attr, value, why):
    setattr(arm_node.backend, attr, lambda: value)
    res, _ = _motion(arm_node, joint_motion.READY_JOB)
    assert not res.success and res.reason.startswith(why)
    assert not arm_node.backend.log


def test_ready_no_named_mode_and_no_actuation(arm_node):
    res, _ = _motion(arm_node, joint_motion.READY_JOB)
    assert res.success and res.reason == joint_motion.READY_OK
    assert not arm_node.backend.log


def test_old_execution_cannot_take_new_claim(arm_node):
    from frybot_arm.cook_arm_driver import EXEC_START_SEC
    from rclpy.action import GoalResponse
    old, new = _GH('STIR_ASSIST'), _GH('STIR_ASSIST')
    assert arm_node._goal(old.request) == GoalResponse.ACCEPT
    assert arm_node._release_stale(time.monotonic() + EXEC_START_SEC + 1)
    assert arm_node._goal(new.request) == GoalResponse.ACCEPT
    assert arm_node._job(old).reason == 'REJECTED'
    assert arm_node.busy.locked() and not arm_node.backend.log


@pytest.mark.parametrize('speed', [0, -1, 101, 4.2, False, '5'])
def test_tool_bad_speed_no_command(named_node, speed):
    res, _ = _motion(named_node, 'TOOL_STEP', {
        'play': 'steps', 'speed': speed, 'keyframes': [{'label': 'pose:first', 'q': FAR}]})
    assert not res.success and not named_node.backend.log


@pytest.mark.parametrize('reply', [-1, None])
def test_gripper_no_reply_aborts_transfer(monkeypatch, reply):
    from unittest.mock import Mock
    from frybot_arm.cook_arm_driver import MyCobotBackend
    runner, fake = _runner('jetcobot_aa1f', path=POSES)
    sdk = MyCobotBackend.__new__(MyCobotBackend)
    sdk.mc = Mock()
    sdk.mc.set_gripper_value.return_value = reply
    monkeypatch.setattr(fake, 'set_gripper_value', sdk.set_gripper_value)
    monkeypatch.setattr(runner, '_settle', Mock(return_value='OK'))
    # [수정 2026-12-18] aa1f 의 transfer_plate 는 카메라 동작(그리퍼 값을 직접 읽음)이 되어
    # 고정값 작업이 없음. 원본 첫 두 단계(자세 1 → 그리퍼 열기)만 잠시 작업으로 등록해 팀
    # 그리퍼 규칙(응답 없으면 GRIPPER_UNCONFIRMED)을 그대로 확인
    from frybot_arm.arms.aa1f import aa1f_motions

    def first_steps(robot):
        robot.moveJ([-0.61, -0.61, -0.43, -0.87, 0.79, -0.7])   # 원본 자세 1
        robot.gripper_open()
    monkeypatch.setattr(aa1f_motions, 'JOBS', {'first_steps': first_steps})
    with pytest.raises(RuntimeError, match='GRIPPER_UNCONFIRMED'):
        joint_motion.execute(runner, 'jetcobot_aa1f', 'first_steps',
                             lambda: False, lambda *_: None, 5)
    runner._settle.assert_called_once()
    sdk.mc.set_gripper_value.assert_called_once_with(100, runner.cfg['speed'])


def test_sdk_failure_not_resent():
    from unittest.mock import Mock
    from frybot_arm.cook_arm_driver import MyCobotBackend
    b = MyCobotBackend.__new__(MyCobotBackend)
    b.mc = Mock()
    b.mc.send_angles.side_effect = TypeError('_async')
    with pytest.raises(TypeError):
        b.send_angles(FAR, 5)
    b.mc.send_angles.assert_called_once_with(FAR, 5, _async=True)


def test_recover_after_send_fault():
    runner, fake = _runner('cook_arm_b')
    send = fake.send_angles

    def fail(q, speed):
        send(q, speed)
        fake.error_code = 19

    fake.send_angles = fail
    assert runner.run('RECOVER', '', 0., lambda: False).startswith('COLLISION_PROTECTION')
    assert fake.log[-1] == ('stop',)
    assert fake.error_code == 19


# [수정 2026-12-18] aab4: 이미 도착 허용 오차 안인 moveJ 는 보내지 않고 다음 단계로(joint_motion.execute)
def _sag(q, d):
    """웍 무게로 처진 자세 흉내: J2 를 d 도 낮춤."""
    out = list(q)
    out[1] -= d
    return out


def test_wok_arm_skips_already_arrived_step(monkeypatch):
    """WOK_TO_PLATE: 웍 대기 1.36° 안이면 대기 자세 명령 없이 POSE_55(첫 이동 30) → POSE_56(60)."""
    from frybot_arm.arms.aab4 import aab4_motions as m
    monkeypatch.delitem(m.TRACKS, 'wok_to_plate')   # [수정 2026-12-22] 단계별 moveJ 의 건너뛰기 규칙만 봄
    runner, fake = _named('cook_arm_b', start=_sag(m.WOK_STANDBY, 1.36))
    runner.trace = []
    assert _go(runner, 'wok_to_plate', 'cook_arm_b') == 'OK'
    sends = _sends(fake)
    assert [s[1] for s in sends] == [m.POSE_55, m.POSE_56]
    assert [s[2] for s in sends] == [30, 60]   # [수정 2026-12-24] 20·40 x 1.5
    assert [row['stage'] for row in runner.trace].count('moveJ_skip') == 1


def test_wok_arm_home_skips_fold_when_folded():
    """HOME: J2~J5 가 이미 준비 자세 1.41° 안이면 접기 명령 없이 POSE_2 를 첫 이동 속도로."""
    from frybot_arm.arms.aab4 import aab4_motions as m
    start = list(m.WOK_STANDBY)
    start[1] -= 1.36
    runner, fake = _named('cook_arm_b', start=start)
    assert _go(runner, 'home', 'cook_arm_b') == 'OK'
    sends = _sends(fake)
    assert sends[0][1] == m.POSE_2 and sends[0][2] == joint_motion.FIRST_SPEED * 1.5


def test_wok_arm_sends_when_outside_tolerance(monkeypatch):
    """허용 오차(3°) 밖이면 그 단계도 그대로 보냄."""
    from frybot_arm.arms.aab4 import aab4_motions as m
    monkeypatch.delitem(m.TRACKS, 'wok_to_plate')   # [수정 2026-12-22] 단계별 moveJ 의 건너뛰기 규칙만 봄
    runner, fake = _named('cook_arm_b', start=_sag(m.WOK_STANDBY, 3.5))
    assert _go(runner, 'wok_to_plate', 'cook_arm_b') == 'OK'
    sends = _sends(fake)
    assert [s[1] for s in sends] == [m.WOK_STANDBY, m.POSE_55, m.POSE_56]
    assert sends[0][2] == joint_motion.FIRST_SPEED * 1.5


# [수정 2026-12-19] aab4: 출발 안 한 이동은 1번만 다시 보냄(cook_arm_driver._settle)
def _drop_sends(fake, drops):
    """처음 drops 번의 send_angles 를 팔이 놓친 것처럼(기록만 하고 안 움직임)."""
    real = fake.send_angles
    left = [drops]

    def send(target, speed, _async=False):
        if left[0] > 0:
            left[0] -= 1
            fake.log.append(('send_angles', list(target), speed))
            fake.log.append(('dropped',))
            return None
        return real(target, speed, _async)
    fake.send_angles = send


def test_wok_arm_resends_once_when_no_start():
    """aab4: 첫 명령을 놓쳐도 같은 명령을 1번 다시 보내 OK."""
    from frybot_arm.arms.aab4 import aab4_motions as m
    runner, fake = _named('cook_arm_b', start=m.POSE_2)
    runner.resend_no_start = True
    _drop_sends(fake, 1)
    runner.trace = []
    assert _go(runner, 'wok_standby', 'cook_arm_b') == 'OK'
    sends = _sends(fake)
    assert [s[1] for s in sends] == [m.WOK_STANDBY, m.WOK_STANDBY]
    rows = [r for r in runner.trace if r.get('stage') == 'moveJ']
    assert rows[-1].get('resent_at') is not None and rows[-1]['resend_error'] == 0


def test_wok_arm_resend_only_once():
    """두 번 다 놓치면 세 번째는 안 보내고 ARM_TIMEOUT."""
    from frybot_arm.arms.aab4 import aab4_motions as m
    runner, fake = _named('cook_arm_b', start=m.POSE_2)
    runner.resend_no_start = True
    _drop_sends(fake, 2)
    r = _go(runner, 'wok_standby', 'cook_arm_b')
    assert r.startswith('ARM_TIMEOUT')
    assert len(_sends(fake)) == 2 and ('stop',) in fake.log


def test_no_resend_when_off():
    """설정(resend_no_start)이 꺼져 있으면 한 번만 보내고 ARM_TIMEOUT."""
    from frybot_arm.arms.aab4 import aab4_motions as m
    runner, fake = _named('cook_arm_b', start=m.POSE_2)
    runner.resend_no_start = False
    _drop_sends(fake, 1)
    r = _go(runner, 'wok_standby', 'cook_arm_b')
    assert r.startswith('ARM_TIMEOUT') and len(_sends(fake)) == 1
