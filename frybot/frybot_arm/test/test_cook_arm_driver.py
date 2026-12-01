"""조리 팔 실물 구동부(cook_arm_driver) 시험: 팔별 구역, 자리 표시 동작.

[수정 2026-12-01] 신규: 양팔 조리 셀 2단계(정정 5). 실물·ROS 액션 없이
JobRunner 와 가짜 백엔드(FakeBackend)로 돈다.
"""
import copy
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


def _runner(arm: str, move_sec: float = 0.01, **cfg_over):
    cfg = load_arm_config(POSES, arm)
    cfg.update(cfg_over)
    fake = FakeBackend(cfg['base'], move_sec)
    return JobRunner(fake, cfg), fake


def test_arm_sections_and_roles():
    """팔마다 역할과 작업 구역이 다름(웍 팔: 그리퍼 없음)."""
    b = load_arm_config(POSES, 'cook_arm_b')
    a = load_arm_config(POSES, 'cook_arm_a')
    assert b['role'] == '웍 팔' and not b['gripper']
    assert a['role'] == '보조 팔' and a['gripper']
    assert {'STIR_FRY', 'WOK_HOLD', 'POUR'} <= set(b['jobs'])
    assert {'STIR_ASSIST', 'FETCH_BOWL', 'PLACE_HANDOFF'} <= set(a['jobs'])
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
