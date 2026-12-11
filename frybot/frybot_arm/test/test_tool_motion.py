"""젯코봇 도구 동작(tool_motion) 시험: 설정 읽기, 구간 나누기, 구동부 자세 단위.

[수정 2026-12-02] 신규. 실물·ROS 없이 가짜 백엔드(FakeBackend)로 돈다.
"""
import os
import sys

# [수정 2026-12-11] 작업 지시 47 C-3(T-109): 쓰지 않는 import time 삭제
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm import tool_motion  # noqa: E402
from frybot_arm.cook_arm_driver import FakeBackend  # noqa: E402
from frybot_arm.cook_arm_driver import JobRunner  # noqa: E402
from frybot_arm.cook_arm_driver import load_arm_config  # noqa: E402

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')


def _motions():
    return tool_motion.load_config(os.path.join(CONFIG, 'cell_motions.yaml'))


def _old_motion(tmp_path):
    """[수정 2026-12-09] 점 30Hz(trajectory) 시험용: 예전 동작 5 파일.

    COOK_FRIED_RICE 가 볶음밥 20·22(자세 단위)로 바뀌어 임시 설정으로 읽음.
    """
    cfg = tmp_path / 'cell_motions.yaml'
    cfg.write_text(
        'jobs:\n  OLD:\n    file: '
        + os.path.join(os.path.abspath(CONFIG), 'motions',
                       'fried_rice_back_cook.json')
        + '\n    arms: {robot1: cook_arm_a, robot2: cook_arm_b}\n',
        encoding='utf-8')
    return tool_motion.load_config(str(cfg))['OLD']


def test_fried_rice_motion_has_both_arms(tmp_path):
    """예전 볶음밥 셀 동작(동작 5): 두 팔 궤적이 같은 길이(54.2초)."""
    m = _old_motion(tmp_path)
    assert m['mode'] == tool_motion.PLAY_TRAJECTORY
    assert set(m['arms']) == {'cook_arm_a', 'cook_arm_b'}
    ends = {a: tr[-1][0] for a, tr in m['arms'].items()}
    assert all(abs(t - 54.2) < 0.01 for t in ends.values()), ends
    assert 1 <= m['speed'] <= 100


def test_plan_is_approach_then_play(tmp_path):
    """구간 두 개: approach(첫 자세 하나) → play(궤적 전체)."""
    m = _old_motion(tmp_path)
    approach, play = tool_motion.plan('COOK_FRIED_RICE', m)
    assert (approach.name, play.name) == ('approach', 'play')
    for arm, track in m['arms'].items():
        a, p = approach.subjobs[arm], play.subjobs[arm]
        assert len(a.keyframes) == 1
        assert list(a.keyframes[0].q) == track[0][1]
        assert len(p.keyframes) == len(track)
        assert p.duration == track[-1][0]
        params = p.to_params('COOK_FRIED_RICE', 'play')
        assert len(params['keyframes']) == len(track)


def test_sample_interpolates():
    """sample: 점 사이 직선 보간, 범위 밖은 끝 값."""
    pts = [(0.0, [0.0] * 6), (1.0, [10.0] * 6), (2.0, [10.0, 0, 0, 0, 0, 0])]
    assert tool_motion.sample(pts, -1) == [0.0] * 6
    assert tool_motion.sample(pts, 0.5) == [5.0] * 6
    assert tool_motion.sample(pts, 1.5)[:2] == [10.0, 5.0]
    assert tool_motion.sample(pts, 9) == [10.0, 0, 0, 0, 0, 0]


def _runner():
    cfg = load_arm_config(os.path.join(CONFIG, 'cook_arm_poses.yaml'),
                          'cook_arm_b')
    fake = FakeBackend(cfg['base'], 0.01)
    return JobRunner(fake, cfg), fake


# [수정 2026-12-10] 점 재생(runner.play) 시험은 뺌: 날짜 브랜치 구동부는 팀
# 궤적 재생(_play)을 쓰고, 도구 동작은 자세 단위만 구동부로 보냄


# [수정 2026-12-09] 자세 단위(mode steps) 시험
def test_cook_fried_rice_is_pose_steps():
    """COOK_FRIED_RICE = 볶음밥 22: 자세 50개(자세 37 + 그리퍼 13), 두 팔, mode steps."""
    m = _motions()['COOK_FRIED_RICE']
    assert m['mode'] == tool_motion.PLAY_STEPS
    assert len(m['steps']) == 50
    assert sum(k == 'gripper' for _, k, _ in m['steps']) == 13
    assert {a for a, _, _ in m['steps']} == {'cook_arm_a', 'cook_arm_b'}
    # 앞쪽 3개: aa85 그리퍼 열기 → aab4 자세 → aa85 자세 (젯코봇 도구 목록 순서)
    assert [(a, k) for a, k, _ in m['steps'][:3]] == [
        ('cook_arm_a', 'gripper'), ('cook_arm_b', 'pose'),
        ('cook_arm_a', 'pose')]
    assert m['steps'][1][2] == [-74.76, -33.26, -107.45, 50.71, 0.1, 5.03]


def test_plan_steps_one_arm_per_phase():
    """자세마다 구간 하나, 구간에는 그 팔 하나. 팔마다 첫 자세는 first."""
    m = _motions()['COOK_FRIED_RICE']
    phases = tool_motion.plan_steps('COOK_FRIED_RICE', m)
    assert len(phases) == 50
    firsts = {}
    for i, (ph, (arm, kind, val)) in enumerate(zip(phases, m['steps'])):
        assert list(ph.subjobs) == [arm]
        kf = ph.subjobs[arm].keyframes
        assert len(kf) == 1
        if kind == 'gripper':
            assert kf[0].label == f'gripper:{val}'
        else:
            assert list(kf[0].q) == val
            if arm not in firsts:
                firsts[arm] = i
                assert kf[0].label == tool_motion.FIRST_LABEL
            else:
                assert kf[0].label == 'pose'
    assert set(firsts) == {'cook_arm_a', 'cook_arm_b'}


def test_driver_step_pose_and_gripper():
    """구동부 step: 자세는 send_angles 1번(첫 자세는 느리게), 그리퍼는 1번."""
    runner, fake = _runner()
    kf = [{'t': 2.0, 'q': [10, 0, 0, 0, 0, 0], 'label': 'pose:first'}]
    assert runner.step(kf, 50, lambda: False) == 'OK'
    sends = [e for e in fake.log if e[0] == 'send_angles']
    assert sends == [('send_angles', [10.0, 0, 0, 0, 0, 0], 20)]
    assert abs(fake.get_angles()[0] - 10) < 0.01
    kf = [{'t': 2.0, 'q': [20, 0, 0, 0, 0, 0], 'label': 'pose'}]
    assert runner.step(kf, 50, lambda: False) == 'OK'
    assert fake.log[-1][0] == 'send_angles' and fake.log[-1][2] == 50
    # 그리퍼: cook_arm_b 는 그리퍼 없음 → 명령 없이 OK
    g = [{'t': 1.0, 'q': [20, 0, 0, 0, 0, 0], 'label': 'gripper:0'}]
    n = len(fake.log)
    assert runner.step(g, 50, lambda: False) == 'OK'
    assert len(fake.log) == n
    # 나쁜 값
    assert runner.step([], 50, lambda: False) == 'NO_POSE'
    assert runner.step([{'t': 1, 'q': [500] * 6, 'label': 'pose'}], 50,
                       lambda: False) == 'NO_POSE'
    assert runner.step([{'t': 1, 'q': [0] * 6, 'label': 'gripper:x'}], 50,
                       lambda: False) == 'NO_POSE'


def test_driver_step_gripper_arm_a():
    """cook_arm_a(그리퍼 있음): set_gripper_value 1번."""
    cfg = load_arm_config(os.path.join(CONFIG, 'cook_arm_poses.yaml'),
                          'cook_arm_a')
    fake = FakeBackend(cfg['base'], 0.01)
    runner = JobRunner(fake, cfg)
    g = [{'t': 1.0, 'q': list(cfg['base']), 'label': 'gripper:100'}]
    assert runner.step(g, 50, lambda: False) == 'OK'
    assert [e for e in fake.log if e[0] == 'gripper'] == [
        ('gripper', 100, cfg['speed'])]


def test_driver_step_stops_far_is_timeout():
    """팔이 목표에서 10° 넘게 떨어진 채 멈추면 ARM_TIMEOUT, 가까우면 OK."""
    for off, want in ((20, 'ARM_TIMEOUT'), (5, 'OK')):
        runner, fake = _runner()
        real = fake.send_angles

        def short(target, speed, off=off, real=real):   # 목표보다 off 도 덜 감
            real([target[0] - off] + list(target[1:]), speed)
        fake.send_angles = short
        kf = [{'t': 2.0, 'q': [40, 0, 0, 0, 0, 0], 'label': 'pose'}]
        assert runner.step(kf, 50, lambda: False) == want, off


# [수정 2026-12-10] 후라이드 치킨 튀기기: 한 팔(cook_arm_a)만
def test_cook_fried_chicken_one_arm():
    """COOK_FRIED_CHICKEN = 후라이드 튀기기: 자세 15개(자세 11 + 그리퍼 4), 팔 A만."""
    m = _motions()['COOK_FRIED_CHICKEN']
    assert m['mode'] == tool_motion.PLAY_STEPS
    assert len(m['steps']) == 15
    assert sum(k == 'gripper' for _, k, _ in m['steps']) == 4
    assert {a for a, _, _ in m['steps']} == {'cook_arm_a'}
    phases = tool_motion.plan_steps('COOK_FRIED_CHICKEN', m)
    assert len(phases) == 15
    assert all(list(ph.subjobs) == ['cook_arm_a'] for ph in phases)


# [수정 2026-12-10] 볶음밥 안의 조각 (group). '볶음밥 담아주기'(SERVE_RICE)는 뺌
PIECES = {'CELL_HOME': 3, 'PICK_PLATE': 5, 'PLACE_PLATE': 6, 'PICK_TURNER': 5,
          'WOK_TO_PLATE': 3, 'SERVE_RICE_2': 4,
          'PLACE_TURNER': 4, 'WOK_RETURN': 2, 'MOVE_FOOD_PLATE': 10,
          'CELL_RETURN': 3}


def test_fried_rice_pieces_cover_whole():
    """조각 10개를 차례로 이으면 전체에서 '볶음밥 담아주기'(5자세)만 빠진 것."""
    ms = _motions()
    joined = []
    for job, n in PIECES.items():
        assert ms[job]['mode'] == tool_motion.PLAY_STEPS
        assert len(ms[job]['steps']) == n, job
        assert len(tool_motion.plan_steps(job, ms[job])) == n
        joined += ms[job]['steps']
    whole = ms['COOK_FRIED_RICE']['steps']
    assert 'SERVE_RICE' not in ms
    assert len(whole) - len(joined) == 5
    assert joined == whole[:22] + whole[27:]   # 앞 조각 3+5+6+5+3=22자세 뒤 5자세


def test_piece_unknown_group(tmp_path):
    """동작 파일에 없는 그룹이면 설정을 읽을 때 바로 알려 준다."""
    src = os.path.join(CONFIG, 'motions', 'fried_rice_22.json')
    y = tmp_path / 'c.yaml'
    y.write_text('jobs:\n  X:\n    file: ' + src + '\n    group: 없는 그룹\n'
                 '    arms: {robot1: cook_arm_a, robot2: cook_arm_b}\n',
                 encoding='utf-8')
    with pytest.raises(ValueError, match='없는 그룹'):
        tool_motion.load_config(str(y))


def test_default_speed_30():
    """[수정 2026-12-10] 설정 맨 위 speed 30 이 모든 작업 기본 속도."""
    assert {m['speed'] for m in _motions().values()} == {30}

