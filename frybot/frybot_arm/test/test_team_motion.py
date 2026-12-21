"""팀 동작 JSON 적용 시험: 구간 자르기·이음매, 궤적 재생, 한 팔 궤적 계획.

[수정 2026-12-04] 신규: 팀 조리 동작 JSON 적용(작업 지시 2026-12-04).
실물·ROS 액션 없이 JobRunner 와 가짜 백엔드(FakeBackend)로 돈다.
[수정 2026-12-11] 작업 지시 48 E(T-115): 예전 5단계 볶음밥(팀 동작 9번의
웍질·젓기, 셀 구간 계획, 젓기 시간표 TimelineRun)을 지워, 9번·8번 파일로
보던 시험을 치킨담기2·짧은 시험 궤적으로 바꾸고 셀 계획·웍질·시간표 시험
(test_gripper_events_in_segment, test_cell_plan_phases_and_holds,
test_wok_toss_alternates_and_continues, test_cell_stir_assist_timeline_*,
test_timeline_*)을 지움.
"""
import json
import os
import sys
import threading

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm import team_motion  # noqa: E402
from frybot_arm.cell_motion import MotionChoreographer  # noqa: E402
from frybot_arm.cook_arm_driver import FakeBackend  # noqa: E402
from frybot_arm.cook_arm_driver import JobRunner  # noqa: E402
from frybot_arm.cook_arm_driver import find_spec  # noqa: E402
from frybot_arm.cook_arm_driver import load_arm_config  # noqa: E402

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
POSES = os.path.join(CONFIG, 'cook_arm_poses.yaml')
CHICKEN = os.path.join(CONFIG, 'motions', 'chicken_plate_2.json')
WOK, HELP = 'cook_arm_b', 'cook_arm_a'


def _diff(p, q) -> float:
    return max(abs(a - b) for a, b in zip(p, q, strict=True))


def _seg(arm, job):
    return load_arm_config(POSES, arm)['jobs'][job]['traj']


def test_segments_follow_original():
    """구간의 관절값이 원본 궤적의 같은 시각 값과 같다(치킨담기2)."""
    b = team_motion.load_tracks(CHICKEN)['jetcobot_aab4']
    seg = _seg(WOK, 'PLATE/SEASONED')        # [[0.0, 17.1]]
    for t, q in zip(seg.times, seg.angles, strict=True):
        assert _diff(q, team_motion.angle_at(b.times, b.angles, t)) < 1e-6
    assert seg.duration == pytest.approx(17.1)


def test_chicken_starts_and_ends_at_base():
    """치킨담기2 는 웍 팔 준비 자세(base)에서 시작해 거기서 끝남."""
    b = load_arm_config(POSES, WOK)
    ch = b['jobs']['PLATE/SEASONED']['traj']
    assert _diff(ch.angles[0], b['base']) < 0.1
    assert _diff(ch.angles[-1], b['base']) < 0.1


def test_bad_join_rejected(tmp_path):
    """움직이는 중에 자르면 이음매가 맞지 않아 거부, 궤적 밖도 거부."""
    _short_motion(tmp_path)
    t = team_motion.load_tracks(str(tmp_path / 'm.json'))['r1']
    with pytest.raises(ValueError):
        team_motion.cut(t, [[0.0, 0.2], [0.4, 0.6]])  # 10도 어긋남
    ch = team_motion.load_tracks(CHICKEN)['jetcobot_aab4']
    with pytest.raises(ValueError):
        team_motion.cut(ch, [[10.0, 20.0]])     # 궤적(17.1 s) 밖


def test_menu_lookup_order():
    """작업@구간/메뉴 → 작업/메뉴 → 작업@구간 → 작업."""
    jobs = {'P': 1, 'P@x': 2, 'P/m': 3, 'P@x/m': 4}
    assert find_spec(jobs, 'P', 'x', 'm') == 4
    assert find_spec(jobs, 'P', 'y', 'm') == 3
    assert find_spec(jobs, 'P', 'x', 'n') == 2
    assert find_spec(jobs, 'P', '', '') == 1
    assert find_spec(jobs, 'Q', 'x', 'm') is None
    b = load_arm_config(POSES, WOK)['jobs']
    assert find_spec(b, 'PLATE', '', 'SEASONED')['traj'] is not None
    assert find_spec(b, 'PLATE', '', 'FRIED_RICE') is None   # NO_POSE


def _short_motion(tmp_path, grips=()):
    """0.6 s 궤적(J1 0 → 30도) 시험 파일과 자세 파일."""
    pts = [{'positions': [0.0] * 6,
            'time_from_start': {'sec': 0, 'nanosec': 0}}]
    for i in range(1, 13):
        t = i * 0.05
        pts.append({'positions': [0.5236 * i / 12] + [0.0] * 5,
                    'time_from_start': {'sec': int(t),
                                        'nanosec': int(round(t % 1 * 1e9))}})
    data = {'robot': 'r1', 'points': pts, 'gripper': list(grips),
            'play_hint': {'speed': 50, 'lead': 0.12, 'hz': 30}}
    (tmp_path / 'm.json').write_text(json.dumps(data), encoding='utf-8')
    (tmp_path / 'p.yaml').write_text(
        'motions: {m: m.json}\n'
        'arms:\n  x:\n    gripper: true\n    motion_robot: r1\n'
        '    base: [0, 0, 0, 0, 0, 0]\n'
        '    jobs:\n      GO: {motion: m, windows: [[0.0, 0.6]]}\n'
        '      LONG: {motion: m, windows: [[0.0, 0.6]], hz: 10}\n',
        encoding='utf-8')
    cfg = load_arm_config(str(tmp_path / 'p.yaml'), 'x')
    fake = FakeBackend(cfg['base'], 0.02)
    return JobRunner(fake, cfg), fake


def test_trajectory_play_streams_lead_targets(tmp_path):
    """궤적 재생: fresh mode 1, 약 30 Hz 로 0.12 s 앞 자세, 그리퍼는 그 시각."""
    r, fake = _short_motion(tmp_path, grips=[[0.0, 100], [0.3, 0]])
    fb = []
    assert r.run('GO', '', 0.0, lambda: False,
                 lambda n, p: fb.append((n, p))) == 'OK'
    kinds = [c[0] for c in fake.log]
    assert ('fresh_mode', 1) in fake.log
    assert fake.log[kinds.index('fresh_mode', kinds.index('fresh_mode') + 1)
                    ] == ('fresh_mode', 0)           # 원래 값으로 되돌림
    stream = [c for c in fake.log if c[0] == 'stream']
    assert 12 <= len(stream) <= 26                   # 0.6 s × 30 Hz ≈ 19
    assert all(c[2] == 50 for c in stream)
    # 첫 명령은 0.12 s 앞 자세(J1 = 30 × 0.12 / 0.6 = 6도)
    assert stream[0][1][0] == pytest.approx(6.0, abs=1.5)
    assert stream[-1][1][0] == pytest.approx(30.0, abs=0.01)
    grips = [c for c in fake.log if c[0] == 'gripper']
    assert [g[1] for g in grips] == [100, 0]
    # 닫기(0.3 s)는 스트림 중간에 나감
    i_close = fake.log.index(grips[1])
    i_streams = [i for i, c in enumerate(fake.log) if c[0] == 'stream']
    assert i_streams[0] < i_close < i_streams[-1]
    assert fb[-1] == ('traj', 1.0)


def test_trajectory_moves_to_start_first(tmp_path):
    """시작 자세가 멀면 천천히(속도 20) 가서 닿은 뒤 재생."""
    r, fake = _short_motion(tmp_path)
    fake._from = fake._to = [20.0, 0, 0, 0, 0, 0]
    assert r.run('GO', '', 0.0, lambda: False) == 'OK'
    first = fake.log[1] if fake.log[0][0] == 'power_on' else fake.log[0]
    assert first == ('send_angles', [0.0] * 6, 20)


def test_trajectory_cancel_stops(tmp_path):
    """궤적 재생 중 취소: 그 자리에 세우고 CANCELED, fresh mode 되돌림."""
    r, fake = _short_motion(tmp_path)
    flag = threading.Event()
    threading.Timer(0.25, flag.set).start()
    assert r.run('GO', '', 0.0, flag.is_set) == 'CANCELED'
    kinds = [c[0] for c in fake.log]
    assert 'stop' in kinds
    assert kinds[-1] == 'fresh_mode' and fake.log[-1] == ('fresh_mode', 0)
    stop_at = kinds.index('stop')
    assert 'stream' not in kinds[stop_at:]
    assert fake.get_angles()[0] < 29.0               # 끝까지 가지 않음


def test_steps_format_still_works(tmp_path):
    """같은 파일 안 자세 목록(steps) 작업은 예전처럼 send_angles."""
    r, fake = _short_motion(tmp_path)
    r.cfg['jobs']['OLD'] = {'steps': [('pose', [5.0] + [0.0] * 5)],
                            'repeat': False, 'hold': False, 'traj': None}
    assert r.run('OLD', '', 0.0, lambda: False) == 'OK'
    assert [c for c in fake.log if c[0] == 'stream'] == []
    assert ('send_angles', [5.0] + [0.0] * 5, 40) in fake.log


def test_single_chicken_by_menu():
    """한 팔 작업: 웍 팔 PLATE 는 메뉴 SEASONED 일 때만 치킨담기2."""
    mc = MotionChoreographer(POSES, [WOK, HELP])
    ph = mc.single(WOK, 'PLATE', 'SEASONED')
    assert ph is not None and ph.subjobs[WOK].duration == pytest.approx(
        0.3 + 17.1)
    assert mc.single(WOK, 'PLATE', 'FRIED_RICE') is None
    assert mc.single(HELP, 'PLACE_HANDOFF', '') is None   # 자세 목록 작업
    mc.commit([ph])
    assert _diff(mc.q[WOK], ph.subjobs[WOK].keyframes[-1].q) < 1e-9


def test_removed_five_step_jobs_are_no_pose():
    """5단계 볶음밥 작업 값은 자세 파일에 없음(구동부는 NO_POSE)."""
    b = load_arm_config(POSES, WOK)['jobs']
    a = load_arm_config(POSES, HELP)['jobs']
    for jobs, job in ((b, 'STIR_FRY'), (b, 'WOK_HOLD'), (b, 'POUR'),
                      (a, 'STIR_ASSIST'), (a, 'FETCH_BOWL')):
        assert find_spec(jobs, job, 'stir', '') is None


def test_motion_files_within_limits():
    """동작 파일의 모든 점이 pymycobot 명령 한계 안(읽을 때 검사와 같음)."""
    from frybot_arm.cook_arm_driver import LIMITS_DEG
    for tr in team_motion.load_tracks(CHICKEN).values():
        for q in tr.angles:
            for v, (lo, hi) in zip(q, LIMITS_DEG, strict=True):
                assert lo <= v <= hi


def test_stream_fault_stops_and_restores_mode(tmp_path):
    runner, fake = _short_motion(tmp_path)
    before = fake.get_fresh_mode()
    stream = fake.stream_angles

    def fault(q, speed):
        stream(q, speed)
        fake.error_code = 19

    fake.stream_angles = fault
    assert runner.run('GO', '', 0., lambda: False).startswith('COLLISION_PROTECTION')
    assert ('stop',) in fake.log
    assert fake.error_code == 19 and fake.get_fresh_mode() == before
