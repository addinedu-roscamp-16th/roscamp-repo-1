"""[신규 2026-12-22] aab4 붓기·복귀: 가운데 자세를 멈추지 않고 지나감, 구간별 속도.

가짜 팔(FakeBackend, 움직임 흉내)로 실제 JobRunner 재생 경로를 돌린다.
"""
from pathlib import Path

import numpy as np
import pytest

from frybot_arm import cook_arm_driver as driver
from frybot_arm.arms.aa85 import aa85_smooth
from frybot_arm.arms.aab4 import aab4_motions as m
from frybot_arm.core import joint_motion as jm

CONFIG = Path(__file__).resolve().parents[1] / 'config'
B = 'cook_arm_b'
POUR, BACK = 'MOTION_WOK_TO_PLATE', 'MOTION_WOK_RETURN'


@pytest.fixture(autouse=True)
def _team_settings(monkeypatch, tmp_path):
    monkeypatch.setenv(m.WOK_DIR_ENV, str(tmp_path))
    monkeypatch.setattr(m, '_share', lambda rel: CONFIG.parent / rel)
    monkeypatch.setattr(Path, 'home', classmethod(lambda cls: tmp_path / 'home'))


def speeds_of(seg):
    a, t = np.array(seg.angles), np.array(seg.times)
    return np.abs(np.diff(a, axis=0)).max(1) / np.diff(t), a, t


@pytest.mark.parametrize('name,pts', [
    (POUR, [m.WOK_STANDBY, m.POSE_55, m.POSE_56]), (BACK, [m.POSE_56, m.POSE_61, m.WOK_STANDBY])])
def test_passes_middle_pose_without_stopping(name, pts):
    want = m.path_speeds(name)
    v, a, t = speeds_of(m.path_segment(pts, want))
    off = np.abs(a - np.array(pts[1])).max(1)
    k = int(off.argmin())
    assert off[k] <= aa85_smooth.BLEND_DEG and .2 * t[-1] < t[k] < .8 * t[-1]
    assert v[k - 1:k + 1].min() > .5 * min(want)             # 서지 않음
    assert np.abs(a[0] - pts[0]).max() < .01 and np.abs(a[-1] - pts[-1]).max() < .01
    assert v.max() <= max(want) + 1 and v[t[1:] > t[k] + 1.].max() <= want[1] + 1


def test_pour_tilt_is_half_of_measured_speed():
    assert m.path_speeds(POUR) == [39.0, 13.0]


def test_robot_settings_file_can_override_or_omit(tmp_path):
    f = tmp_path / m.SETTINGS_NAME
    f.write_text('motions: {}\n', encoding='utf-8')          # 로봇의 예전 파일: paths 없음
    assert m.path_speeds(POUR) == [39.0, 13.0]
    f.write_text(f'paths: {{{POUR}: [20, 8]}}\n', encoding='utf-8')
    assert m.path_speeds(POUR) == [20.0, 8.0]
    f.write_text('paths: [26, 13]\n', encoding='utf-8')
    with pytest.raises(ValueError):
        m.path_speeds(POUR)
    for bad in ('null', '[20]', '[20, 0]', '[20, 90]', '[20, true]', '13'):
        f.write_text(f'paths: {{{POUR}: {bad}}}\n', encoding='utf-8')
        with pytest.raises(ValueError):
            m.path_speeds(POUR)


def runner_at(start):
    cfg = driver.load_arm_config(str(CONFIG / 'cook_arm_poses.yaml'), B)
    r = driver.JobRunner(driver.FakeBackend(start, .05, simulate_motion=True), cfg)
    r.trace, r.sent = [], []
    stream = r.b.stream_angles

    def keep(q, speed):
        r.sent.append(list(q))
        return stream(q, speed)
    r.b.stream_angles = keep
    return r


@pytest.mark.parametrize('name,start,end', [
    ('wok_to_plate', m.WOK_STANDBY, m.POSE_56), ('wok_return', m.POSE_56, m.WOK_STANDBY)])
def test_real_player_reaches_end(name, start, end):
    r = runner_at(start)
    said = []
    assert jm.execute(r, B, name, lambda: False, lambda s, p: said.append(s), 40) == 'OK'
    assert np.abs(np.array(r.read_angles()) - end).max() < 1.5
    assert said[0] == 'check' and len(r.sent) > 100


def test_cancel_stops_and_bad_settings_do_not_move(tmp_path):
    r = runner_at(m.WOK_STANDBY)
    assert jm.execute(r, B, 'wok_to_plate', lambda: len(r.sent) > 20, lambda *_: None, 40) == 'CANCELED'
    assert len(r.sent) < 25
    (tmp_path / m.SETTINGS_NAME).write_text(f'paths: {{{POUR}: [20, 90]}}\n', encoding='utf-8')
    r = runner_at(m.WOK_STANDBY)
    assert jm.execute(r, B, 'wok_to_plate', lambda: False, lambda *_: None, 40).startswith('BAD_WOK_SETTINGS')
    assert not r.sent


def test_blend_default_is_unchanged_and_speeds_checked():
    pts = [m.WOK_STANDBY, m.POSE_55, m.POSE_56]
    assert aa85_smooth.blend(pts) == aa85_smooth.blend(pts, speeds=[aa85_smooth.VPEAK] * 2)
    with pytest.raises(ValueError):
        aa85_smooth.blend(pts, speeds=[10.0])


def test_j6_total_turn_is_checked_before_moving():
    start = m.POSE_56[:5] + [-179.0]
    r = runner_at(start)
    assert 'J6_BOUNDARY' in jm.execute(r, B, 'wok_return', lambda: False, lambda *_: None, 40)
    assert not r.sent


@pytest.mark.parametrize('name,start', [('wok_to_plate', m.WOK_STANDBY), ('wok_return', m.POSE_56)])
def test_expected_start_is_kept(name, start):
    r = runner_at([start[0] + 1.0] + start[1:])
    assert jm.execute(r, B, name, lambda: False, lambda *_: None, 40, start) == 'START_CHANGED'
    assert not r.sent


def test_lower_request_speed_slows_path(monkeypatch):
    took = {}
    monkeypatch.setattr(m, '_stream', lambda r, c, f, seg: took.setdefault(len(took), seg.duration) and 'OK')
    for speed in (40, 20, 80):
        assert jm.execute(runner_at(m.POSE_56), B, 'wok_return', lambda: False, lambda *_: None, speed) == 'OK'
    assert took[1] > 1.6 * took[0] and took[2] == took[0]


def test_failure_reports_unverified_stop(monkeypatch):
    r = runner_at(m.POSE_56)

    def fail(*_):
        monkeypatch.setattr(r, 'read_angles', lambda: None)
        return 'COLLISION_PROTECTION'
    monkeypatch.setattr(r, '_play', fail)
    why = jm.execute(r, B, 'wok_return', lambda: False, lambda *_: None, 40)
    assert why.startswith('COLLISION_PROTECTION') and 'STOP_UNVERIFIED' in why


# [추가 2026-12-23] 사용자: 웍 복귀가 그릇을 침 → 기운 웍은 먼저 수직으로 들어 올림(지금 자세에서 계산)
@pytest.mark.parametrize('off', [0.0, 1.5])
def test_return_lifts_straight_up_before_untilting(off):
    from frybot_arm.kinematics.team_kinematics import ArmModel
    arm = ArmModel(str(Path(m.__file__).resolve().parents[2] / 'kinematics' / 'flange_chain.urdf'))
    start = [q + off for q in m.POSE_56]
    up = m.lift_pose(start, m.WOK_STANDBY, m.lift_mm(BACK))
    assert len(up) == 1
    seg = m.path_segment([start, *up, m.POSE_61, m.WOK_STANDBY], [20., 20., 40.])
    f = [np.array(arm.flange(q)) for q in seg.angles]
    rise = np.array([(x[2, 3] - f[0][2, 3]) * 1000 for x in f])
    tilt = np.array([np.degrees(np.arccos(np.clip(x[:3, 2] @ f[0][:3, 2], -1, 1))) for x in f])
    side = np.array([np.hypot(*(x[:2, 3] - f[0][:2, 3])) * 1000 for x in f])
    k = int(np.argmax(rise > 40))
    assert k > 0 and tilt[:k].max() < 4 and side[:k].max() < 6 and rise[:k].min() > -1


def test_no_lift_when_wok_is_level_and_bad_height_does_not_move(tmp_path):
    assert m.lift_pose(m.WOK_STANDBY, m.WOK_STANDBY, 50.) == []
    (tmp_path / m.SETTINGS_NAME).write_text(f'lift_mm: {{{BACK}: 200}}\n', encoding='utf-8')
    r = runner_at(m.POSE_56)
    assert jm.execute(r, B, 'wok_return', lambda: False, lambda *_: None, 40).startswith('BAD_WOK_SETTINGS')
    assert not r.sent


# [추가 2026-12-24] 사용자: 붓기가 중간에 멈춤 → 접시로 가는 움직임과 기울이기를 겹쳐 한 동작으로
def test_pour_overlaps_tilt_without_new_time_or_speed():
    pts, want = [m.WOK_STANDBY, m.POSE_55, m.POSE_56], m.path_speeds(POUR)
    old, new = m.path_segment(pts, want), m.path_segment(pts, want, overlap=True)
    (v0, a0, t0), (v1, a1, t1) = speeds_of(old), speeds_of(new)
    assert abs(t1[-1] - t0[-1]) < .05 and v1.max() <= max(want) + 1
    k = int(np.abs(a1 - np.array(pts[1])).max(1).argmin())
    assert np.abs(a1[k] - pts[1]).max() <= aa85_smooth.BLEND_DEG
    middle = (t1[1:] > .8) & (t1[1:] < t1[-1] - .8)
    assert v1[middle].min() > want[1] - 1                    # 한 번도 서지 않음
    assert abs(np.median(v1[t1[1:] > t1[-1] - 1.8][:10]) - want[1]) < .5   # 기울이는 속도 그대로

    def brake(v, t):
        return np.abs(np.diff(v) / np.diff(t)[1:])[(t[1:-1] > 1.9) & (t[1:-1] < 5)].max()
    assert brake(v1, t1) < .75 * brake(v0, t0)
    assert np.abs(a1[0] - pts[0]).max() < .01 and np.abs(a1[-1] - pts[-1]).max() < .01


def test_pour_uses_overlap_and_return_does_not(monkeypatch):
    seen = {}
    monkeypatch.setattr(m, '_stream', lambda r, c, f, seg: seen.setdefault(len(seen), seg) and 'OK')
    for name, start in (('wok_to_plate', m.WOK_STANDBY), ('wok_return', m.POSE_56)):
        assert jm.execute(runner_at(start), B, name, lambda: False, lambda *_: None, 40) == 'OK'
    assert seen[0].angles == m.path_segment([m.WOK_STANDBY, m.POSE_55, m.POSE_56], m.path_speeds(POUR), True).angles
    assert speeds_of(seen[1])[0].max() <= 21                 # 복귀 끝 구간도 20도/초
    assert m.path_speeds(BACK) == [20.0, 20.0] and m.lift_mm(BACK) == 50


def test_stopped_on_overlapped_corner_is_still_on_path():
    pts, want = [m.WOK_STANDBY, m.POSE_55, m.POSE_56], m.path_speeds(POUR)
    state = {'stage': 'pour', 'data': {'points': pts, 'speeds': want}}
    for q in m.path_segment(pts, want, True).angles:
        assert m.decide(state, [v + 1.9 for v in q])[0] in ('back', 'lift', 'rest')
