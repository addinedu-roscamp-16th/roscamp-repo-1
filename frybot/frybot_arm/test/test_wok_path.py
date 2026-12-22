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
    assert m.path_speeds(POUR) == [26.0, 13.0]


def test_robot_settings_file_can_override_or_omit(tmp_path):
    f = tmp_path / m.SETTINGS_NAME
    f.write_text('motions: {}\n', encoding='utf-8')          # 로봇의 예전 파일: paths 없음
    assert m.path_speeds(POUR) == [26.0, 13.0]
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
