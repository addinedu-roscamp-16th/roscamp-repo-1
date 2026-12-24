"""[신규 2026-12-23] aab4 멈춘 뒤 돌아가기(결정 7): 단계 기록, 자세 확인, 기운 웍 직행 금지.

가짜 팔(FakeBackend, 움직임 흉내)로 실제 JobRunner 재생과 joint_motion.recover 를 돌린다.
"""
import json
from pathlib import Path
from types import MethodType, SimpleNamespace

import numpy as np
import pytest

from frybot_arm import cook_arm_driver as driver
from frybot_arm.arms.aab4 import aab4_motions as m
from frybot_arm.core import joint_motion as jm
from frybot_arm.core.held_state import HeldState
from frybot_arm.kinematics.team_kinematics import ArmModel

CONFIG = Path(__file__).resolve().parents[1] / 'config'
B = 'cook_arm_b'
ARM = ArmModel(str(Path(m.__file__).resolve().parents[2] / 'kinematics' / 'flange_chain.urdf'))
POUR = {'points': [m.WOK_STANDBY, m.POSE_55, m.POSE_56], 'speeds': [26.0, 13.0]}


@pytest.fixture(autouse=True)
def _team_settings(monkeypatch, tmp_path):
    monkeypatch.setenv(m.WOK_DIR_ENV, str(tmp_path))
    monkeypatch.setattr(m, '_share', lambda rel: CONFIG.parent / rel)
    monkeypatch.setattr(Path, 'home', classmethod(lambda cls: tmp_path / 'home'))


def between(a, b, u):
    return [x + (y - x) * u for x, y in zip(a, b)]


def runner_at(start, tmp_path, stage='', **data):
    cfg = driver.load_arm_config(str(CONFIG / 'cook_arm_poses.yaml'), B)
    r = driver.JobRunner(driver.FakeBackend(start, .05, simulate_motion=True), cfg)
    r.trace, r.sent = [], []
    r.held = HeldState(tmp_path / 'held.json')
    if stage:
        r.held.set(stage=stage, **data)
    for name in ('stream_angles', 'send_angles'):
        def keep(q, *a, _fn=getattr(r.b, name), **kw):
            r.sent.append(list(q))
            r.stage_when_sent = r.held.get()['stage']
            return _fn(q, *a, **kw)
        setattr(r.b, name, keep)
    return r


def go(r, part='wok', canceled=lambda: False):
    return jm.recover(r, B, m, part, canceled, lambda *_: None, 20)


def tilt(q):
    a, b = (ARM.flange(list(v))[:3, 2] for v in (q, m.WOK_STANDBY))
    return np.degrees(np.arccos(np.clip(a @ b, -1, 1)))


def near(q, pose, tol=1.5):
    return np.abs(np.array(q) - pose).max() < tol


def check_lifted_first(r, start):
    """기운 웍은 5 cm 오르기 전에 기울기가 바뀌거나 옆으로 가지 않고, 웍 복귀 자세를 지난다."""
    f = [ARM.flange(q) for q in r.sent]
    o = ARM.flange(list(start))
    rise = np.array([(x[2, 3] - o[2, 3]) * 1000 for x in f])
    top = int(np.argmax(rise > 48))
    assert top > 0 and rise[:top].min() > -.5
    for x in f[:top]:
        assert np.hypot(*(x[:2, 3] - o[:2, 3])) * 1000 < 1
        assert np.degrees(np.arccos(np.clip(x[:3, 2] @ o[:3, 2], -1, 1))) < .5
    assert min(np.abs(np.array(q) - m.POSE_61).max() for q in r.sent) <= 5.5


def test_rest_poses_do_not_move(tmp_path):
    assert m.rest_poses() == [[float(v) for v in m.WOK_STANDBY]]
    assert m.recover_plan({'stage': '', 'angles': m.POSE_2})['parts'] == []
    at = m.recover_plan({'stage': 'toss', 'angles': m.WOK_STANDBY})
    assert at['parts'] == ['base'] and at['auto']
    r = runner_at(m.WOK_STANDBY, tmp_path, 'toss')
    assert m.recover(jm.RecoverRobot(r, B, lambda: False, lambda *_: None, 20), 'wok') == 'OK'
    assert not r.sent and r.held.get()['stage'] == ''


def test_stage_is_saved_before_moving_and_kept_after_stop(tmp_path):
    for name, start, stage in (('wok_toss_solo', m.WOK_STANDBY, 'toss'), ('wok_to_plate', m.WOK_STANDBY, 'pour'),
                               ('wok_return', m.POSE_56, 'return')):
        r = runner_at(start, tmp_path)
        r.held.clear()
        assert jm.execute(r, B, name, lambda: len(r.sent) > 10, lambda *_: None, 40) == 'CANCELED'
        assert r.stage_when_sent == stage
        assert HeldState(tmp_path / 'held.json').get()['stage'] == stage   # 다시 켜도 남음


def test_normal_pour_then_return_records(tmp_path):
    r = runner_at(m.WOK_STANDBY, tmp_path)
    assert jm.execute(r, B, 'wok_to_plate', lambda: False, lambda *_: None, 40) == 'OK'
    assert r.held.get()['stage'] == 'tilted'
    assert jm.execute(r, B, 'wok_return', lambda: False, lambda *_: None, 40) == 'OK'
    assert r.held.get()['stage'] == '' and near(r.read_angles(), m.WOK_STANDBY)


def test_unsaved_stage_does_not_move(tmp_path, monkeypatch):
    r = runner_at(m.WOK_STANDBY, tmp_path)

    def fail(*_, **__):
        raise OSError
    monkeypatch.setattr(r.held, 'set', fail)
    for name in ('wok_toss_solo', 'wok_to_plate'):
        assert jm.execute(r, B, name, lambda: False, lambda *_: None, 40).startswith('HELD_SAVE_FAILED')
    assert not r.sent


def test_stopped_toss_goes_slowly_to_standby(tmp_path):
    q = m.toss_segment().angles[37]
    assert max(abs(a - b) for a, b in zip(q, m.WOK_STANDBY)) > 3
    r = runner_at(q, tmp_path, 'toss')
    assert jm.recover_plan(jm.recover_state(r), m)['auto']
    assert go(r) == 'OK' and near(r.read_angles(), m.WOK_STANDBY) and r.held.get()['stage'] == ''


@pytest.mark.parametrize('u', [.15, .5, .85])
def test_before_tilting_goes_back_the_same_way(tmp_path, u):
    r = runner_at(between(m.WOK_STANDBY, m.POSE_55, u), tmp_path, 'pour', **POUR)
    assert jm.recover_plan(jm.recover_state(r), m)['auto']
    assert go(r) == 'OK' and near(r.read_angles(), m.WOK_STANDBY)
    came = m._line(m.WOK_STANDBY, m.POSE_55)
    assert max(min(m._off(q, p) for p in came) for q in r.sent) < 1


@pytest.mark.parametrize('u', [0., .1, .35, .7, 1.])
def test_tilted_lifts_five_cm_then_returns(tmp_path, u):
    start = between(m.POSE_55, m.POSE_56, u)
    r = runner_at(start, tmp_path, 'pour', **POUR)
    plan = jm.recover_plan(jm.recover_state(r), m)
    assert plan['parts'] == ['wok', 'base'] and not plan['auto']
    assert go(r) == 'OK' and near(r.read_angles(), m.WOK_STANDBY)
    check_lifted_first(r, start)


@pytest.mark.parametrize('stop', [10, 60, 110, 170])
def test_stopped_return_continues_forward(tmp_path, stop):
    r = runner_at(m.POSE_56, tmp_path, 'tilted', **POUR)
    assert go(r, canceled=lambda: len(r.sent) > stop) == 'CANCELED'
    assert r.held.get()['stage'] == 'return'
    assert go(r) == 'OK' and near(r.read_angles(), m.WOK_STANDBY)
    check_lifted_first(r, m.POSE_56)


@pytest.mark.parametrize('stage', ['', 'toss', 'pour', 'tilted', 'return', 'back', '모르는 단계'])
def test_mismatch_needs_person_and_does_not_move(tmp_path, stage):
    wrong = [q + 8.0 for q in m.POSE_56]
    r = runner_at(wrong, tmp_path, stage, **POUR)
    for part in ('wok', 'base', None):
        assert go(r, part).startswith('NEED_PERSON')
    assert not r.sent


def test_broken_record_needs_person(tmp_path):
    (tmp_path / 'held.json').write_text('{', encoding='utf-8')
    r = runner_at(m.POSE_56, tmp_path)
    assert go(r).startswith('NEED_PERSON') and not r.sent
    assert m.decide({'holding': 'unknown'}, m.POSE_56)[0] == 'person'
    for data in ({}, {'points': [], 'speeds': []}, {'points': [m.POSE_55, None], 'speeds': [1.]}):
        assert m.decide({'stage': 'pour', 'data': data}, m.POSE_56)[0] == 'person'


def test_tolerance_is_the_arm_setting(tmp_path):
    for off, ok in ((2.5, True), (4., False)):
        q = [m.POSE_56[0] - off, *m.POSE_56[1:]]
        kind, _ = m.decide({'stage': 'tilted', 'data': POUR}, q)
        assert (kind == 'lift') == ok
    assert driver.load_arm_config(str(CONFIG / 'cook_arm_poses.yaml'), B)['tolerance_deg'] == m.MATCH_TOL


def test_base_only_from_rest_pose(tmp_path):
    r = runner_at(m.WOK_STANDBY, tmp_path)
    assert go(r, 'base') == 'OK' and near(r.read_angles(), m.POSE_2)
    for u in (.2, .5, 1.):       # 기운 웍, 어떤 단계로 적혀 있어도 base 로는 가지 않음
        for stage in ('', 'toss', 'pour', 'tilted', 'return', 'back'):
            r = runner_at(between(m.POSE_55, m.POSE_56, u), tmp_path, stage, **POUR)
            robot = jm.RecoverRobot(r, B, lambda: False, lambda *_: None, 20)
            assert m.recover(robot, 'base') != 'OK' and not r.sent


def test_all_parts_end_at_base_through_standby(tmp_path):
    r = runner_at(m.POSE_56, tmp_path, 'tilted', **POUR)
    assert go(r, None) == 'OK' and near(r.read_angles(), m.POSE_2)
    check_lifted_first(r, m.POSE_56)
    assert min(m._off(q, m.WOK_STANDBY) for q in r.sent) < .1


def test_interrupted_base_move_is_level(tmp_path):
    r = runner_at(between(m.WOK_STANDBY, m.POSE_2, .5), tmp_path)
    assert go(r) == 'OK' and near(r.read_angles(), m.WOK_STANDBY)


def test_tilted_wok_refuses_direct_moves(tmp_path):
    r = runner_at(m.POSE_56, tmp_path, 'tilted', **POUR)
    for name in ('home', 'wok_ready', 'wok_standby', 'wok_to_plate'):
        assert m.guard(r, name, m.POSE_56).startswith('WOK_TILTED')
        assert m.guard(r, name, m.WOK_STANDBY) == ''
        assert jm.guard_for(B)(r, name, m.POSE_56).startswith('WOK_TILTED')   # 구동부가 부르는 길
    assert jm.execute(r, B, 'wok_to_plate', lambda: False, lambda *_: None, 40).startswith('WOK_TILTED')
    assert m.guard(r, 'wok_return', m.POSE_56) == '' and not r.sent


def zone():
    up = m.lift_segment(m.POSE_56, 50., 20.).angles
    return [between(m.POSE_55, m.POSE_56, .2), between(m.POSE_55, m.POSE_56, .6), m.POSE_56,
            up[len(up) // 2], up[-1], between(up[-1], m.POSE_61, .5)]


@pytest.mark.parametrize('record', ['none', 'broken', 'toss'])
def test_guard_blocks_tilted_pose_without_good_record(tmp_path, record):
    if record == 'broken':
        (tmp_path / 'held.json').write_text('{', encoding='utf-8')
    r = runner_at(m.POSE_56, tmp_path, 'toss' if record == 'toss' else '')
    for q in zone():
        for off in (0., 2.):
            for name in ('home', 'wok_standby', 'PLATE', 'TOOL_STEP', '아무 작업'):
                assert m.guard(r, name, [v + off for v in q]).startswith('WOK_TILTED')
        assert m.guard(r, 'wok_return', q) == '' == m.guard(r, 'MOTION_WOK_RETURN', q)
    for q in ([0.] * 6, m.POSE_2, m.WOK_STANDBY, m.POSE_55, m.POSE_61, m.toss_segment().angles[37],
              between(m.WOK_STANDBY, m.POSE_55, .5)):
        assert m.guard(r, 'home', q) == ''


def test_guard_blocks_even_with_bad_height_setting(tmp_path):
    (tmp_path / m.SETTINGS_NAME).write_text('lift_mm: {RECOVER: 200}\n', encoding='utf-8')
    assert m.guard(runner_at(m.POSE_56, tmp_path), 'home', m.POSE_56).startswith('WOK_TILTED')


@pytest.mark.parametrize('k', [1, 2, 3, 5])
def test_no_record_but_clearly_tilted_returns_on_request_only(tmp_path, k):
    start = zone()[k]
    r = runner_at(start, tmp_path)
    plan = jm.recover_plan(jm.recover_state(r), m)
    assert plan['parts'] == ['wok', 'base'] and not plan['auto']
    assert go(r) == 'OK' and near(r.read_angles(), m.WOK_STANDBY)
    if k < 3:
        check_lifted_first(r, start)


def test_moving_arm_is_not_judged(tmp_path):
    r = runner_at(m.WOK_STANDBY, tmp_path)
    r.b.is_moving = lambda: 1
    robot = jm.RecoverRobot(r, B, lambda: False, lambda *_: None, 20)
    assert m.recover(robot, 'wok') == 'ARM_MOVING' and not r.sent


def test_bad_settings_or_height_does_not_move(tmp_path):
    for text in ('lift_mm: {RECOVER: 200}', 'lift_mm: {RECOVER: 0}', 'paths: {RECOVER: [20, 90]}'):
        (tmp_path / m.SETTINGS_NAME).write_text(text + '\n', encoding='utf-8')
        r = runner_at(m.POSE_56, tmp_path, 'tilted', **POUR)
        assert go(r).startswith('NEED_PERSON') and not r.sent


def test_servo_error_refuses_to_move(tmp_path, monkeypatch):
    r = runner_at(m.POSE_56, tmp_path, 'tilted', **POUR)
    monkeypatch.setattr(r.b, 'get_error_information', lambda: 17)
    assert go(r).startswith('COLLISION_PROTECTION') and not r.sent


def test_lift_solves_for_every_tilt():
    for u in np.linspace(0, 1, 11):
        q = between(m.POSE_55, m.POSE_56, float(u))
        seg = m.lift_segment(q, m.lift_mm(m.RECOVER), m.path_speeds(m.RECOVER)[0])
        a, t = np.array(seg.angles), np.array(seg.times)
        v = np.abs(np.diff(a, axis=0)).max(1) / np.diff(t)
        assert v.max() <= m.path_speeds(m.RECOVER)[0] * 1.02
        assert abs((ARM.flange(a[-1])[2, 3] - ARM.flange(q)[2, 3]) * 1000 - 50) < .5
        m.path_segment([seg.angles[-1], m.POSE_61, m.WOK_STANDBY], m.path_speeds(m.RECOVER))


def test_zero_pose_without_record_needs_person_and_says_what_to_do(tmp_path):
    assert abs(m.base_tilt([0.] * 6) - 90) < 1 and 10.5 < m.level_limit() < 11.5
    for q in ([0.] * 6, [0, -10, 0, 0, 0, 0], [0, -20, -20, 0, 0, 0]):
        r = runner_at([float(v) for v in q], tmp_path)
        why = go(r, None)
        assert why.startswith('NEED_PERSON') and 'MOTION_HOME' in why and not r.sent
        assert m.guard(r, 'home', q) == ''          # 사람이 부르는 HOME 은 전과 같이 됨


@pytest.mark.parametrize('pose', [m.POSE_2, m.WOK_STANDBY])
def test_slumped_level_wok_goes_to_base_on_request_only(tmp_path, pose):
    start = [pose[0], pose[1] - 5, pose[2] + 4, pose[3] - 4, *pose[4:]]
    r = runner_at(start, tmp_path)
    plan = jm.recover_plan(jm.recover_state(r), m)
    assert plan['parts'] == ['base'] and not plan['auto'] and not plan['need_person']
    assert go(r, None) == 'OK' and near(r.read_angles(), m.POSE_2)
    assert max(m._tilts(r.sent)) <= m.level_limit()


def test_level_rule_is_only_for_missing_record(tmp_path):
    q = [m.POSE_2[0], m.POSE_2[1] - 5, m.POSE_2[2] + 4, m.POSE_2[3] - 4, *m.POSE_2[4:]]
    for state in ({'holding': 'unknown'}, {'stage': 'tilted', 'data': POUR}, {'stage': 'pour', 'data': POUR}):
        kind, why = m.decide(state, q)
        assert kind == 'person' and 'MOTION_WOK_RETURN' in why


def test_old_record_is_released_at_rest(tmp_path):
    for state in ({'stage': 'tilted'}, {'stage': 'pour'}, {'stage': '', 'holding': 'unknown'}):
        for pose in (m.POSE_2, m.WOK_STANDBY):
            assert m.release_at_rest({**state, 'angles': [v + 2 for v in pose]})
            assert not m.release_at_rest({**state, 'angles': [v + 4 for v in pose]})
        assert not m.release_at_rest({**state, 'angles': m.POSE_56}) and not m.release_at_rest(state)
    assert not m.release_at_rest({'stage': '', 'holding': None, 'angles': m.POSE_2})
    r = runner_at(m.POSE_2, tmp_path, 'tilted', **POUR)
    assert go(r, None) == 'OK' and not r.sent and r.held.get()['stage'] == ''
    assert jm.recover_plan(jm.recover_state(r), m)['parts'] == []


def driver_recover(r, part=None):
    """구동부의 RECOVER_PLAN 과 RECOVER 를 실제 aab4 모듈로 부른다(ROS 통신 없이)."""
    node = SimpleNamespace(runner=r, recover_module=m, arm_id=B, cfg=r.cfg, _motion_speed=lambda p: p['speed'])
    for name in ('_release_record', '_recover_plan_job', '_recover_job'):
        setattr(node, name, MethodType(getattr(driver.CookArmDriver, name), node))
    plan = json.loads(node._recover_plan_job(lambda: False).removeprefix('PLAN '))
    return plan, lambda: node._recover_job({'part': part} if part else {}, lambda: False, lambda *_: None)


@pytest.mark.parametrize('pose,parts', [(m.POSE_2, []), (m.WOK_STANDBY, ['base'])])
@pytest.mark.parametrize('broken', [True, False])
def test_driver_releases_old_or_broken_record_at_rest(tmp_path, pose, parts, broken):
    if broken:
        (tmp_path / 'held.json').write_text('{', encoding='utf-8')
    r = runner_at(pose, tmp_path, '' if broken else 'tilted', **POUR)
    plan, run = driver_recover(r)
    assert plan['parts'] == parts and plan['at_rest'] and not plan['need_person'] and not r.sent
    assert HeldState(tmp_path / 'held.json').get()['holding'] is None and r.held.get()['stage'] == ''
    assert run() == 'OK' and near(r.read_angles(), m.POSE_2)


def test_driver_keeps_broken_record_when_tilted(tmp_path):
    (tmp_path / 'held.json').write_text('{', encoding='utf-8')
    r = runner_at(m.POSE_56, tmp_path)
    plan, run = driver_recover(r)
    assert plan['need_person'] and not plan['at_rest'] and r.held.get()['holding'] == 'unknown'
    assert run().startswith('NEED_PERSON') and not r.sent
