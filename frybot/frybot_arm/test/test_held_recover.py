"""[추가 2026-12-23] 들고 있는 것의 기록(held_state)과 물건을 떨어뜨리지 않는 복귀(RECOVER)."""
import json
import os
import types

import pytest

from frybot_arm import cook_arm_driver as drv
from frybot_arm.core import held_state, joint_motion
from frybot_arm.core.held_state import HeldState

POSES = os.path.join(os.path.dirname(__file__), '..', 'config', 'cook_arm_poses.yaml')


def test_survives_restart_and_merges(tmp_path):
    f = tmp_path / 'a' / 'held.json'
    h = HeldState(f)
    assert h.get() == {'holding': None, 'stage': '', 'task_id': '', 'data': {}}
    h.set(task_id='C1')
    h.set('plate', 'carry', slot=3, q=(1.0, 2.0))
    h.set(stage='placed')
    again = HeldState(f).get()
    assert again == h.get() == {'holding': 'plate', 'stage': 'placed', 'task_id': 'C1',
                                'data': {'slot': 3, 'q': [1.0, 2.0]}}
    h.set(holding=None)
    assert HeldState(f).get()['holding'] is None and h.get()['data']['slot'] == 3
    h.clear()
    assert HeldState(f).get() == {'holding': None, 'stage': '', 'task_id': '', 'data': {}}


@pytest.mark.parametrize('text', ['', '{', '[]', '{"holding": null}',
                                  '{"holding": "cup", "stage": "", "task_id": "", "data": {}}',
                                  '{"holding": [], "stage": "", "task_id": "", "data": {}}'])
def test_broken_file_is_unknown(tmp_path, text):
    f = tmp_path / 'held.json'
    f.write_text(text)
    assert HeldState(f).get()['holding'] == 'unknown'


def test_bad_values_keep_record(tmp_path):
    h = HeldState(tmp_path / 'held.json')
    h.set('turner')
    with pytest.raises(ValueError):
        h.set('cup')
    with pytest.raises(TypeError):
        h.set(x=object())
    assert h.get()['holding'] == 'turner' and h.get()['data'] == {}


def test_save_failure_is_unknown(tmp_path, monkeypatch):
    h = HeldState(tmp_path / 'held.json')
    monkeypatch.setattr(held_state.os, 'replace', lambda *_: (_ for _ in ()).throw(OSError('full')))
    with pytest.raises(OSError):
        h.set('plate')
    assert h.get()['holding'] == 'unknown'


def _runner(arm='cook_arm_a'):
    cfg = drv.load_arm_config(POSES, arm)
    return drv.JobRunner(drv.FakeBackend(cfg['base'], 0.05), cfg)


def _moved(runner):
    return [x for x in runner.b.log if x[0] in ('send_angles', 'stream', 'gripper')]


@pytest.mark.parametrize('holding', ['plate', 'turner', 'basket', 'unknown'])
def test_old_recover_refuses_when_holding(holding):
    """복귀 방법을 모르는 팔: 든 것이 있으면 그리퍼를 열지도 움직이지도 않음."""
    r = _runner()
    r.held.set(holding)
    assert r.run('RECOVER', '', 0.0, lambda: False).startswith('NEED_PERSON ')
    assert not _moved(r)


def test_old_recover_when_empty():
    r = _runner()
    assert r.run('RECOVER', '', 0.0, lambda: False) == 'OK'
    assert _moved(r)[0][:2] == ('gripper', 100)


class _Module:
    """turner → plate → base 순서의 복귀를 흉내 내는 팔 모듈."""

    def __init__(self, parts, **extra):
        self.parts, self.extra, self.done = list(parts), extra, []

    def recover_plan(self, state):
        return {'parts': [p for p in self.parts if p not in self.done], 'auto': True,
                'need_person': '', **self.extra}

    def recover(self, robot, part):
        self.done.append(part)
        q = list(robot.runner.cfg['base'])
        q[0] += 5 * len(self.done)

        def go(rb):
            rb.moveJ(q)
            rb.held.set(stage=part)
        return robot.run(go)


def _recover(r, m, part=None, canceled=lambda: False):
    return joint_motion.recover(r, 'cook_arm_a', m, part, canceled, lambda *_: None, 20)


def test_module_recover_all_in_order():
    r, m = _runner(), _Module(['turner', 'plate', 'base'])
    r.held.set('turner')
    assert _recover(r, m) == 'OK'
    assert m.done == ['turner', 'plate', 'base'] and r.held.get()['stage'] == 'base'
    assert all(x[2] == 20 for x in _moved(r))   # 팔 배수(1.7)를 곱하지 않음


def test_part_must_be_next():
    r, m = _runner(), _Module(['turner', 'plate', 'base'])
    assert _recover(r, m, 'base').startswith('BAD_PART')
    assert not _moved(r) and not m.done
    assert _recover(r, m, 'turner') == 'OK' and m.done == ['turner']


@pytest.mark.parametrize('part,done', [(None, ['base']), ('base', ['base']), ('plate', ['plate'])])
def test_skip_only_when_named(part, done):
    r, m = _runner(), _Module(['plate', 'base'], skip=['plate'])
    assert _recover(r, m, part) == 'OK' and m.done == done


def test_need_person_and_unknown_do_not_move():
    r, m = _runner(), _Module(['base'], need_person='바구니를 들고 있음')
    assert _recover(r, m) == 'NEED_PERSON 바구니를 들고 있음'
    r2, m2 = _runner(), _Module(['base'])
    r2.held.set('unknown')
    assert _recover(r2, m2).startswith('NEED_PERSON ')
    assert not _moved(r) and not _moved(r2) and not m.done and not m2.done


def test_unknown_help_from_module():
    state = {**HeldState().get(), 'holding': 'unknown'}
    m = _Module(['base'])
    plain = joint_motion.recover_plan(state, m)['need_person']
    m.UNKNOWN_HELP = ': 물건을 받치고 그리퍼를 연 뒤 RECOVER'
    plan = joint_motion.recover_plan(state, m)
    assert plan['need_person'] == plain + m.UNKNOWN_HELP and not plan['parts'] and not plan['auto']


def test_cancel_and_servo_error_stop_recover():
    r, m = _runner(), _Module(['base'])
    assert _recover(r, m, canceled=lambda: True) == 'CANCELED' and not _moved(r)
    r.b.error_code = 16
    assert _recover(r, m).startswith('COLLISION_PROTECTION') and not _moved(r)


def test_held_steps_run_after_previous_step():
    """이름 동작의 robot.held.set 은 읽을 때가 아니라 앞 단계가 끝난 뒤 저장됨."""
    r = _runner()
    q = list(r.cfg['base'])
    q[0] += 5

    def act(robot):
        robot.moveJ(q)
        robot.held.set('plate', 'lift')
    joint_motion.record(act, r.held)
    assert r.held.get()['holding'] is None
    r.b.send_angles = lambda *a, **k: (_ for _ in ()).throw(RuntimeError('serial'))
    with pytest.raises(RuntimeError):
        joint_motion.execute(r, 'cook_arm_a', 'x', lambda: False, lambda *_: None, 20, action=act)
    assert r.held.get()['holding'] is None


def test_segment_speeds():
    r = _runner()
    a, b = list(r.cfg['base']), list(r.cfg['base'])
    a[0], b[0] = 5, 10

    def act(robot):
        robot.moveJ(a)
        robot.moveJ(b)

    def go(xs):
        return joint_motion.execute(r, 'cook_arm_a', 'x', lambda: False, lambda *_: None,
                                    40, action=act, speeds=xs)
    assert go([0.8]).startswith('BAD_MOTION SPEEDS') and not _moved(r)
    assert go([0.8, 1.3]) == 'OK'
    assert [x[2] for x in _moved(r)] == [16, 52]   # 첫 이동은 SDK 20 기준


def test_at_rest():
    cfg = {'base': [0.0] * 6, 'tolerance_deg': 3.0}
    mod = types.SimpleNamespace(rest_poses=lambda: [[50.0] * 6])
    assert joint_motion.at_rest({'angles': [2.0] * 6}, cfg)
    assert joint_motion.at_rest({'angles': [51.0] * 6}, cfg, mod)
    assert not joint_motion.at_rest({'angles': [51.0] * 6}, cfg)
    assert not joint_motion.at_rest({}, cfg, mod)


def test_plan_json_defaults():
    plan = joint_motion.recover_plan(HeldState().get(), _Module(['base'], notice='밥 접시'))
    assert json.loads(json.dumps(plan)) == {
        'holding': None, 'stage': '', 'auto': True, 'parts': ['base'], 'need_person': '',
        'skip': [], 'notice': '밥 접시'}
