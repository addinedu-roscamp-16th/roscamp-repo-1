"""J6 경계와 Master 사전 검사. 실물, 시리얼, ROS 그래프 없이 실행한다."""
import math
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace

import pytest

from frybot_arm import tool_motion
from frybot_arm.arms.aa85 import aa85_motions
from frybot_arm.core import joint_motion
from frybot_arm.arm_motion import JOINTS
from frybot_arm.cook_arm_driver import FakeBackend, JobRunner, load_arm_config
from frybot_arm.master_controller import ArmMasterController, cell_j6_paths

CONFIG = Path(__file__).resolve().parents[1] / 'config'
A, B = 'cook_arm_a', 'cook_arm_b'


def angles(j6):
    return [0.] * 5 + [j6]


@pytest.mark.parametrize('start,target', [(10, -10), (-90, 90), (0, -180), (170, 179)])
def test_bounded(start, target):
    assert not joint_motion.j6_problem(start, target)


@pytest.mark.parametrize('start,target,shortest', [
    (-177.71, 170.94, '-11.35'), (134.47, -165.23, '+60.30'),
    (160, -180, '+20.00'), (-180, 180, '+0.00')])
def test_no_automatic_rewrite(start, target, shortest):
    why = joint_motion.j6_problem(start, target)
    assert why.startswith('J6_BOUNDARY') and f'shortest={shortest}' in why


@pytest.mark.parametrize('bad', [math.nan, math.inf, -181, None, True])
def test_invalid_feedback(bad):
    assert joint_motion.j6_problem(bad, 0).startswith('JOINT_LIMIT')


def test_dense_path():
    scan = joint_motion.j6_path_error
    assert scan(enumerate([-170, -90, -90, 0, 70, 170]), continuous=True)
    assert not scan(enumerate([-120, 0, -120, 0, -120]), continuous=True)


def legacy_steps():
    old = tool_motion.load_motion(CONFIG / 'motions/fried_chicken.json')
    return [(A, k, value) for _, k, value in old['steps']]


def test_chicken_both_segments_before_focus(monkeypatch):
    def old_chicken(robot):
        for _, k, v in legacy_steps():
            if k == 'pose':
                robot.moveJ(v)
            elif v == 100:
                robot.gripper_open()
            else:
                robot.gripper_close()
    monkeypatch.setitem(aa85_motions.JOBS, 'legacy_test', old_chicken)
    backend = FakeBackend(aa85_motions.POSE_1)
    runner = JobRunner(backend, load_arm_config(CONFIG / 'cook_arm_poses.yaml', A))
    why = joint_motion.execute(runner, A, 'legacy_test', lambda: False,
                               lambda *_: None, 20)
    assert 'step10->step11' in why and 'delta=+348.65' in why
    assert 'step12->step13' in why and 'delta=-299.70' in why
    assert not backend.log


def test_tool_and_recover_before_power():
    backend = FakeBackend(angles(-179))
    runner = JobRunner(backend, load_arm_config(CONFIG / 'cook_arm_poses.yaml', B))
    why = runner.step([dict(q=angles(170), label='pose:first')], 20, lambda: False)
    assert why.startswith('J6_BOUNDARY')
    assert runner.run('RECOVER', '', 0, lambda: False).startswith('J6_BOUNDARY')
    assert not backend.log


def test_stream_preflight_before_gripper():
    backend = FakeBackend(angles(0))
    runner = JobRunner(backend, load_arm_config(CONFIG / 'cook_arm_poses.yaml', A))
    segment = SimpleNamespace(angles=[angles(v) for v in [-170, -80, 0, 80, 170]])
    runner.cfg['jobs']['TEST'] = dict(steps=[], hold=False, traj=segment)
    assert runner.run('TEST', '', 0, lambda: False).startswith('J6_BOUNDARY')
    assert not backend.log


def old_rice():
    """[수정 2026-12-19] 옛 볶음밥 51단계(자세 단위, fried_rice_22_wok.json 보존본).

    설정의 COOK_FRIED_RICE 는 이름 동작 순서로 바뀌어 마스터 J6 검사를 하지 않음.
    옛 자세 단위 경로(치킨과 같은 경로)의 J6 검사 시험은 이 동작으로 유지한다.
    """
    with tempfile.TemporaryDirectory() as tmp:
        cfg = Path(tmp) / 'old_rice.yaml'
        cfg.write_text('speed: 30\njobs:\n  COOK_FRIED_RICE:\n    file: '
                       f'{CONFIG / "motions" / "fried_rice_22_wok.json"}\n'
                       '    arms: {robot1: cook_arm_a, robot2: cook_arm_b}\n', encoding='utf-8')
        return tool_motion.load_config(str(cfg))['COOK_FRIED_RICE']


def master(job):
    m = ArmMasterController.__new__(ArmMasterController)
    m._plan = {}
    m._motions = tool_motion.load_config(str(CONFIG / 'cell_motions.yaml'))
    if job == 'COOK_FRIED_RICE':     # [수정 2026-12-19] 옛 자세 단위 볶음밥으로 검사
        m._motions[job] = old_rice()
    m.stopping = threading.Event()
    m._j6_lock, m._j6, m._server_wait = threading.Lock(), {}, 0.1
    m.get_logger = lambda: SimpleNamespace(info=lambda _: None, warning=lambda _: None)
    m._fms = SimpleNamespace(reason=lambda: '')
    sent = []
    m._check_arms = lambda *_: ''  # 이 단위 시험은 J6와 단계 생성만 분리한다.
    m._run_phase = lambda *args: sent.append(args[2].name) or 'OK'
    gh = SimpleNamespace(request=SimpleNamespace(job=job), is_cancel_requested=False,
                         abort=lambda: None, succeed=lambda: None, canceled=lambda: None)
    return m, gh, sent


def test_master_blocks_chicken_without_any_phase():
    # [수정 2026-12-21] COOK_FRIED_CHICKEN 은 이름 동작 순서로 바뀜. 자세 단위 경로의
    # J6 검사는 대조용으로 남긴 FRIED_CHICKEN_1215_02_STEPS 로 유지
    job = 'FRIED_CHICKEN_1215_02_STEPS'
    m, gh, sent = master(job)
    m._motions[job]['steps'] = legacy_steps()
    result = m._execute_cell(gh)
    assert not result.success and not sent
    assert 'step10->step11' in result.reason and 'step12->step13' in result.reason
    assert 'arm=cook_arm_a' in result.reason


# [수정 2026-12-18] Master 도 이름 동작 단계를 허용 목록(tool_motion.STEP_MOTIONS)으로 다시 확인
@pytest.mark.parametrize('arm,name', [(B, 'MOTION_SERVO_RELEASE'), (A, 'MOTION_WOK_TOSS_SOLO_TWICE')])
def test_master_rejects_unlisted_motion_step(arm, name):
    m, gh, sent = master('COOK_FRIED_RICE')
    steps = m._motions['COOK_FRIED_RICE']['steps']
    i = next(i for i, s in enumerate(steps) if s[1] == 'motion')
    steps[i] = (arm, 'motion', name)
    result = m._execute_cell(gh)
    assert result.reason == 'BAD_PARAMS' and not sent


def test_master_checks_arms_separately():
    paths = cell_j6_paths(dict(steps=[(A, 'pose', angles(170)), (B, 'pose', angles(-170)),
                                      (A, 'gripper', 0), (A, 'pose', angles(-170))]))
    assert paths == {A: [('step1', 170), ('step4', -170)], B: [('step2', -170)]}


@pytest.mark.parametrize('left,expected,count', [
    (-179, 'J6_BOUNDARY', 0), (5.1, 'OK', 51)])  # [수정 2026-12-18] 볶음밥 + 웍질 51단계
def test_master_entry_before_first_gripper(left, expected, count):
    m, gh, sent = master('COOK_FRIED_RICE')

    def feedback():
        for arm, angle in [(A, 0), (B, left)]:
            m._observe_j6(arm, SimpleNamespace(name=JOINTS[::-1],
                                               position=[math.radians(angle)] + [0.] * 5))
        return ''
    m._fms.reason = feedback
    result = m._execute_cell(gh)
    assert result.reason.startswith(expected) and len(sent) == count


def test_master_missing_or_canceled():
    m, gh, sent = master('COOK_FRIED_RICE')
    m._server_wait = 0.0
    m._j6 = {A: (time.monotonic() - 5, 0), B: (time.monotonic() - 5, 0)}
    assert m._execute_cell(gh).reason == 'ARM_OFFLINE'
    gh.is_cancel_requested = True
    assert m._execute_cell(gh).reason == 'CANCELED'
    assert not sent


def test_full_degree_grid_and_fractional_near_wrap():
    for start in range(-180, 181):
        for end in range(-180, 181):
            why = joint_motion.j6_problem(start, end)
            assert bool(why) == (abs(end-start) > 180)
            if why:
                best = min([end-360, end+360], key=lambda v: abs(v-start))
                assert f'equivalent={best:+.2f}' in why
    assert 'equivalent=-189.06' in joint_motion.j6_problem(-169.71, 170.94)
    assert not joint_motion.j6_problem(-178.41, -168.41)


@pytest.mark.parametrize('j5', [-155.01, 160.01])
def test_sdk_j5_limits_before_motion(j5):
    with pytest.raises(ValueError, match='JOINT_LIMIT J5'):
        joint_motion.check_angles([0., 0., 0., 0., j5, 0.])


def test_ready_requires_explicit_reply():
    m, gh, _ = master('CELL_HOME')
    del m._check_arms
    gh.request.task_id = 'test'
    m._ready_sec = .1
    m._dispatch = lambda *args: ('', {arm: SimpleNamespace(reason='OK') for arm in [A, B]})
    assert m._check_arms(gh, m._motions['CELL_HOME']).startswith('STATE_UNCONFIRMED')
