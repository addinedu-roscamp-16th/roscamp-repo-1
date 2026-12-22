"""복귀·볶음밥 실물 코드 경로를 검사한다. ROS 그래프와 시리얼 포트를 열지 않는다."""
from concurrent.futures import Future
import json
from pathlib import Path
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from rclpy.action import GoalResponse
from rclpy.serialization import deserialize_message, serialize_message

from frybot_arm import cook_arm_driver as driver, master_controller, tool_motion
from frybot_arm.core import joint_motion as jm
from frybot_interfaces.action import ArmJob
from frybot_interfaces.msg import ArmStatus


CONFIG = Path(__file__).resolve().parents[1] / 'config'
A, B = 'cook_arm_a', 'cook_arm_b'
START = {A: [86.66, 20.56, -51.32, 28.12, 2.54, 6.41],
         B: [-74., -33.75, -107.84, 49.74, -0.87, 5.8]}


class Clock:
    t = 10.

    def monotonic(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds


@pytest.fixture
def clock(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(driver, 'time', clock)
    monkeypatch.setattr(master_controller, 'time', clock)
    monkeypatch.setattr(driver, 'rclpy', SimpleNamespace(ok=lambda: True))
    return clock


def arm(arm_id=A):
    # 생성자에서 포트를 여는 부분만 생략한다. get_angles 응답 변환은 실제 코드.
    b = driver.MyCobotBackend.__new__(driver.MyCobotBackend)
    mc = b.mc = Mock()
    mc.get_angles.return_value = START[arm_id].copy()
    mc.get_error_information.return_value = mc.is_free_mode.return_value = mc.is_moving.return_value = 0
    mc.get_servo_status.return_value = [0] * 6
    mc.is_all_servo_enable.return_value = mc.is_power_on.return_value = 1
    mc.set_gripper_value.return_value = mc.get_gripper_value.return_value = 100
    mc.is_gripper_moving.return_value = 0
    mc.stop.return_value = -1

    def send(q, speed, _async):
        assert _async is True
        mc.get_angles.return_value = list(q)

    mc.send_angles.side_effect = send
    cfg = driver.load_arm_config(str(CONFIG/'cook_arm_poses.yaml'), arm_id)
    runner = driver.JobRunner(b, cfg)
    runner.trace = []
    return runner, mc


def recover(runner, stop=lambda: False):
    return runner.run('RECOVER', '', 0., stop)


@pytest.mark.parametrize('where', ['entry', 'before_send', 'moving'])
def test_one_missing_sample(clock, where):
    runner, mc = arm()
    mc.set_gripper_value.return_value = -1
    missed = False

    def angles():
        nonlocal missed
        phase = ('moving' if mc.send_angles.called else
                 'before_send' if mc.is_gripper_moving.call_count == 2 else 'entry')
        if phase == where and not missed:
            missed = True
            return -1
        return mc.get_angles.return_value

    mc.get_angles.side_effect = angles
    assert recover(runner) == 'OK'
    assert missed
    mc.set_gripper_value.assert_called_once_with(100, 40)
    mc.send_angles.assert_called_once_with([0.] * 6, 20, _async=True)
    mc.stop.assert_not_called()
    row, = [s for s in runner.trace if s.get('recovered_reads')]
    assert row['angle_failures'][0]['sdk'] == -1
    assert row['angle_failures'][0]['phase'] in (where, 'recover')
    assert runner.trace[-2]['confirmed_by'] == 'readback'


@pytest.mark.parametrize('kind,want', [
    # [수정 2026-12-21] 'late'(기한을 넘겼지만 맞는 각도)는 이제 받아들임 → test_late_after_write_is_ok
    ('lost', 'ARM_OFFLINE'), ('broken', 'STATE_UNCONFIRMED'),
    ('throw', 'ARM_OFFLINE'), ('cancel', 'CANCELED'), ('fault', 'COLLISION_PROTECTION'),
    ('invalid', 'STATE_UNCONFIRMED'), ('limit', 'JOINT_LIMIT')])
def test_loss_after_write_never_repeats(clock, kind, want):
    runner, mc = arm()
    samples = []

    def angles():
        if not mc.send_angles.called:
            return START[A]
        samples.append(clock.t)
        if kind == 'late':
            clock.sleep(driver.ANGLE_READ_SEC + .01)
            return [0.] * 6
        if kind == 'throw':
            raise OSError()
        if kind == 'fault':
            mc.get_error_information.return_value = 19
        if kind == 'limit':
            return [200.] * 6
        if kind == 'broken':
            return [True] * 6
        if kind == 'invalid':
            return [1, 2]
        return None

    mc.get_angles.side_effect = angles
    assert recover(runner, lambda: kind == 'cancel' and bool(samples)).startswith(want)
    assert len(samples) == (2 if kind == 'lost' else 1)
    mc.stop.assert_called_once()
    mc.send_angles.assert_called_once()
    mc.clear_error_information.assert_not_called()
    row = runner.trace[-1]
    assert row['stops'][0]['sdk'] == -1
    assert row['last_angles_deg'] == START[A]
    if kind == 'lost':
        assert [x['attempt'] for x in row['angle_failures']] == [1, 2]


def test_late_after_write_is_ok(clock):
    """[수정 2026-12-21] 이동 뒤 조회가 기한(ANGLE_READ_SEC)을 넘겼어도 맞는 각도면 받아들임(늦은 읽기 기록).

    전에는 ARM_OFFLINE. aa85·aab4 실물: SDK 가 0.5 s 기다렸다 다시 보내 맞는 각도를 줌(read_latency_*.md).
    """
    runner, mc = arm()

    def angles():
        if not mc.send_angles.called:
            return START[A]
        clock.sleep(driver.ANGLE_READ_SEC + .01)
        return [0.] * 6

    mc.get_angles.side_effect = angles
    assert recover(runner) == 'OK'
    assert any(r.get('late_reads') for r in runner.trace)
    mc.send_angles.assert_called_once()
    mc.stop.assert_not_called()


def test_recovery_budget_expires_during_retry(clock):
    """[수정 2026-12-21] 첫 조회 무응답(0.26 s) 뒤 재조회가 기한을 넘겨 맞는 각도를 주면 늦은 읽기로 받음.
    전에는 ARM_OFFLINE(조회 기한이 재조회까지 포함). 무응답 2번은 그대로 ARM_OFFLINE(test_loss_after_write 'lost')."""
    runner, mc = arm(B)
    calls = []

    def angles():
        if not mc.send_angles.called:
            return START[B]
        calls.append(clock.t)
        clock.sleep(.26)
        return None if len(calls) == 1 else runner.cfg['base']

    mc.get_angles.side_effect = angles
    assert recover(runner) == 'OK'
    assert len(calls) >= 2 and any(r.get('late_reads') for r in runner.trace)
    mc.stop.assert_not_called()


def controller(arm_id):
    n = driver.CookArmDriver.__new__(driver.CookArmDriver)
    n.runner, mc = arm(arm_id)
    n.backend, n.lock, n.cfg = n.runner.b, n.runner.lock, n.runner.cfg
    n.busy, n._claim, n.stopping = threading.Lock(), threading.Lock(), threading.Event()
    n.arm_id, n.error, n.servo_cmd = arm_id, '', driver.SERVO_UNKNOWN
    n.fms = SimpleNamespace(ever=True, reason=lambda: '')
    n.motion_jobs = {'MOTION_READ_STATE': 'read_state'}
    # [수정 2026-12-18] 실제 구동부처럼 궤적 재생 이름 동작(aab4 웍질)도 등록
    n.motion_jobs.update({jm.PREFIX + k.upper(): k for k in jm.tracks_for(arm_id)})
    mc.get_fresh_mode.return_value = 0   # 궤적 재생이 시작할 때 읽음(실물은 0 또는 1)
    logger = Mock()
    n.get_logger = lambda: logger
    return n, mc


def execute(node, goal):
    gh = Mock(request=goal, is_cancel_requested=False)
    assert node._goal(goal) == GoalResponse.ACCEPT
    result = node._job(gh)
    assert not node.busy.locked() and node.job == 'IDLE'
    return result


def status_error(node):
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))
    node.pub_status = Mock()
    node._status()
    msg = node.pub_status.publish.call_args.args[0]
    return deserialize_message(serialize_message(msg), ArmStatus).error


@pytest.mark.parametrize('bad', ['is_moving', 'is_all_servo_enable', 'get_error_information',
                                 'get_servo_status', 'is_free_mode', 'is_power_on', 'get_angles'])
def test_link_must_be_revalidated(clock, bad):
    n, mc = controller(A)

    def issue(job):
        return execute(n, ArmJob.Goal(job=job, arm_id=A, params_json='{}'))

    mc.get_angles.side_effect = [None, None]
    assert issue('RECOVER').reason == n.error == 'ARM_OFFLINE'
    mc.get_angles.side_effect = None
    for key in ('get_servo_voltages', 'get_servo_temps', 'get_fresh_mode', 'read_next_error'):
        getattr(mc, key).return_value = 0
    assert issue('MOTION_READ_STATE').success
    assert status_error(n) == 'ARM_OFFLINE'
    assert issue('RECOVER').reason == 'ARM_OFFLINE'
    method = getattr(mc, bad)
    method.side_effect = [method.return_value, [0.]*6 if bad == 'get_angles' else -1]
    assert not issue(jm.READY_JOB).success and n.error == 'ARM_OFFLINE'
    method.side_effect = None
    assert issue(jm.READY_JOB).reason == jm.READY_OK
    assert not status_error(n)
    mc.send_angles.assert_not_called()
    mc.set_gripper_value.assert_not_called()
    mc.power_on.assert_not_called()
    mc.stop.assert_not_called()


def completed(value):
    future = Future()
    future.set_result(value)
    return future


JOBS = tool_motion.load_config(str(CONFIG/'cell_motions.yaml'))


@pytest.mark.parametrize('job,case', [(job, 'normal') for job in JOBS] + [
    ('COOK_FRIED_RICE', case) for case in
    ('missing_open_ack', 'close_failure', 'peer_offline', 'angle_loss')])
def test_master_to_sdk(clock, job, case):
    # Master, Action Future, 하위 목표 콜백과 드라이버는 그대로 실행한다.
    m = master_controller.ArmMasterController.__new__(master_controller.ArmMasterController)
    m._motions = JOBS
    m.stopping = threading.Event()
    m._j6_lock = threading.Lock()
    m._j6 = {a: (clock.t, q[5]) for a, q in START.items()}
    m._ready_sec = m._server_wait = m._accept_sec = m._result_sec = 5.
    m._fms = SimpleNamespace(reason=lambda: '')
    m.get_logger = lambda: Mock()
    nodes = {a: controller(a) for a in START}
    mc = nodes[A][1]
    if case == 'peer_offline':
        nodes[B][1].get_angles.return_value = -1
    if case in ('missing_open_ack', 'close_failure'):
        mc.set_gripper_value.side_effect = lambda v, s: -1 if (
            v == (100 if case == 'missing_open_ack' else 0)) else 1
    sent = []
    if case == 'angle_loss':
        mc.get_angles.side_effect = lambda: None if mc.send_angles.called else START[A]

    def send(goal, feedback_callback):
        goal = deserialize_message(serialize_message(goal), ArmJob.Goal)
        if goal.job != jm.READY_JOB:
            sent.append((goal.arm_id, json.loads(goal.params_json)))
        result = execute(nodes[goal.arm_id][0], goal)
        result = deserialize_message(serialize_message(result), ArmJob.Result)
        reply = SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED if result.success
                                else GoalStatus.STATUS_ABORTED, result=result)
        return completed(SimpleNamespace(accepted=True, get_result_async=lambda: completed(reply)))

    m._arms = {a: Mock(send_goal_async=send) for a in nodes}
    params = '{"menu":"FRIED_RICE"}' if job == 'COOK_FRIED_RICE' else '{}'
    gh = Mock(request=ArmJob.Goal(job=job, task_id='cell_check', arm_id='cook_cell',
                                  params_json=params), is_cancel_requested=False)
    result = m._execute_cell(gh)
    steps = m._motions[job]['steps']
    if case == 'peer_offline':
        assert result.reason == 'ARM_OFFLINE' and not sent
        mc.set_gripper_value.assert_not_called()
        return
    if case == 'close_failure':
        assert result.reason.startswith('GRIPPER_UNCONFIRMED')
        assert len(sent) == steps.index((A, 'gripper', 0)) + 1
        mc.stop.assert_called_once()
        return
    if case == 'angle_loss':
        assert result.reason == 'ARM_OFFLINE'
        assert len(sent) == next(i for i, (a,k,_) in enumerate(steps, 1) if a == A and k == 'pose')
        mc.send_angles.assert_called_once()
        mc.stop.assert_called_once()
        return
    assert result.success, result.reason
    assert len(sent) == len(steps)
    if job == 'COOK_FRIED_RICE':
        assert len(sent) == 51   # [수정 2026-12-18] 볶음밥 22 50단계 + aab4 웍질 1단계
    for i, ((a, params), (expected, kind, value)) in enumerate(zip(sent, steps, strict=True), 1):
        assert a == expected and params['phase'] == f's{i}'
        frame, = params['keyframes']
        if kind == 'gripper':
            assert frame['label'] == f'gripper:{value}'
        elif kind == 'motion':   # [수정 2026-12-18] 이름 동작 단계
            assert frame['label'] == f'{tool_motion.MOTION_LABEL}{value}'
        else:
            assert frame['q'] == pytest.approx(value, abs=.00051)
    for a, (_, sdk) in nodes.items():
        poses = [v for name,k,v in steps if name == a and k == 'pose']
        grips = [v for name,k,v in steps if name == a and k == 'gripper']
        assert [(c.args[0], c.args[1]) for c in sdk.set_gripper_value.call_args_list] == [
            (v, 40) for v in grips]
        calls = sdk.send_angles.call_args_list
        if any(name == a and k == 'motion' for name, k, _ in steps):
            # [수정 2026-12-18] 연속 웍질은 send_angles 1번이 아니라 궤적 재생(속도 50,
            # 30Hz 로 재생 시간 × 30번 안팎). 자세 명령만 따로 비교
            # 재생이 끝나면 끝 자세로 send_angles 1번(_settle, 구동부 speed)으로 멈춤을 확인
            from frybot_arm.arms.aab4 import aab4_motions   # [수정 2026-12-18] 웍질 코드 합침
            name = next(v for nm, k, v in steps if nm == a and k == 'motion')
            st = aab4_motions.motion_settings(name)   # [수정 2026-12-18] 속도·반복은 웍질 설정 파일
            seg = aab4_motions.toss_segment(st['slow'], st['trajectory'], st['repeat'], st['sha256'])
            end = list(seg.angles[-1])
            stream = [c for c in calls if c.args[1] == 50]
            settle = [c for c in calls if c.args[1] != 50 and c.args[0] == end]
            calls = [c for c in calls if c.args[1] != 50 and c.args[0] != end]
            assert abs(len(stream) - seg.duration * 30) <= 10
            assert len(settle) == sum(name == a and k == 'motion' for name, k, _ in steps)
        assert len(calls) == len(poses)
        for i, (c, pose) in enumerate(zip(calls, poses, strict=True)):
            assert c.args[0] == pytest.approx(pose, abs=.00051)
            assert c.args[1] == (20 if i == 0 else 30)
        sdk.stop.assert_not_called()


@pytest.mark.parametrize('stop_reason', ['E_STOP', 'FMS_LOST'])
def test_fms_stop_during_missing_read(clock, stop_reason):
    node, mc = controller(B)
    signal = ['']
    node.fms.reason = lambda: signal[0]

    def angles():
        if mc.send_angles.called:
            signal[0] = stop_reason
            return -1
        return START[B]

    mc.get_angles.side_effect = angles
    result = execute(node, ArmJob.Goal(job='RECOVER', arm_id=B, params_json='{}'))
    assert not result.success and result.reason == stop_reason
    mc.send_angles.assert_called_once()
    mc.stop.assert_called_once()


def test_deadline_includes_wait_and_recovery_resets_arrival(clock):
    runner, mc = arm(B)
    calls = []

    def interrupted():
        if not mc.send_angles.called:
            return START[B]
        calls.append(clock.t)
        return -1 if len(calls) == 6 else runner.cfg['base']

    mc.get_angles.side_effect = interrupted
    assert recover(runner) == 'OK'
    assert len(calls) >= 6 + 1 + driver.STILL_N
    mc.send_angles.assert_called_once()
    runner, mc = arm(B)
    runner.cfg['move_timeout'] = .04
    mc.get_angles.side_effect = [START[B], None, runner.cfg['base']]
    assert runner._settle(runner.cfg['base'], lambda: False, 20) == 'ARM_TIMEOUT'
    assert mc.get_angles.call_count == 2
    mc.stop.assert_called_once()


def test_late_sample_refreshes_joint_state(clock):
    """[수정 2026-12-21] 늦었지만 맞는 각도는 받아서 캐시(joint_states)도 그 값으로.
    전에는 버리고 ARM_OFFLINE(test_late_sample_does_not_refresh_joint_state)."""
    runner, mc = arm()
    assert runner.read_angles() == START[A]

    def delayed():
        clock.sleep(driver.ANGLE_READ_SEC + .1)
        return [0.] * 6

    mc.get_angles.side_effect = delayed
    assert recover(runner) == 'OK'
    assert runner.last_angles == [0.] * 6
    assert any(r.get('late_reads') for r in runner.trace)


def test_legacy_wait_does_not_resend(clock):
    runner, mc = arm()
    target = [0.] * 6
    mc.get_angles.side_effect = [START[A], None, target]
    assert runner._move(target, lambda: False) == 'OK'
    mc.send_angles.assert_called_once()
    mc.stop.assert_not_called()


@pytest.mark.parametrize('phase', ['gripper', 'angles'])
def test_shutdown_during_recovery_does_not_resend(clock, phase):
    node, mc = controller(A)
    mc.set_gripper_value.return_value = -1

    def read_open():
        if phase == 'gripper':
            node.stopping.set()
        return 100

    def angles():
        if mc.send_angles.called:
            node.stopping.set()
            return -1
        return START[A]

    mc.get_gripper_value.side_effect = read_open
    mc.get_angles.side_effect = angles
    result = execute(node, ArmJob.Goal(job='RECOVER', arm_id=A, params_json='{}'))
    assert not result.success and result.reason == driver.SHUTDOWN_REASON
    mc.set_gripper_value.assert_called_once()
    assert mc.send_angles.call_count == (phase == 'angles')
    mc.stop.assert_called_once()
    mc.clear_error_information.assert_not_called()


def test_master_shutdown_cancels_accepted_step_once(clock):
    m = master_controller.ArmMasterController.__new__(master_controller.ArmMasterController)
    m._fms = SimpleNamespace(reason=lambda: '')
    m.stopping = threading.Event()
    m._busy_lock = threading.Lock()
    m._unconfirmed = set()
    m.get_logger = Mock()
    m._server_wait = m._accept_sec = m._result_sec = 1.
    client = Mock()
    m._arms = {A: client}
    child = Mock(accepted=True)
    result = Future()

    def accepted():
        m.begin_shutdown('SIGINT')
        return result

    def cancel():
        result.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))

    child.get_result_async.side_effect = accepted
    child.cancel_goal_async.side_effect = cancel
    client.send_goal_async.return_value = completed(child)
    gh = SimpleNamespace(is_cancel_requested=False)
    req = ArmJob.Goal(job='COOK_FRIED_RICE', arm_id=A)
    assert m._dispatch(gh, {A: (req, None)}) == (master_controller.SHUTDOWN_REASON, {})
    assert not m._unconfirmed
    child.cancel_goal_async.assert_called_once()
    assert m._on_goal(req) == GoalResponse.REJECT
    client.send_goal_async.assert_called_once()


# [수정 2026-12-18] aab4 웍질: 재생 중 오류 코드 응답 없음(-1) 한 번은 다시 읽어 넘기고,
# 두 번 연속이면 멈춘다(팀 _settle 의 READ_FAIL_MAX 2 와 같은 규칙)
@pytest.mark.parametrize('misses,expected', [(1, 'OK'), (2, 'STATE_UNCONFIRMED')])
def test_wok_toss_error_read_retry(clock, misses, expected):
    n, mc = controller(B)
    calls = {'n': 0}

    def code():
        calls['n'] += 1
        return -1 if 6 <= calls['n'] < 6 + misses else 0
    mc.get_error_information.side_effect = code
    goal = ArmJob.Goal(job='MOTION_WOK_TOSS_SOLO_TWICE', arm_id=B, task_id='retry')
    result = execute(n, goal)
    assert result.reason.startswith(expected), result.reason
    assert calls['n'] > 6
    if expected == 'OK':
        mc.stop.assert_not_called()


# [수정 2026-12-18] 웍질 설정은 별도 폴더(FRYBOT_WOK_DIR, 실물은 ~/frybot_wok)의 wok_toss.yaml 을
# 부를 때마다 읽는다: 바꾼 값이 재시작 없이 다음 호출에 쓰이고, 한도 밖이면 움직이지 않는다.
def _wok_dir(tmp_path, monkeypatch, speed, repeat):
    (tmp_path / 'wok_toss.yaml').write_text(
        'motions:\n  MOTION_WOK_TOSS_SOLO_TWICE: {speed: %s, repeat: %s}\n' % (speed, repeat),
        encoding='utf-8')
    monkeypatch.setenv('FRYBOT_WOK_DIR', str(tmp_path))


def test_wok_settings_folder_read_each_call(clock, tmp_path, monkeypatch):
    n, mc = controller(B)
    goal = ArmJob.Goal(job='MOTION_WOK_TOSS_SOLO_TWICE', arm_id=B, task_id='cfg')
    counts = []
    for repeat in (1, 3):
        _wok_dir(tmp_path, monkeypatch, 2.0, repeat)
        mc.send_angles.reset_mock()
        assert execute(n, goal).reason == 'OK'
        counts.append(sum(c.args[1] == 50 for c in mc.send_angles.call_args_list))
    # 2배속 1번 약 2.5초·3번 약 7.4초 → 30Hz 재생 명령 수가 그만큼
    assert abs(counts[0] - 75) <= 10 and abs(counts[1] - 223) <= 15


@pytest.mark.parametrize('speed,repeat', [(3.5, 1), (2.0, 7), ('fast', 1), (2.0, 0)])
def test_wok_settings_limits(clock, tmp_path, monkeypatch, speed, repeat):
    _wok_dir(tmp_path, monkeypatch, speed, repeat)
    n, mc = controller(B)
    result = execute(n, ArmJob.Goal(job='MOTION_WOK_TOSS_SOLO_TWICE', arm_id=B, task_id='bad'))
    assert result.reason.startswith('BAD_WOK_SETTINGS'), result.reason
    mc.send_angles.assert_not_called()
