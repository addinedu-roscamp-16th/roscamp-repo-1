"""복귀·볶음밥 실물 코드 경로를 검사한다. ROS 그래프와 시리얼 포트를 열지 않는다."""
from concurrent.futures import Future
import json
from pathlib import Path
import threading
from types import SimpleNamespace
from unittest.mock import Mock, patch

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
    # [수정 2026-12-23] 결정 11: 못 읽거나 틀린 형식이면 이동 제한 시간까지 다시 읽은 뒤 ARM_TIMEOUT
    ('lost', 'ARM_TIMEOUT'), ('broken', 'ARM_TIMEOUT'),
    ('throw', 'ARM_OFFLINE'), ('cancel', 'CANCELED'), ('fault', 'COLLISION_PROTECTION'),
    ('invalid', 'ARM_TIMEOUT'), ('limit', 'JOINT_LIMIT')])
def test_loss_after_write_never_repeats(clock, kind, want):
    runner, mc = arm()
    samples = []

    def angles():
        if not mc.send_angles.called:
            return START[A]
        if not mc.stop.called:   # 정지 뒤의 정지 확인 읽기는 세지 않음
            samples.append(clock.t)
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
    assert len(samples) > 2 if want == 'ARM_TIMEOUT' else len(samples) == 1
    mc.stop.assert_called_once()
    mc.send_angles.assert_called_once()
    mc.clear_error_information.assert_not_called()
    row = runner.trace[-1]
    assert row['stops'][0]['sdk'] == -1
    assert row['last_angles_deg'] == START[A]
    if kind == 'lost':
        assert row['read_timeout'] == 'moving'
        assert samples[-1] - samples[0] > driver.RECOVER_TIMEOUT - 1


@pytest.mark.parametrize('seconds', [.51, 1.6])
def test_slow_read_after_write_is_ok(clock, seconds):
    """이동 뒤 조회가 느려도(SDK 가 다시 보내느라) 맞는 각도면 씀. aa85·aab4 실물 12-21 은 0.52~0.54 s."""
    runner, mc = arm()

    def angles():
        if not mc.send_angles.called:
            return START[A]
        clock.sleep(seconds)
        return [0.] * 6

    mc.get_angles.side_effect = angles
    assert recover(runner) == 'OK'
    mc.send_angles.assert_called_once()
    mc.stop.assert_not_called()


def test_many_lost_reads_then_ok(clock):
    """이동 중 열 번을 못 읽어도 제한 시간 안에 다시 읽히면 이어 감."""
    runner, mc = arm(B)
    calls = []

    def angles():
        if not mc.send_angles.called:
            return START[B]
        calls.append(clock.t)
        clock.sleep(.26)
        return None if len(calls) <= 10 else runner.cfg['base']

    mc.get_angles.side_effect = angles
    assert recover(runner) == 'OK'
    mc.send_angles.assert_called_once()
    mc.stop.assert_not_called()


def controller(arm_id):
    n = driver.CookArmDriver.__new__(driver.CookArmDriver)
    n.runner, mc = arm(arm_id)
    n.backend, n.lock, n.cfg = n.runner.b, n.runner.lock, n.runner.cfg
    n.busy, n._claim, n.stopping = threading.Lock(), threading.Lock(), threading.Event()
    n.arm_id, n.error, n.servo_cmd = arm_id, '', driver.SERVO_UNKNOWN
    n.fms = SimpleNamespace(ever=True, required=False, reason=lambda: '', wait_first=lambda stop: '')
    n._chicken_sim = n.guard = None
    n.recover_module = None   # [수정 2026-12-23] 전의 RECOVER(그리퍼 열고 base)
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


# [수정 2026-12-23] 이름 동작이 든 작업은 카메라가 있어야 해서(PC 에서는 끝나지 않음) 자세 단위 작업만.
# 볶음밥은 모두 이름 동작이 되어 상대 팔 끊김만 봄(그리퍼 미확인은 test_gripper_readback, 조회 끊김은 위 시험)
@pytest.mark.parametrize('job,case', [
    (job, 'normal') for job, spec in JOBS.items()
    if spec['steps'] and all(kind != 'motion' for _, kind, _ in spec['steps'])] + [('COOK_FRIED_RICE', 'peer_offline')])
def test_master_to_sdk(clock, job, case):
    # Master, Action Future, 하위 목표 콜백과 드라이버는 그대로 실행한다.
    m = master_controller.ArmMasterController.__new__(master_controller.ArmMasterController)
    m._plan = {}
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
    sent = []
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
    assert result.success, result.reason
    assert len(sent) == len(steps)
    for i, ((a, params), (expected, kind, value)) in enumerate(zip(sent, steps, strict=True), 1):
        assert a == expected and params['phase'] == f's{i}'
        frame, = params['keyframes']
        if kind == 'gripper':
            assert frame['label'] == f'gripper:{value}'
        else:
            assert frame['q'] == pytest.approx(value, abs=.00051)
    for a, (_, sdk) in nodes.items():
        poses = [v for name,k,v in steps if name == a and k == 'pose']
        grips = [v for name,k,v in steps if name == a and k == 'gripper']
        assert [(c.args[0], c.args[1]) for c in sdk.set_gripper_value.call_args_list] == [
            (v, 40) for v in grips]
        calls = sdk.send_angles.call_args_list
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
    """늦게 온 맞는 각도는 캐시(joint_states)에도 남음."""
    runner, mc = arm()
    assert runner.read_angles() == START[A]

    def delayed():
        clock.sleep(0.6)
        return [0.] * 6

    mc.get_angles.side_effect = delayed
    assert recover(runner) == 'OK'
    assert runner.last_angles == [0.] * 6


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
    child.cancel_goal_async.assert_called_once()
    assert m._on_goal(req) == GoalResponse.REJECT
    client.send_goal_async.assert_called_once()


# [수정 2026-12-18] aab4 웍질: 재생 중 오류 코드 응답 없음(-1) 한 번은 다시 읽어 넘기고,
# 두 번 연속도 자세를 멈춘 채 다시 읽어 이어 간다([수정 2026-12-22] _read_again, 한도는 test_wok_read_again)
@pytest.mark.parametrize('misses,expected', [(1, 'OK'), (2, 'OK')])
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


@pytest.mark.parametrize('job,params', [
    ('MOTION_WOK_TOSS_SOLO', {}), ('MOTION_HOME', {}), ('MOTION_MOVE_Z', {}), ('PLATE', {'menu': 'SEASONED'}),
    ('TOOL_STEP', {'play': 'steps', 'speed': 30, 'keyframes': [{'t': 1., 'label': 'pose', 'q': [0.] * 6}]}),
    ('TOOL_STEP', {'play': 'steps', 'speed': 30, 'keyframes': [{'t': 1., 'label': 'gripper:100'}]}),
    (driver.wok_sync.CHILD, {}), ('RECOVER', {})])
def test_guard_before_every_moving_job(clock, job, params):
    """[추가 2026-12-23] 팔을 움직이는 작업은 종류와 관계없이 guard 를 지나고, 거절되면 아무 명령도 안 나감."""
    node, mc = controller(B)
    node.motion_jobs.update({'MOTION_HOME': 'home', 'MOTION_MOVE_Z': 'MOTION_MOVE_Z'})
    seen = []
    node.guard = lambda *a: seen.append(a) or 'WOK_TILTED'
    with patch.object(driver.cartesian_job, 'parse', return_value=None):
        result = execute(node, ArmJob.Goal(job=job, arm_id=B, params_json=json.dumps(params)))
    assert not result.success and result.reason == 'WOK_TILTED'
    assert seen == [(node.runner, node.motion_jobs.get(job, job), START[B])]
    for cmd in ('send_angles', 'set_gripper_value', 'power_on', 'focus_all_servos', 'set_fresh_mode', 'stop'):
        getattr(mc, cmd).assert_not_called()


def test_guard_not_for_reading_or_module_recover(clock):
    """읽기 작업과 팔 모듈의 복귀는 guard 를 지나지 않음. 관절값을 못 읽으면 움직이지 않음."""
    node, mc = controller(B)
    node.guard = Mock(return_value='WOK_TILTED')
    mc.get_angles.return_value = list(node.cfg['base'])
    assert execute(node, ArmJob.Goal(job=jm.READY_JOB, arm_id=B, params_json='{}')).success
    plan = execute(node, ArmJob.Goal(job='RECOVER_PLAN', arm_id=B, params_json='{}'))
    assert plan.success and json.loads(plan.reason[5:])['at_rest'] is True
    node.recover_module = SimpleNamespace(
        recover_plan=lambda state: {'parts': ['wok']}, recover=lambda robot, part: 'OK')
    assert execute(node, ArmJob.Goal(job='RECOVER', arm_id=B, params_json='{"part": "wok"}')).success
    mc.is_moving.return_value = 1   # 멈추는 중이면 복귀를 시작하지 않음
    assert execute(node, ArmJob.Goal(job='RECOVER', arm_id=B, params_json='{}')).reason == 'ARM_MOVING'
    mc.is_moving.return_value = 0
    node.guard.assert_not_called()
    mc.get_angles.return_value = -1
    result = execute(node, ArmJob.Goal(job='MOTION_WOK_TOSS_SOLO', arm_id=B, params_json='{}'))
    assert result.reason == 'ARM_OFFLINE'
    node.guard.assert_not_called()
    mc.send_angles.assert_not_called()


def test_task_id_recorded_only_by_moving_jobs(clock):
    node, _ = controller(B)
    step = {'play': 'steps', 'speed': 30, 'cook_task_id': 'C7',
            'keyframes': [{'t': 1., 'label': 'pose', 'q': START[B]}]}
    assert execute(node, ArmJob.Goal(job='TOOL_STEP', arm_id=B, params_json=json.dumps(step))).success
    for job in (jm.READY_JOB, 'RECOVER_PLAN', 'RECOVER'):
        execute(node, ArmJob.Goal(job=job, arm_id=B, task_id='other', params_json='{}'))
    assert node.runner.held.get()['task_id'] == 'C7'


def test_plan_waits_until_still(clock):
    """[추가 2026-12-23] 멈추는 중의 자세로 답하지 않음. 멈춘 뒤의 관절값으로 계획."""
    node, mc = controller(B)
    seen = []
    node.recover_module = SimpleNamespace(
        recover=None, recover_plan=lambda st: seen.append(st.get('angles')) or {'parts': ['base'], 'auto': True})
    base, t0 = list(node.cfg['base']), clock.t
    mc.get_angles.side_effect = lambda: [base[0] + max(0., 1. - (clock.t - t0)) * 20, *base[1:]]
    plan = json.loads(execute(node, ArmJob.Goal(job='RECOVER_PLAN', arm_id=B, params_json='{}')).reason[5:])
    assert plan['at_rest'] is True and plan['auto'] is True and seen == [base]
    assert clock.t - t0 < 5.   # 마스터 ready_timeout_sec


@pytest.mark.parametrize('bad', ['moving', 'silent', 'drifting'])
def test_plan_not_still_is_not_auto(clock, bad):
    node, mc = controller(B)
    node.recover_module = SimpleNamespace(
        recover=None, recover_plan=lambda st: {'parts': ['base'], 'auto': True, 'seen': 'angles' in st})
    mc.get_angles.return_value = list(node.cfg['base'])
    t0 = clock.t
    if bad == 'moving':
        mc.is_moving.return_value = 1
    elif bad == 'silent':
        mc.is_moving.side_effect = lambda: clock.sleep(1.5) or -1   # SDK 가 0.5초씩 3번 기다림
    else:
        mc.get_angles.side_effect = lambda: [node.cfg['base'][0] + (clock.t - t0) * 5, *node.cfg['base'][1:]]
    result = execute(node, ArmJob.Goal(job='RECOVER_PLAN', arm_id=B, params_json='{}'))
    plan = json.loads(result.reason[5:])
    assert result.success and not plan['at_rest'] and not plan['auto'] and not plan['seen']
    assert clock.t - t0 < 5.
    mc.send_angles.assert_not_called()


@pytest.mark.parametrize('job', ['RECOVER_PLAN', 'RECOVER'])
@pytest.mark.parametrize('case', ['rest', 'away', 'moving', 'disk', 'no_hook'])
def test_release_record_only_when_module_confirms_rest(clock, monkeypatch, job, case):
    """[추가 2026-12-23] 깨진 기록은 멈춘 관절값으로 쉬는 자세가 확인되고 모듈이 허락할 때만 지움."""
    node, mc = controller(B)
    base = list(node.cfg['base'])
    module = SimpleNamespace(recover_plan=lambda state: {'parts': []}, recover=None)
    if case != 'no_hook':
        module.release_at_rest = lambda state: jm.at_rest(state, node.cfg)
    node.recover_module = module
    node.runner.held.set('unknown', 'pour')
    mc.get_angles.return_value = START[B] if case == 'away' else base
    mc.is_moving.return_value = int(case == 'moving')
    if case == 'disk':
        def full():
            raise OSError('full')
        monkeypatch.setattr(node.runner.held, 'clear', full)
    result = execute(node, ArmJob.Goal(job=job, arm_id=B, params_json='{}'))
    assert node.runner.held.get()['holding'] == (None if case == 'rest' else 'unknown')
    if job == 'RECOVER_PLAN':
        assert bool(json.loads(result.reason[5:])['need_person']) == (case != 'rest')
    else:
        assert result.success == (case == 'rest')
    mc.send_angles.assert_not_called()
