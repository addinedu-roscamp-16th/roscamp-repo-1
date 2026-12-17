"""관제 신호 필수(fms_required) 켬·끔 × 받은 적 없음·끊김·정상(T-134).

[수정 2026-12-17] 작업 지시 71 신규. 조리 팔 구동부와 Master 는 실제 작업 함수를
돌린다. 서빙 팔은 frybot_mobile 의 test_serving_arm_driver.py 에 있다.
"""
import threading
import time
import types

import pytest
import rclpy
from test_cook_arm_driver import _GH
from test_cook_arm_driver import POSES_STEPS
from test_cook_arm_driver import _run_job
from test_master_busy import _master

from frybot_arm import fms_watch
from frybot_arm.cook_arm_driver import CookArmDriver

CASES = pytest.mark.parametrize(('required', 'signal', 'reason'), [
    (False, '없음', 'OK'), (True, '없음', 'FMS_LOST'),
    (False, '끊김', 'REJECT'), (True, '끊김', 'REJECT'),
    (False, '정상', 'OK'), (True, '정상', 'OK'),
    (True, '늦게 옴', 'OK'), (True, '늦게 정지', 'E_STOP')])


def _feed(watch, signal):
    """signal 대로 생존 신호를 준다."""
    if signal == '정상':
        watch.beat([])
    elif signal == '끊김':
        watch.beat([], time.monotonic() - 60.0)
    elif signal.startswith('늦게'):
        stop = [next(iter(watch.ids))] if signal == '늦게 정지' else []
        threading.Timer(0.1, lambda: watch.beat(stop)).start()


@pytest.fixture(name='short')
def _short(monkeypatch):
    """첫 신호를 기다리는 시간을 줄인다."""
    monkeypatch.setattr(fms_watch.FmsWatch.wait_first, '__defaults__', (0.4,))


@CASES
def test_cook_arm(short, required, signal, reason):
    """조리 팔: 신호가 없으면 명령을 하나도 보내지 않고 FMS_LOST."""
    rclpy.init(args=['--ros-args', '-p', 'backend:=fake', '-p',
                     'arm_id:=cook_arm_a', '-p', f'poses_file:={POSES_STEPS}',
                     '-p', 'fake_move_sec:=0.01', '-p',
                     # 런치가 넘기는 모양(파이썬 bool 을 글자로) 그대로
                     f'fms_required:={required}'])
    node = CookArmDriver()
    try:
        assert node.fms.required is required
        node.fms.timeout = 30.0
        _feed(node.fms, signal)
        gh = _GH('STIR_ASSIST', 'stir')
        if reason == 'REJECT':
            assert node._goal(gh.request).name == 'REJECT'
            return
        assert _run_job(node, gh).reason == reason
        sent = [c for c in node.backend.log if c[0] == 'send_angles']
        assert bool(sent) is (reason == 'OK')
        assert not node.busy.locked()
    finally:
        node.destroy_node()
        rclpy.shutdown()


@CASES
def test_master(short, required, signal, reason):
    """Master: 신호가 없으면 팔에 넘기지 않고 FMS_LOST."""
    m, passed = _master(), []
    m._fms = fms_watch.FmsWatch(30.0, ['cook_arm_a'], required)
    m._fms_warned = False
    m._execute_cell = lambda gh: passed.append(gh) or types.SimpleNamespace(
        reason='OK')
    _feed(m._fms, signal)
    gh = _GH('COOK_FRIED_RICE')
    gh.request.arm_id = 'cook_cell'
    if reason == 'REJECT':
        assert m._on_goal(gh.request).name == 'REJECT'
        return
    assert m._on_goal(gh.request).name == 'ACCEPT'
    assert m._run_goal(gh).reason == reason
    assert bool(passed) is (reason == 'OK')


@pytest.mark.parametrize(('how', 'reason', 'ended'), [
    ('취소', 'CANCELED', 'canceled'), ('종료', 'SHUTDOWN', 'abort')])
def test_master_sends_nothing_when_stopped_while_waiting(how, reason, ended):
    """첫 신호를 기다리는 중 취소·종료되면 하위 팔에 목표를 보내지 않는다."""
    m, sent = _master(), []
    m._fms = fms_watch.FmsWatch(3.0, ['cook_arm_a'], True)
    m._fms_warned, m._motion, m._server_wait = False, None, 0.1
    m._arms['cook_arm_a'] = types.SimpleNamespace(
        wait_for_server=lambda timeout_sec: True,
        send_goal_async=lambda *a, **k: sent.append(a))
    gh = _GH('LOAD_BASKET')
    gh.request.arm_id = 'cook_arm_a'

    def stop():
        if how == '취소':
            gh.is_cancel_requested = True
        else:
            m.stopping.set()

    threading.Timer(0.1, stop).start()
    assert m._run_goal(gh).reason == reason
    assert sent == [] and gh.ended == ended


def test_cancel_ends_the_wait():
    """기다리는 중 취소·종료면 바로 돌아온다(사유는 부르는 쪽이 정함)."""
    w = fms_watch.FmsWatch(3.0, ['a'], True)
    t0 = time.monotonic()
    assert w.wait_first(lambda: True) == ''
    assert time.monotonic() - t0 < 0.5
    assert fms_watch.FIRST_WAIT == 3.0


def test_two_copies_are_the_same():
    """frybot_arm 과 frybot_mobile 의 사본은 서로를 가리키는 줄만 다르다."""
    mobile = pytest.importorskip('frybot_mobile.fms_watch')
    texts = []
    for mod in (fms_watch, mobile):
        with open(mod.__file__, encoding='utf-8') as f:
            texts.append([s for s in f if 'fms_watch.py' not in s
                          and '배포되므로' not in s])
    assert texts[0] == texts[1]
