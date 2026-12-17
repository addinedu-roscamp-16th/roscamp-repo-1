"""마커 도킹 중 관제 신호·위치를 잃으면 서는지(작업 지시 69, C-01·R09-15).

[수정 2026-12-17] 신규. 실제 _marker_dock·_md_turn·_heartbeat 를 돌리고 도킹
프로그램만 대역이다. 대역은 aruco_dock.py 처럼 stop 에 "FAIL 사용자가
정지시킴"으로 서고, 선 뒤에도 같은 상태를 되풀이해 낸다.
"""
import math
import threading
import time
import types

import pytest
from test_arm_pose_link import _ctrl

from frybot_interfaces.msg import FleetHeartbeat
from frybot_mobile import mobile_controller as mcm

STOPPED = 'FAIL 사용자가 정지시킴'
TIMEOUT = 0.2


class _Program:
    """도킹 프로그램 대역. 받은 명령과 시각을 남긴다."""

    def __init__(self, ctl):
        self.ctl, self.got, self.state = ctl, [], 'IDLE'
        self.docks = self.drop_stops = 0
        self.replies = {}  # 몇 번째 dock -> 낼 상태(None 이면 답 없음)
        self.mute = False
        self.on_stop = STOPPED

    def publish(self, msg):
        """dock/cmd 를 받는다."""
        self.got.append((time.monotonic(), msg.data))
        if msg.data == 'stop':
            if self.drop_stops:
                self.drop_stops -= 1
            elif not self.state.startswith(mcm.MD_REST):
                self.say(self.on_stop)
            return
        self.docks += 1
        reply = self.replies.get(self.docks, 'SEARCH')
        if reply:
            self.say(reply)

    def say(self, text):
        """상태를 바꿔 낸다."""
        self.state = text
        self.repeat()

    def repeat(self):
        """지금 상태를 다시 낸다."""
        if not self.mute:
            self.ctl._md_cb(types.SimpleNamespace(data=self.state))

    def words(self):
        """이어진 stop 을 하나로 줄인 명령 목록."""
        out = []
        for _, word in self.got:
            if word != 'stop' or out[-1:] != ['stop']:
                out.append(word)
        return out


class _Rig:
    """생존 신호를 주고 끊는 제어기와 도킹 프로그램 대역."""

    def __init__(self):
        c, self.log = _ctrl(None, link=False)
        del c._fms_alive  # 실제 판정을 씀
        c.fms_timeout, c.hb_t = TIMEOUT, None
        c.hb_session, c.hb_lost = '', False
        c.md_id, c.md_timeout, c.md_turn_timeout = 29, 30.0, 5.0
        c.md_state, c.md_phase, c.md_cut = '', '', False
        c.yaw, c.turned = math.pi, []
        c._stop = lambda: None

        def rotate(err, tol, dt, rate):
            if abs(err) <= tol:
                return False
            c.turned.append(time.monotonic())
            c.yaw += math.copysign(min(abs(err), 0.1), err)
            return True

        c._rotate = rotate
        self.ctl, self.prog = c, _Program(c)
        c.md_pub = self.prog
        self.gh = types.SimpleNamespace(is_cancel_requested=False)
        c.cur = self.gh
        self.beating, self.alive, self.out = True, True, []
        self.beat()
        self.threads = [threading.Thread(target=self._loop, daemon=True)]
        self.threads[0].start()

    def beat(self):
        """생존 신호 한 번."""
        self.ctl._heartbeat(FleetHeartbeat(session='a'))

    def _loop(self):
        while self.alive:
            if self.beating:
                self.beat()
            self.prog.repeat()
            time.sleep(0.02)

    def run(self, func, *args):
        """제어기 함수를 따로 돌린다."""
        t = threading.Thread(target=lambda: self.out.append(
            func(self.gh, *args)), daemon=True)
        self.threads.append(t)
        t.start()

    def dock(self, mid=29, face=math.pi, phase='APPROACH marker=29'):
        """dock 을 시키고 phase 까지 간 상태로 만든다."""
        self.run(self.ctl._marker_dock, 0.02, mid, face)
        until(lambda: self.prog.docks == 1)
        time.sleep(0.05)
        self.prog.say(phase)
        time.sleep(0.05)

    def lose(self):
        """생존 신호를 끊고 기다리는 상태까지 간다. 끊은 시각을 준다."""
        self.beating, at = False, time.monotonic()
        until(lambda: self.ctl.nav_state == 'WAIT_FMS')
        return at

    def result(self):
        """돌린 함수의 결과."""
        until(lambda: self.out, 12.0)
        return self.out[0]

    def close(self):
        """남은 스레드를 끝낸다."""
        self.ctl.estop = True
        self.alive = False
        for t in self.threads:
            t.join(5.0)


def until(cond, sec=5.0):
    """조건이 참이 될 때까지 기다린다."""
    end = time.monotonic() + sec
    while not cond():
        assert time.monotonic() < end, '시간 안에 되지 않음'
        time.sleep(0.005)


@pytest.fixture
def rig(monkeypatch):
    """노드 없이 도는 제어기와 대역."""
    monkeypatch.setattr(mcm.rclpy, 'ok', lambda: True)
    r = _Rig()
    yield r
    r.close()


def test_without_loss_nothing_changes(rig):
    """끊김이 없으면 dock 하나로 끝난다."""
    rig.dock()
    rig.prog.say('DONE gap=14.0')
    assert rig.result() == 'OK'
    assert rig.prog.words() == ['dock 29'] and not rig.ctl.turned


def test_loss_stops_then_docks_again(rig):
    """끊기면 stop 을 되풀이하고, 돌아오면 벽으로 돌려 dock 을 다시 낸다."""
    rig.dock(phase='SHIFT')
    rig.ctl.yaw = math.pi / 2  # 옆으로 옮기던 중
    lost = rig.lose()
    first = next(t for t, w in rig.prog.got if w == 'stop')
    assert first - lost < TIMEOUT + 0.15
    time.sleep(0.7)
    assert [w for _, w in rig.prog.got].count('stop') >= 2
    assert rig.prog.docks == 1 and not rig.ctl.turned
    rig.beating = True
    until(lambda: rig.prog.docks == 2)
    assert abs(mcm.wrap(rig.ctl.yaw - math.pi)) <= math.radians(3)
    assert rig.ctl.nav_state == 'DOCKING'
    rig.prog.say('DONE gap=14.0')
    assert rig.result() == 'OK'
    assert rig.prog.words() == ['dock 29', 'stop', 'dock 29']


def test_lost_stop_message_is_sent_again(rig):
    """stop 하나가 유실돼도 다음 stop 으로 선다."""
    rig.dock()
    rig.prog.drop_stops = 1
    rig.lose()
    until(lambda: rig.prog.state == STOPPED, mcm.MD_STOP_EVERY + 0.3)


def test_location_loss_also_stops(rig):
    """위치를 잃어도 같다."""
    rig.dock()
    rig.ctl._loc_lost = lambda: True
    until(lambda: rig.prog.state == STOPPED)
    assert rig.ctl.nav_state == 'WAIT_LOC'
    rig.ctl._loc_lost = lambda: False
    until(lambda: rig.prog.docks == 2)


def _estop(r):
    r.ctl.estop = True


def _cancel(r):
    r.gh.is_cancel_requested = True


def _preempt(r):
    r.ctl.cur = object()


def _restart(r):
    r.ctl._heartbeat(FleetHeartbeat(session='b'))


ENDS = [_estop, _cancel, _preempt, _restart]


@pytest.mark.parametrize('end', ENDS)
def test_stop_reasons_end_the_wait(rig, end):
    """기다리는 중 비상 정지·취소·선점·관제 재시작이면 STOPPED."""
    rig.dock()
    rig.lose()
    end(rig)
    assert rig.result() == 'STOPPED'
    assert rig.prog.words() == ['dock 29', 'stop']


def test_waiting_is_not_counted_in_the_timeout(rig):
    """제한 시간보다 오래 기다려도 이어 간다."""
    rig.ctl.md_timeout = 1.0
    rig.dock()
    rig.lose()
    time.sleep(1.2)
    rig.beating = True
    until(lambda: rig.prog.docks == 2)
    time.sleep(0.2)
    rig.prog.say('DONE gap=14.0')
    assert rig.result() == 'OK'


def test_old_fail_is_not_the_new_result(rig):
    """새 dock 이 늦게 시작해도 옛 FAIL 로 끝내지 않는다."""
    rig.prog.replies[2] = None
    rig.dock()
    rig.lose()
    rig.beating = True
    until(lambda: rig.prog.docks == 2)
    time.sleep(2.4)  # 옛 FAIL 은 계속 다시 나옴
    assert not rig.out
    rig.prog.say('SEARCH')
    time.sleep(0.1)
    rig.prog.say('DONE gap=14.0')
    assert rig.result() == 'OK'


def test_second_dock_can_fail(rig):
    """다시 보낸 도킹의 실패는 지금처럼 실패로 끝난다."""
    rig.dock()
    rig.lose()
    rig.beating = True
    until(lambda: rig.prog.docks == 2)
    time.sleep(0.1)
    rig.prog.say('FAIL 벽이 가깝다')
    assert rig.result() == 'MARKER_DOCK_FAILED' and not rig.ctl.md_cut


@pytest.mark.parametrize('mid, phase, again', [
    (29, 'FINAL', True), (29, 'SETTLE', False), (29, 'FLIP 180도', False),
    (5, 'APPROACH marker=5', True), (5, 'FINAL', False)])
def test_does_not_resume_next_to_the_wall(rig, mid, phase, again):
    """벽에 붙는 중이거나 180도 도는 중이면 이어 가지 않고 실패."""
    rig.dock(mid, phase=phase)
    rig.lose()
    rig.beating = True
    if again:
        until(lambda: rig.prog.docks == 2)
    else:
        assert rig.result() == 'MARKER_DOCK_FAILED'
        assert rig.ctl.md_cut and rig.prog.docks == 1


def test_no_answer_to_stop_is_a_failure(rig):
    """도킹 프로그램이 섰다고 답하지 않으면 이어 가지 않는다."""
    rig.dock()
    rig.prog.mute = True
    rig.lose()
    rig.beating = True
    assert rig.result() == 'MARKER_DOCK_FAILED'
    assert rig.prog.docks == 1


def test_docking_that_just_finished_counts(rig):
    """서기 직전에 끝난 도킹은 성공이다."""
    rig.dock(phase='FLIP 180도')
    rig.prog.on_stop = 'DONE gap=14.0 flip=180'
    rig.prog.drop_stops = 0
    rig.lose()
    rig.beating = True
    assert rig.result() == 'OK' and rig.prog.docks == 1


def test_turn_stops_and_goes_on(rig):
    """도는 중 끊기면 서고, 돌아오면 이어 돈다. 기다린 시간은 뺀다."""
    rig.ctl.yaw, rig.ctl.md_turn_timeout = 0.0, 1.1
    rig.run(rig.ctl._md_turn, math.pi, 0.02)
    until(lambda: rig.ctl.turned)
    rig.lose()
    n = len(rig.ctl.turned)
    time.sleep(1.2)
    assert len(rig.ctl.turned) == n
    rig.beating = True
    assert rig.result() == '' and len(rig.ctl.turned) > n


@pytest.mark.parametrize('end', ENDS)
def test_stop_reasons_end_the_turn(rig, end):
    """회전 중 기다릴 때도 STOPPED 로 끝난다."""
    rig.ctl.yaw = 0.0
    rig.run(rig.ctl._md_turn, math.pi, 0.05)
    rig.lose()
    end(rig)
    assert rig.result() == 'STOPPED'


@pytest.mark.parametrize('jump', [-3600.0, -5.0, 5.0, 3600.0])
def test_wall_clock_jump_does_not_matter(rig, monkeypatch, jump):
    """벽시계가 앞뒤로 바뀌어도 끊김 판정은 그대로다."""
    real = time.time
    rig.beat()
    monkeypatch.setattr(mcm.time, 'time', lambda: real() + jump)
    assert rig.ctl._fms_alive()
    rig.beating = False
    time.sleep(TIMEOUT + 0.1)
    assert not rig.ctl._fms_alive()


def test_loss_and_return_are_logged_once(rig):
    """끊길 때와 이어질 때 한 번씩, 끊긴 시간과 함께 남긴다."""
    rig.ctl._fms_log_lost()
    rig.beating = False
    time.sleep(TIMEOUT + 0.1)
    for _ in range(5):
        rig.ctl._fms_log_lost()
    rig.beat()
    rig.beat()
    lines = [x for x in rig.log.lines if '생존 신호' in x]
    assert len(lines) == 2
    assert '넘게 끊김' in lines[0]
    assert '끊긴 시간 0.3초' in lines[1]


def test_never_heard_is_not_logged(rig):
    """생존 신호를 받은 적이 없으면 끊김 로그를 남기지 않는다."""
    rig.beating = False
    time.sleep(0.05)
    rig.ctl.hb_t = None
    rig.ctl._fms_log_lost()
    assert not [x for x in rig.log.lines if '생존 신호' in x]
