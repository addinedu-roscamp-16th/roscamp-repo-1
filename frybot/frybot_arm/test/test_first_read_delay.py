"""이동 중 관절 조회가 느리거나 응답이 없을 때의 시험.

[수정 2026-12-23] 결정 11: 0.5초 읽기 제한(ANGLE_READ_SEC)과 첫 조회 지연, 늦은 읽기 예외를
없애고 팀 원래 방식(이동 제한 시간까지 계속 다시 읽음)으로 돌림. 오류 코드·취소로 멈추는 것은 그대로.
"""
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm.arms.aa85 import aa85_motions  # noqa: E402
from frybot_arm.cook_arm_driver import ARM_FLAGS, FOLLOW_HOLD_SEC  # noqa: E402
from frybot_arm.cook_arm_driver import FakeBackend  # noqa: E402
from frybot_arm.cook_arm_driver import JobRunner  # noqa: E402
from frybot_arm.cook_arm_driver import load_arm_config  # noqa: E402
from frybot_arm.core import joint_motion  # noqa: E402

POSES = os.path.join(os.path.dirname(__file__), '..', 'config',
                     'cook_arm_poses.yaml')
FAR = [-41.13, -60.55, -73.56, 60.38, 7.03, -51.06]   # 2026-12-14 aa85 실측
SLOW = 0.528          # 12-19 HOME 첫 moving 표본(초)
BUSY_AFTER_SEND = 0.03  # 전송 뒤 이 시간 안의 조회는 느림(가정)


def _runner(busy=BUSY_AFTER_SEND, slow=SLOW, always=False):
    """전송 직후 조회가 느린 가짜 팔을 쓰는 aa85 JobRunner.

    Args:
        busy: 전송 뒤 이 시간(초) 안에 들어온 조회는 slow 초 걸림.
        slow: 느린 조회 시간(초).
        always: True 면 전송 뒤 모든 조회가 slow 초(지연으로 못 피하는 경우).
    """
    cfg = load_arm_config(POSES, 'cook_arm_a')
    fake = FakeBackend(cfg['base'], 0.05)
    fake._from = fake._to = list(FAR)
    runner = JobRunner(fake, cfg)
    runner.trace = []
    sent = {'t': None}
    send, get = fake.send_angles, fake.get_angles

    def send_angles(*a, **k):
        sent['t'] = time.monotonic()
        return send(*a, **k)

    def get_angles():
        t = sent['t']
        if t is not None and (always or time.monotonic() - t < busy):
            time.sleep(slow)
        return get()
    fake.send_angles, fake.get_angles = send_angles, get_angles
    return runner, fake


def _target():
    t = list(FAR)
    t[0] += 10
    return t


def test_slow_read_is_ok():
    """전송 직후 0.528 s 걸린 조회도 맞는 각도면 그대로 씀."""
    runner, fake = _runner()
    assert runner._settle(_target(), lambda: False, 20) == 'OK'
    assert ('stop',) not in fake.log


def _mute(fake, seconds, code=0):
    """전송 뒤 seconds 초 동안 관절값을 못 읽는 팔(오류 코드는 code)."""
    send, get, sent = fake.send_angles, fake.get_angles, {}

    def send_angles(*a, **k):
        sent['t'] = time.monotonic()
        fake.error_code = code
        return send(*a, **k)

    def get_angles():
        if 't' in sent and time.monotonic() - sent['t'] < seconds:
            time.sleep(0.05)
            return None
        return get()
    fake.send_angles, fake.get_angles = send_angles, get_angles


def test_no_reply_for_a_while_keeps_reading():
    """응답이 1.2초 끊겨도(전에는 0.5초에 ARM_OFFLINE) 계속 읽어 도착하면 OK."""
    runner, fake = _runner(busy=0.0)
    _mute(fake, 1.2)
    assert runner._settle(_target(), lambda: False, 20) == 'OK'
    assert ('stop',) not in fake.log


@pytest.mark.parametrize('how', ['_settle', '_wait'])
def test_no_reply_ends_at_move_timeout(how):
    """끝내 못 읽으면 이동 제한 시간에 멈춤. 끝없이 막히지 않음."""
    runner, fake = _runner(busy=0.0)
    runner.cfg['move_timeout'] = 1.0
    _mute(fake, 99.0)
    t = time.monotonic()
    if how == '_settle':
        why = runner._settle(_target(), lambda: False, 20)
    else:
        fake.send_angles(_target(), 20)
        why = runner._wait(_target(), lambda: False)
    assert why == 'ARM_TIMEOUT' and time.monotonic() - t < 2.0
    assert ('stop',) in fake.log


def test_error_code_stops_while_not_reading():
    """관절값을 못 읽는 동안에도 충돌 보호 코드는 바로 멈춤."""
    runner, fake = _runner(busy=0.0)
    _mute(fake, 99.0, code=16)
    t = time.monotonic()
    assert runner._settle(_target(), lambda: False, 20).startswith('COLLISION_PROTECTION')
    assert time.monotonic() - t < 1.0 and ('stop',) in fake.log


def test_cancel_stops_while_not_reading():
    runner, fake = _runner(busy=0.0)
    _mute(fake, 99.0)
    t = time.monotonic()
    assert runner._settle(_target(), lambda: time.monotonic() - t > 0.4, 20) == 'CANCELED'
    assert time.monotonic() - t < 1.0 and ('stop',) in fake.log


def test_lock_held_past_deadline_gives_up():
    """다른 스레드가 잠금을 놓지 않아도 제한 시간에 끝남."""
    runner, _ = _runner(busy=0.0)
    runner.lock.acquire()
    row = {}
    a, why = runner.motion_angles(row, 'moving', lambda: False, time.monotonic() + 0.3)
    assert a is None and why == 'ARM_TIMEOUT' and row['read_timeout'] == 'moving'


def test_before_move_two_reads_then_offline():
    """이동 전에는 두 번만 읽고 ARM_OFFLINE. 이동 명령은 나가지 않음."""
    runner, fake = _runner(busy=0.0)
    fake.get_angles = lambda: None
    assert runner._settle(_target(), lambda: False, 20) == 'ARM_OFFLINE'
    assert not any(x[0] == 'send_angles' for x in fake.log)


def test_execute_home_ok_with_busy_arm():
    """aa85 HOME 전체: 전송 직후 느린 팔에서도 OK."""
    runner, fake = _runner()
    assert joint_motion.execute(runner, 'cook_arm_a', 'home', lambda: False,
                                lambda *_: None, 40) == 'OK'


def test_wait_slow_read_is_ok():
    """aa85 C0001 PICK_PLATE slot1_up12: 도착 첫 조회 0.5217 s, 팔은 이미 목표."""
    runner, fake = _runner(slow=0.5217)
    fake.send_angles(_target(), 20)
    fake._from = fake._to = _target()
    assert runner._wait(_target(), lambda: False) == 'OK'


# ---- [수정 2026-12-21] _wait 멈춤 재전송 ----

def _stall_runner(short_deg=4.48):
    """첫 전송에서는 J1 이 short_deg 모자란 자리에 서고, 다시 보내면 목표까지 가는 가짜 팔."""
    runner, fake = _runner(busy=0.0)
    runner.stall_resend = True
    target = list(aa85_motions.POSE_1)
    stop = list(target)
    stop[0] += short_deg
    sends = []
    send = fake.send_angles

    def send_angles(t, speed, *a, **k):
        sends.append(list(t))
        if len(sends) == 1:
            fake._from = fake._to = list(stop)   # 바로 short 자리에 섬
            return None
        return send(t, speed, *a, **k)
    fake.send_angles = send_angles
    return runner, fake, target, sends


def test_wait_resends_once_when_stalled_short():
    """C0005 plate_obs: J1 4.48° 모자란 채 섬 → 같은 끝 자세 1번 다시 보내 OK."""
    runner, fake, target, sends = _stall_runner()
    fake.send_angles(target, 20)                       # _play 끝 자세 전송 흉내
    assert runner._wait(target, lambda: False, timeout=6.0) == 'OK'
    # [수정 2026-12-24] 선 자리를 먼저 보내고 같은 목표를 다시 보냄(목표 너머가 아님)
    assert len(sends) == 3 and sends[2] == target
    row = [r for r in runner.trace if r.get('stage') == 'arrival'][-1]
    assert row['stall_short_deg'][0] < 0 and 'stall_resent_at' in row


def test_wait_resends_only_once_then_timeout():
    runner, fake, target, sends = _stall_runner()
    fake.send_angles(target, 20)
    fake.send_angles = lambda t, s, *a, **k: sends.append(list(t))   # 다시 보내도 안 감
    assert runner._wait(target, lambda: False, timeout=3.0) == 'ARM_TIMEOUT'
    assert len(sends) == 3   # [수정 2026-12-24] 처음 + 선 자리 + 목표 한 번씩


def test_no_stall_resend_when_flag_off():
    runner, fake, target, sends = _stall_runner()
    runner.stall_resend = False
    fake.send_angles(target, 20)
    assert runner._wait(target, lambda: False, timeout=2.0) == 'ARM_TIMEOUT'
    assert len(sends) == 1


def test_arm_flags_from_poses_file():
    """[수정 2026-12-23] 팔별 성질은 자세 파일에서. 값은 전의 팔 이름 목록과 같음."""
    on = {arm: {k for k in ARM_FLAGS if load_arm_config(POSES, arm)[k]}
          for arm in ('cook_arm_a', 'cook_arm_b', 'jetcobot_aa1f')}
    assert on == {'cook_arm_a': {'stop_confirm', 'stall_resend', 'cartesian_jobs', 'play_hold'},
                  'cook_arm_b': {'resend_no_start', 'skip_arrived'},
                  'jetcobot_aa1f': {'resend_no_start', 'stall_resend'}}
    r = JobRunner(None, load_arm_config(POSES, 'cook_arm_a'))
    assert (r.stop_confirm, r.stall_resend, r.resend_no_start) == (True, True, False)
    assert r.play_hold == FOLLOW_HOLD_SEC
