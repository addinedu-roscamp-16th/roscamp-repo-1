"""aa85 ARM_OFFLINE(전송 직후 첫 관절 조회 지연) 수정 시험.

[수정 2026-12-21] 신규. 12-19 aa85 HOME 에서 이동 전송 직후 첫 관절 조회가
0.528 s 걸려 0.5 s 기한(ANGLE_READ_SEC)을 넘었고 ARM_OFFLINE 으로 멈췄다
(ai_notes/results/2026-12-19/codex_angle_read.md). Codex 검토안 b: 고른 aa85 동작만
첫 조회를 50 ms 늦추고, 첫 조회 기한(전송 + 0.5 s)·도착 판정·자세 제한은 그대로 둔다.
가짜 팔은 '전송 직후 곧바로 읽으면 0.528 s 걸림'을 흉내 낸다. 실제 SDK 원인은
확인 못 함이라, 이 시험은 수정이 의도대로 적용되는지만 본다.
"""
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from frybot_arm.arms.aa85 import aa85_motions  # noqa: E402
from frybot_arm.cook_arm_driver import ANGLE_READ_SEC  # noqa: E402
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


def test_late_but_valid_read_is_ok():
    """[수정 2026-12-21] 지연 없음: 전송 직후 0.528 s 조회라도 맞는 각도가 오면 OK, 늦은 읽기로 기록.

    전에는 ARM_OFFLINE 이었음. 원인: SDK(pymycobot 4.0.7) 가 응답을 0.5 s 기다렸다 다시 보내
    맞는 각도를 돌려줬는데 기한(ANGLE_READ_SEC 0.5 s)과 같아 넘김(read_latency_*.md).
    """
    runner, fake = _runner()
    assert runner._settle(_target(), lambda: False, 20) == 'OK'
    assert ('stop',) not in fake.log
    rows = [x for x in runner.trace if x.get('late_reads')]
    assert rows and rows[0]['late_samples'][0]['late'] is True
    assert rows[0]['late_samples'][0]['sdk_sec'] >= SLOW - 0.01


def test_delay_avoids_busy_window():
    """첫 조회를 50 ms 늦추면 같은 가짜 팔에서 OK."""
    runner, fake = _runner()
    r = runner._settle(_target(), lambda: False, 20,
                       first_read_delay=joint_motion.FIRST_READ_DELAY_SEC)
    assert r == 'OK' and ('stop',) not in fake.log
    rows = [x for x in runner.trace if x.get('stage') == 'moveJ']
    assert rows and rows[-1]['first_read_delay_s'] == joint_motion.FIRST_READ_DELAY_SEC


def test_first_read_budget_still_from_send():
    """기한은 전송 기준 0.5 s 그대로: 지연 뒤 0.48 s 걸리면 기한을 넘기지만,
    [수정 2026-12-21] 맞는 각도가 오면 늦은 읽기로 받아 OK(전에는 ARM_OFFLINE)."""
    runner, fake = _runner(slow=0.48, always=True)
    r = runner._settle(_target(), lambda: False, 20,
                       first_read_delay=joint_motion.FIRST_READ_DELAY_SEC)
    assert r == 'OK'
    assert any(x.get('late_reads') for x in runner.trace)


def test_no_reply_still_arm_offline():
    """[수정 2026-12-21] 응답이 없으면(SDK 3번 모두 실패 → None) 지금처럼 ARM_OFFLINE, 팔 정지."""
    runner, fake = _runner(slow=0.0)
    send = fake.send_angles
    gone = {'v': False}

    def send_angles(*a, **k):
        gone['v'] = True
        return send(*a, **k)
    get = fake.get_angles

    def get_angles():
        if gone['v']:
            time.sleep(0.3)
            return None
        return get()
    fake.send_angles, fake.get_angles = send_angles, get_angles
    assert runner._settle(_target(), lambda: False, 20) == 'ARM_OFFLINE'
    assert ('stop',) in fake.log


def test_lock_held_by_publisher_retry_waits():
    """[수정 2026-12-21] 발행 스레드가 잠금을 쥔 채 SDK 재시도(0.53 s) 중이어도 조회 기한 + SDK_READ_WAIT_SEC
    까지 기다렸다 읽어 맞는 각도를 받음. 잠금 대기 시간은 lock_wait_sec 로 남음."""
    import threading
    runner, fake = _runner(busy=0.0)
    held = threading.Event()

    def hold():
        with runner.lock:
            held.set()
            time.sleep(0.53)
    threading.Thread(target=hold, daemon=True).start()
    assert held.wait(1.0)
    sample = {}
    a = runner.read_angles(sample=sample, deadline=time.monotonic() + ANGLE_READ_SEC,
                           accept_by=float('inf'))
    assert a is not None and sample['lock_wait_sec'] >= 0.45 and 'sdk_sec' in sample

def test_default_settle_unchanged():
    """지연 인자를 주지 않으면 기존과 같이 바로 조회(느리지 않은 팔은 OK)."""
    runner, fake = _runner(busy=0.0)
    assert runner._settle(_target(), lambda: False, 20) == 'OK'
    rows = [x for x in runner.trace if x.get('stage') == 'moveJ']
    assert 'first_read_delay_s' not in rows[-1]




@pytest.mark.parametrize('arm,name,expect', [
    ('cook_arm_a', 'home', True),
    ('cook_arm_b', 'home', False),
])
def test_execute_passes_delay_only_for_selected(monkeypatch, arm, name, expect):
    """execute 는 고른 (팔, 동작)에서만 first_read_delay 를 넘긴다."""
    runner, _ = _runner(busy=0.0)
    seen = []

    def spy(target, canceled, speed, **kw):
        seen.append(kw)
        return 'OK'
    monkeypatch.setattr(runner, '_settle', spy)
    monkeypatch.setattr(runner, 'grip_step', lambda *a, **k: 'OK')
    monkeypatch.setattr(joint_motion, 'check_ready', lambda r: '')
    if arm != 'cook_arm_a':
        monkeypatch.setattr(joint_motion, 'jobs_for',
                            lambda a: aa85_motions.JOBS)
    joint_motion.execute(runner, arm, name, lambda: False, lambda *_: None, 40)
    assert seen, 'moveJ 가 없음'
    assert all(('first_read_delay' in kw) == expect for kw in seen)


def test_execute_home_ok_with_busy_arm():
    """aa85 HOME 전체: 전송 직후 느린 팔에서도 OK([수정 2026-12-21] 지연 없이 늦은 읽기 받아들임)."""
    runner, fake = _runner()
    r = joint_motion.execute(runner, 'cook_arm_a', 'home', lambda: False,
                             lambda *_: None, 40)
    assert r == 'OK', r
    assert ANGLE_READ_SEC == 0.5


# ---- [수정 2026-12-21] 궤적 재생(_play) 끝 도착 조회: aa85 C0001 PICK_PLATE slot1_up12 ----

def test_wait_reproduces_c0001_without_delay():
    """도착 대기(_wait)가 전송 직후 0.5217 s 조회(C0001, 팔은 이미 목표).
    [수정 2026-12-21] 전에는 ARM_OFFLINE. 이제 맞는 각도라 늦은 읽기로 받아 OK."""
    runner, fake = _runner(slow=0.5217)
    fake.send_angles(_target(), 20)
    fake._from = fake._to = _target()
    assert runner._wait(_target(), lambda: False) == 'OK'
    assert any(x.get('late_reads') for x in runner.trace)


def test_wait_delay_avoids_busy_window():
    runner, fake = _runner(slow=0.5217)
    fake.send_angles(_target(), 20)
    fake._from = fake._to = _target()
    r = runner._wait(_target(), lambda: False,
                     first_read_delay=joint_motion.FIRST_READ_DELAY_SEC)
    assert r == 'OK'
    row = [x for x in runner.trace if x.get('stage') == 'arrival'][-1]
    assert row['first_read_delay_s'] == joint_motion.FIRST_READ_DELAY_SEC


def test_wait_budget_still_from_call():
    """지연 뒤에도 늘 0.48 s 면 첫 표본 기한(호출 + 0.5 s)을 넘김.
    [수정 2026-12-21] 전에는 ARM_OFFLINE. 이제 맞는 각도면 늦은 읽기로 받아 ARM_OFFLINE 이 아님."""
    runner, fake = _runner(slow=0.48, always=True)
    fake.send_angles(_target(), 20)
    assert runner._wait(_target(), lambda: False,
                        first_read_delay=joint_motion.FIRST_READ_DELAY_SEC) != 'ARM_OFFLINE'
    assert any(x.get('late_reads') for x in runner.trace)


def test_play_passes_runner_delay(monkeypatch):
    """_play 끝 도착 대기는 runner.play_first_read_delay 를 넘김(기본 0)."""
    from frybot_arm import team_motion
    runner, fake = _runner(busy=0.0)
    seen = []
    monkeypatch.setattr(runner, '_wait', lambda tgt, c, timeout=None, *, first_read_delay=0.0:
                        seen.append(first_read_delay) or 'OK')
    seg = team_motion.Segment(times=[0.0, 0.05], angles=[list(FAR), list(FAR)], grips=[],
                              grip0=None, windows=[[0.0, 0.05]],
                              hint=dict(team_motion.DEFAULT_HINT))
    assert runner._play(seg, lambda: False, lambda *_: None) == 'OK'
    runner.play_first_read_delay = joint_motion.FIRST_READ_DELAY_SEC
    assert runner._play(seg, lambda: False, lambda *_: None) == 'OK'
    assert seen == [0.0, joint_motion.FIRST_READ_DELAY_SEC]




# ---- [수정 2026-12-21] C0002 MOVE_FOOD_PLATE POSE_3: 발행 스레드가 지연 중 잠금을 잡음 ----

def test_publisher_does_not_take_serial_during_first_read():
    """지연·첫 표본 동안 js_angles 는 시리얼을 읽지 않고(None), 끝나면 다시 읽음."""
    import threading
    runner, fake = _runner(busy=0.0)
    runner.lock = threading.Lock()
    calls = []
    get = fake.get_angles

    def counted():
        calls.append(threading.current_thread().name)
        return get()
    fake.get_angles = counted
    fake.send_angles(_target(), 20)
    fake._from = fake._to = _target()
    runner.last_t = 0.0          # 캐시 오래됨(발행이 시리얼을 읽으려 함)
    seen = []

    def publisher():
        end = time.monotonic() + 0.04
        while time.monotonic() < end:
            seen.append(runner.js_angles())
            time.sleep(0.005)
    t = threading.Thread(target=publisher, name='js')
    runner.js_hold_until = time.monotonic() + 0.5
    t.start()
    t.join()
    assert seen and all(v is None for v in seen)
    assert 'js' not in calls
    runner.js_hold_until = 0.0
    runner.last_t = 0.0
    assert runner.js_angles() is not None and calls[-1] == 'MainThread'


def test_wait_sets_and_clears_publisher_hold():
    runner, fake = _runner(busy=0.0)
    fake.send_angles(_target(), 20)
    fake._from = fake._to = _target()
    held = []
    real = runner.motion_angles

    def spy(*a, **k):
        held.append(runner.js_hold_until > time.monotonic())
        return real(*a, **k)
    runner.motion_angles = spy
    assert runner._wait(_target(), lambda: False,
                        first_read_delay=joint_motion.FIRST_READ_DELAY_SEC) == 'OK'
    assert held[0] is True and runner.js_hold_until == 0.0


def test_settle_sets_and_clears_publisher_hold():
    """전송 뒤 첫 'moving' 표본만 막힌 상태에서 읽고, 그 뒤·끝에는 풀림(전송 전 조회는 무관)."""
    runner, fake = _runner()
    held = []
    real = runner.motion_angles

    def spy(row, phase, *a, **k):
        held.append((phase, runner.js_hold_until > time.monotonic()))
        return real(row, phase, *a, **k)
    runner.motion_angles = spy
    assert runner._settle(_target(), lambda: False, 20,
                          first_read_delay=joint_motion.FIRST_READ_DELAY_SEC) == 'OK'
    moving = [h for p, h in held if p == 'moving']
    assert moving[0] is True and not any(moving[1:])
    assert runner.js_hold_until == 0.0


def test_no_delay_no_hold():
    runner, fake = _runner(busy=0.0)
    assert runner._settle(_target(), lambda: False, 20) == 'OK'
    assert runner.js_hold_until == 0.0


# ---- [수정 2026-12-21] aa85 공통: 모든 _settle 첫 조회 지연, _wait 멈춤 재전송 ----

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
    assert len(sends) == 2 and sends[1] == target      # 목표 너머가 아닌 같은 목표
    row = [r for r in runner.trace if r.get('stage') == 'arrival'][-1]
    assert row['stall_short_deg'][0] < 0 and 'stall_resent_at' in row


def test_wait_resends_only_once_then_timeout():
    runner, fake, target, sends = _stall_runner()
    fake.send_angles(target, 20)
    fake.send_angles = lambda t, s, *a, **k: sends.append(list(t))   # 다시 보내도 안 감
    assert runner._wait(target, lambda: False, timeout=3.0) == 'ARM_TIMEOUT'
    assert len(sends) == 2


def test_no_stall_resend_when_flag_off():
    runner, fake, target, sends = _stall_runner()
    runner.stall_resend = False
    fake.send_angles(target, 20)
    assert runner._wait(target, lambda: False, timeout=2.0) == 'ARM_TIMEOUT'
    assert len(sends) == 1


def test_settle_uses_arm_default_delay():
    """aa85 는 동작 목록 밖(TOOL_STEP 등)의 _settle 도 첫 조회를 늦춤(0.538 s ARM_OFFLINE)."""
    runner, fake = _runner()
    runner.settle_first_read_delay = joint_motion.FIRST_READ_DELAY_SEC
    assert runner._settle(_target(), lambda: False, 20) == 'OK'
    row = [r for r in runner.trace if r.get('stage') == 'moveJ'][-1]
    assert row.get('first_read_delay_s') == joint_motion.FIRST_READ_DELAY_SEC


def test_selected_jobs_are_aa85_job_path_only():
    """고른 동작은 aa85 일반 JOB 경로 세 개뿐이고, 모두 실제 JOBS 에 있음."""
    sel = joint_motion.FIRST_READ_DELAY_JOBS
    assert sel == {('cook_arm_a', n) for n in
                   ('home', 'serve_rice', 'cell_return')}   # [수정 2026-12-22] place_turner 는 TRACKS
    for _, name in sel:
        assert name in aa85_motions.JOBS and name not in aa85_motions.TRACKS


def test_only_aa85_gets_play_delay():
    from frybot_arm.cook_arm_driver import PLAY_FIRST_READ_DELAY_ARMS
    assert PLAY_FIRST_READ_DELAY_ARMS == ('cook_arm_a',)


def test_node_flags_only_aa85():
    from frybot_arm import cook_arm_driver as d
    assert d.STALL_RESEND_ARMS == ('cook_arm_a',)
    assert 'cook_arm_b' not in d.STALL_RESEND_ARMS and 'jetcobot_aa1f' not in d.STALL_RESEND_ARMS
