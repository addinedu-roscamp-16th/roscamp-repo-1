"""[신규 2026-12-22] aab4 재생 중 보드가 답하지 않을 때: 제한된 다시 읽기, 멈췄다 이어 가기.

가짜 팔로 실제 JobRunner._play 와 aab4_motions._stream 을 돌린다. SDK 가 막히는
시간(실물 약 1.5초)도 흉내 낸다.
"""
import time
from pathlib import Path

import numpy as np
import pytest

from frybot_arm import cook_arm_driver as driver, team_motion as tm
from frybot_arm.arms.aab4 import aab4_motions as m

CONFIG = Path(__file__).resolve().parents[1] / 'config'


@pytest.fixture(autouse=True)
def _team_settings(monkeypatch, tmp_path):
    monkeypatch.setenv(m.WOK_DIR_ENV, str(tmp_path))
    monkeypatch.setattr(m, '_share', lambda rel: CONFIG.parent / rel)
    monkeypatch.setattr(Path, 'home', classmethod(lambda cls: tmp_path / 'home'))


class Arm(driver.FakeBackend):
    """바로 따라가는 가짜 팔. plan: 재생 중 오류 읽기 차례 → (걸리는 초, 값)."""

    def __init__(self, start, plan, drift=0.0):
        super().__init__(start, 0.0)
        self.plan, self.drift, self.reads, self.sent, self.stops = dict(plan), drift, 0, [], 0

    def get_error_information(self):
        if not self.sent:
            return 0
        self.reads += 1
        sec, code = self.plan.get(self.reads, self.plan.get('all', (0., 0)))
        time.sleep(sec)
        if self.reads in self.plan and self.drift:
            self._from = self._to = [v + self.drift for v in self._to]
        return code

    def stream_angles(self, q, speed):
        self.sent.append((time.monotonic(), list(q)))
        return super().stream_angles(q, speed)

    def stop(self):
        self.stops += 1
        return super().stop()


def play(plan, canceled=lambda: False, drift=0.0, go=None):
    seg = m.toss_segment(1 / 3, CONFIG / 'motions/wok_9.json', 1, m.DIGEST)
    arm = Arm(seg.angles[0], plan, drift)
    r = driver.JobRunner(arm, driver.load_arm_config(str(CONFIG / 'cook_arm_poses.yaml'), 'cook_arm_b'))
    reason = go(r) if go else m.toss_play(r, canceled, lambda *_: None, seg)
    assert r.play_hold == 0.0 and arm.get_error_information.__self__ is arm   # 원래대로
    return reason, arm, seg


def step_max(arm):
    a = np.array([q for _, q in arm.sent])
    return np.abs(np.diff(a, axis=0)).max()


def longest_gap(arm):
    return max(np.diff([t for t, _ in arm.sent]))


@pytest.mark.parametrize('plan', [{2: (.5, -1)}, {2: (1.5, -1), 3: (.6, -1)}, {2: (.5, 0)}],
                         ids=['once', 'twice_long', 'late_but_read'])
def test_no_answer_then_ok_continues_without_jump(plan):
    base = play({})
    reason, arm, seg = play(plan)
    assert base[0] == reason == 'OK' and longest_gap(arm) > .45
    one = max(np.abs(np.subtract(tm.angle_at(seg.times, seg.angles, t + .07),
                                 tm.angle_at(seg.times, seg.angles, t))).max()
              for t in np.arange(0, seg.duration, .01))
    assert step_max(arm) <= one                      # 막힌 시간만큼 건너뛰지 않음
    jump = max(np.abs(np.subtract(tm.angle_at(seg.times, seg.angles, t + .5),
                                  tm.angle_at(seg.times, seg.angles, t))).max()
               for t in np.arange(0, seg.duration, .01))
    assert jump > 2 * one                            # 이 시험이 건너뜀을 가려낼 수 있음


def test_never_answers_stops_and_fails(monkeypatch):
    monkeypatch.setattr(m, 'READ_AGAIN_SEC', 1.0)
    began = time.monotonic()
    reason, arm, _ = play({'all': (.3, -1)})
    assert reason.startswith('STATE_UNCONFIRMED error=-1') and arm.stops
    assert arm.reads <= 5 and time.monotonic() - began < 4


def test_limits_are_bounded():
    clock = []
    read = m._read_again(lambda: clock.append(1) or None, lambda: False)
    assert read() is None and len(clock) == m.READ_AGAIN_MAX == 6 and m.READ_AGAIN_SEC == 8.0


@pytest.mark.parametrize('code', [1, 6, 16, 19, 32, 34])
def test_real_error_stops_at_first_read(code):
    reason, arm, _ = play({'all': (0., code)})
    assert f'error={code}' in reason and arm.reads == 1 and arm.stops


def test_real_error_after_no_answer_stops():
    reason, arm, _ = play({1: (.2, -1), 'all': (0., 17)})
    assert reason.startswith('COLLISION_PROTECTION') and arm.reads == 2 and arm.stops


def test_cancel_while_reading_again():
    flag = []

    class Plan(dict):
        def get(self, k, d=None):
            if k == 2:
                flag.append(1)
            return (.2, -1)
    seg = m.toss_segment(1 / 3, CONFIG / 'motions/wok_9.json', 1, m.DIGEST)
    arm = Arm(seg.angles[0], {})
    arm.plan = Plan()
    r = driver.JobRunner(arm, driver.load_arm_config(str(CONFIG / 'cook_arm_poses.yaml'), 'cook_arm_b'))
    assert m.toss_play(r, lambda: bool(flag), lambda *_: None, seg) == 'CANCELED'
    assert arm.reads == 2 and arm.stops


def test_arm_moved_while_silent_does_not_continue():
    reason, arm, _ = play({2: (1.2, -1), 3: (0., 0)}, drift=8.0)
    assert reason.startswith('RESUME_MISMATCH') and arm.stops


@pytest.mark.parametrize('name,start', [('wok_to_plate', m.WOK_STANDBY), ('wok_return', m.POSE_56)])
def test_pour_and_return_use_same_path(name, start):
    def go(r):
        r.b._from = r.b._to = list(start)
        return m.TRACKS[name](r, lambda: False, lambda *_: None)
    reason, arm, _ = play({2: (.5, -1)}, go=go)
    assert reason == 'OK' and step_max(arm) < 5 and longest_gap(arm) > .45


def test_other_arms_keep_old_behaviour():
    seg = m.toss_segment(1 / 3, CONFIG / 'motions/wok_9.json', 1, m.DIGEST)
    arm = Arm(seg.angles[0], {2: (.5, 0)})
    r = driver.JobRunner(arm, driver.load_arm_config(str(CONFIG / 'cook_arm_poses.yaml'), 'cook_arm_b'))
    assert r.play_hold == 0.0
    r._play(seg, lambda: False, lambda *_: None)
    assert arm.sent[-1][0] - arm.sent[0][0] < seg.duration + .3    # 예전처럼 시간을 따라잡음
