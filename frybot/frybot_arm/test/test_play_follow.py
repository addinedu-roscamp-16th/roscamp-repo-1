"""[추가 2026-12-23] 속도를 맞춘 재생(_play follow): 끝 자세에 닿고, 속도가 움직임을 따라가며, 끄면 예전과 같음."""
import threading

import pytest

from frybot_arm import cook_arm_driver as drv
from frybot_arm import team_motion
from frybot_arm.arms.aa85 import aa85_smooth


class _Rec(drv.FakeBackend):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.sent = []

    def stream_angles(self, q, v):
        self.sent.append((list(q), v))
        return super().stream_angles(q, v)


def _play(goal, scale=1.7, **hint):
    b = _Rec([0.0] * 6, 0.05)
    r = drv.JobRunner(b, dict(gripper=False, speed=20, tolerance_deg=3.0, move_timeout=5.0), threading.Lock())
    times, angles = aa85_smooth.plan([[0.0] * 6, goal], scale)
    seg = team_motion.Segment(times=times, angles=angles, grips=[], grip0=None, windows=[[0.0, times[-1]]],
                              hint=dict(speed=50, lead=0.12, hz=20, **hint))
    return r._play(seg, lambda: False, lambda *_: None), b.sent


def test_follow_reaches_goal_with_matched_speed():
    goal = [40.0, -20.0, 10.0, 0.0, 5.0, -30.0]
    reason, sent = _play(goal, follow=True)
    v = [s for _, s in sent]
    assert reason == 'OK' and sent[-1][0] == pytest.approx(goal, abs=0.02)
    assert drv.FOLLOW_SPEED[0] <= min(v) and max(v) < 50 and max(v) > v[0] and max(v) > v[-1]
    steps = [max(abs(a - b) for a, b in zip(p, q)) for (p, _), (q, _) in zip(sent, sent[1:-1])]
    assert min(steps) >= drv.FOLLOW_MIN_STEP_DEG - 0.02


def test_small_move_still_sends_goal():
    reason, sent = _play([0.6, 0.0, 0.0, 0.0, 0.0, 0.0], follow=True)
    assert reason == 'OK' and sent[-1][0][0] == pytest.approx(0.6)


def test_without_follow_is_unchanged():
    _, sent = _play([20.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert {v for _, v in sent} == {50}


@pytest.mark.parametrize('hold', [True, False])
def test_hold_does_not_skip_when_a_read_stalls(hold):
    """[추가 2026-12-23] 읽기가 0.5초 막혀도 hold 면 다음 자세로 건너뛰지 않음(주걱 넣기)."""
    import time
    b = _Rec([0.0] * 6, 0.05)
    n = [0]
    real = b.get_error_information

    def slow():
        n[0] += 1
        if n[0] == 3:
            time.sleep(0.5)
        return real()
    b.get_error_information = slow
    r = drv.JobRunner(b, dict(gripper=False, speed=20, tolerance_deg=3.0, move_timeout=5.0), threading.Lock())
    times, angles = aa85_smooth.plan([[0.0] * 6, [30.0] + [0.0] * 5], 1.0)
    seg = team_motion.Segment(times=times, angles=angles, grips=[], grip0=None, windows=[[0.0, times[-1]]],
                              hint=dict(speed=50, lead=0.12, hz=20, hold=hold))
    assert r._play(seg, lambda: False, lambda *_: None) == 'OK'
    jump = max(abs(q[0] - p[0]) for (p, _), (q, _) in zip(b.sent, b.sent[1:]))
    assert (jump < 4.0) if hold else (jump > 6.0)
