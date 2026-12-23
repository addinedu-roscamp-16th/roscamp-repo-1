"""조리대 도킹 자리에서 다시 dock 을 받을 때(작업 지시 72).

[수정 2026-12-17] 작업 지시 72: 신규. aruco_dock_counter.py 가 덧씌운 실제
do_search·flip_watch 를 가짜 로봇에 붙여 돌린다(ROS·카메라 불필요).

  python3 -m unittest discover -s tools/marker_dock/tests -v
"""
import os
import sys
import time
import types
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
try:
    import aruco_dock_counter as adc
except ImportError as e:  # 로봇용 모듈이 없는 PC
    raise unittest.SkipTest(f'aruco_dock_counter: {e}') from e


class Robot:
    """조리대에서 180도 돌아 도킹을 끝낸 로봇 대역."""

    def __init__(self):
        self.stop_dist, self.target = 0.03, adc.COUNTER_ID
        # [수정 2026-12-23] 작업 지시 98(T-157): 조리대 모드가 align_tol 도
        # 바꿔서 원본 노드에 있는 값을 대역에도 둠
        self.align_tol, self.shifts, self.offset = 0.025, 0, None
        self.state, self.odom = 'SETTLE', (0.0, 0.0, 0.0)
        self.cmd_v = self.cmd_w = self.front_offset = self.t_start = 0.0
        self.points, self.sweep, self.travelled = None, [], None
        self.cam_ok, self.lidar_lag = True, 0.0
        self.out, self.drives, self.timers, self.searched = [], [], [], 0
        self.start_pose, self.v_approach = (0.0, 0.0, 0.0), 0.05

    def finish(self, state, detail=''):
        """끝난 상태를 남긴다."""
        self.state = state
        self.out.append((state, detail))

    def do_undock(self, moved):
        """원래 출차(여기서는 쓰지 않음)."""

    def do_search(self):
        """원래 마커 찾기에 닿은 횟수."""
        self.searched += 1

    def drive(self, v, w, in_place=False):
        """속도 명령을 남긴다."""
        self.cmd_w = w
        self.drives.append((v, w))

    def wall(self, _):
        """앞 벽까지 20 cm."""
        return 0.0, 0.20

    def front_blocked(self):
        """앞은 비어 있음."""
        return False

    def set_state(self, state, _=''):
        """상태만 바꾼다."""
        self.state = state

    def create_timer(self, _, fn):
        """타이머 함수를 모은다."""
        self.timers.append(fn)

    def get_logger(self):
        """기록은 보지 않는다."""
        return types.SimpleNamespace(info=lambda m: None,
                                     warn=lambda m: None,
                                     error=lambda m: None)


class RedockTest(unittest.TestCase):
    """도킹 자리에서 벗어난 거리와 다음 dock."""

    def setUp(self):
        """도킹과 회전을 끝낸 상태로 만든다."""
        self.bot = Robot()
        mod = types.SimpleNamespace(build_node=lambda: self.bot,
                                    fit_wall=lambda *a, **k: (0.0, 0.20))
        for p in (mock.patch.object(adc, 'warn_global_topics',
                                    lambda n: None),
                  mock.patch.object(adc, 'IDLE_SAVE', False)):
            p.start()
            self.addCleanup(p.stop)
        adc.install(mod)
        mod.build_node()
        self.bot.finish('DONE')
        flip, self.watch = self.bot.timers[:2]
        yaw = 0.0
        for _ in range(400):  # 실제 회전 논리로 180도 돎
            if self.bot.state != 'FLIP':
                break
            yaw = adc.wrap(yaw + 0.05)
            self.bot.odom = (0.0, 0.0, yaw)
            flip()
            if self.bot.drives and self.bot.drives[-1] == (0.0, 0.0):
                time.sleep(0.02)
        self.assertEqual(self.bot.state, 'DONE')

    def dock(self):
        """새 dock 명령을 한 번 처리한다."""
        self.bot.t_start = time.monotonic()
        self.bot.state, n = 'SEARCH', len(self.bot.out)
        self.bot.drives.clear()
        self.bot.do_search()
        return self.bot.out[n:]

    def go(self, x, y=0.0):
        """로봇을 옮기고 감시 타이머를 한 번 부른다."""
        self.bot.odom = (x, y, self.bot.odom[2])
        self.watch()

    def test_docked_robot_does_not_dock_again(self):
        """도킹 자리(몇 cm 밀려도)에서 또 dock 이 오면 움직이지 않는다."""
        for x in (0.0, 0.05, 0.13, 0.19):
            self.go(x)
            (state, why), = self.dock()
            self.assertEqual(state, 'FAIL')
            self.assertIn('이미 조리대에 도킹함', why)
            self.assertTrue(all(d == (0.0, 0.0) for d in self.bot.drives))

    def test_robot_that_left_may_dock_again(self):
        """N1(28 cm)·A1(35 cm)까지만 나갔다 D1_IN 으로 와도 다시 도킹한다."""
        self.go(0.13)
        self.go(0.278)
        self.go(0.13)
        self.assertFalse([o for o in self.dock() if '이미' in o[1]])

    def test_limit_is_20_cm(self):
        """기준은 20 cm 하나다."""
        self.assertAlmostEqual(adc.COUNTER_REDOCK, 0.20)
        self.assertFalse(adc.left_dock((0.20, 0.0, 0.0), (0.0, 0.0)))
        self.assertTrue(adc.left_dock((0.21, 0.0, 0.0), (0.0, 0.0)))
        self.assertFalse(adc.left_dock(None, (0.0, 0.0)))


if __name__ == '__main__':
    unittest.main()
