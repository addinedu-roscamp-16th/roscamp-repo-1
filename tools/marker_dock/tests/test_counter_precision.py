"""조리대 도킹 정밀도: 좌우 허용과 180도 회전 마무리(작업 지시 98, T-157).

[수정 2026-12-23] 작업 지시 98(T-157): 신규. aruco_dock_counter.py 의 실제
make_flip·install 을 가짜 로봇에 붙여 돌린다(ROS·카메라 불필요, 가짜 시계).
바퀴 모형: 원본 drive 의 가속 한도(2.0 rad/s^2, 20 Hz)와 in_place 최소
속도를 그대로 따르고, 명령은 0.15초 늦게 먹으며 0.12 rad/s 미만에는 돌지
않는다.

  python3 -m unittest discover -s tools/marker_dock/tests -v
"""
import collections
import math
import os
import re
import sys
import time
import types
import unittest
from unittest import mock

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
try:
    import aruco_dock_counter as adc
except ImportError as e:  # 로봇용 모듈이 없는 PC
    raise unittest.SkipTest(f'aruco_dock_counter: {e}') from e

DT = 0.05
DONE_RE = re.compile(
    r'^(?P<detail>.*) flip=(?P<flip>-?\d+\.\d) rear_gap=(?P<gap>\d+\.\d|\?)'
    r' rear_angle=(?P<angle>-?\d+\.\d|\?)'
    r'(?: rear_skip=(?P<skip>angle|gap))? drift=(?P<drift>\d+\.\d)$')
DETAIL = 'gap=14.0 angle=0.1 offset=0.2'
WALL_X = 0.184    # 회전 뒤 뒤쪽(조리대) 벽: 중심에서 14 + 4.4 cm


class Clock:
    """가짜 시계(time.monotonic 대신)."""

    def __init__(self):
        """1000초에서 시작."""
        self.t = 1000.0

    def __call__(self):
        """지금 시각."""
        return self.t


class Bot:
    """바퀴가 늦게·약한 명령엔 안 도는 가짜 로봇(원본 drive 그대로)."""

    def __init__(self, clock, dead=0.12, lag=0.15):
        """조리대 앞에서 SETTLE 을 끝낸 상태."""
        self.clock, self.dead = clock, dead
        self.queue = collections.deque([0.0] * round(lag / DT))
        self.stop_dist, self.target = 0.03, adc.COUNTER_ID
        self.align_tol, self.shifts, self.offset = 0.025, 0, None
        self.state, self.odom = 'SETTLE', (0.0, 0.0, 0.0)
        self.cmd_v = self.cmd_w = self.front_offset = self.t_start = 0.0
        self.w_min, self.w_max, self.accel_ang = 0.15, 0.5, 2.0
        self.points, self.scan_t = None, 0.0
        self.sweep, self.travelled = [], None
        self.cam_ok, self.lidar_lag = True, 0.0
        self.out, self.drives, self.timers = [], [], []
        self.start_pose, self.v_approach = (0.0, 0.0, 0.0), 0.05
        self.wall_tilt = None          # 뒤 벽 기울기[rad]. None 이면 벽 없음
        self.yaws = collections.deque([0.0] * 4)   # LiDAR 지연 0.2초

    def finish(self, state, detail=''):
        """원본 finish: 끝난 상태를 남기고 FAIL 이면 명령을 0 으로."""
        if state == 'FAIL':
            self.cmd_v = self.cmd_w = 0.0
        self.state = state
        self.out.append((state, detail))

    def do_undock(self, moved):
        """원래 출차(쓰지 않음)."""

    def do_search(self):
        """원래 마커 찾기(쓰지 않음)."""

    def drive(self, v, w, in_place=False):
        """aruco_dock.py 의 drive 와 같은 계산."""
        if in_place and abs(w) > 1e-3:
            w = math.copysign(max(abs(w), self.w_min), w)
        w = max(-self.w_max, min(self.w_max, w))
        dw = self.accel_ang * DT
        self.drives.append((v, w, in_place))   # 요청한 값(가속 제한 전)
        self.cmd_w = max(self.cmd_w - dw, min(self.cmd_w + dw, w))
        self.cmd_v = v

    def wall(self, _):
        """앞 벽까지 20 cm(돌기 전 거리 확인용)."""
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

    def step(self):
        """바퀴를 한 주기 움직이고 시계를 돌린다(10 Hz 스캔)."""
        self.queue.append(self.cmd_w)
        w = self.queue.popleft()
        if abs(w) < self.dead:
            w = 0.0
        if self.odom is not None:
            x, y, yaw = self.odom
            self.odom = (x, y, adc.wrap(yaw + w * DT))
            self.yaws.append(self.odom[2])
            self.yaws.popleft()
        self.clock.t += DT
        if round(self.clock.t / DT) % 2 == 0:
            self.points = self.rear_points(self.yaws[0])
            self.scan_t = self.clock.t

    def rear_points(self, yaw):
        """세계 x = WALL_X 근처의 기울어진 벽을 로봇 기준 점으로."""
        if self.wall_tilt is None:
            return np.zeros((0, 2))
        t = self.wall_tilt
        s = np.arange(-0.30, 0.30, 0.004)
        wx = WALL_X + s * math.sin(t)
        wy = -s * math.cos(t)
        x0, y0 = self.odom[0], self.odom[1]
        c, n = math.cos(-yaw), math.sin(-yaw)
        px, py = wx - x0, wy - y0
        return np.column_stack((c * px - n * py, n * px + c * py))


def fake_rear(bot):
    """기울기만으로 뒤 벽 각도를 내는 대역(부호는 실제 맞춤과 같음)."""
    def rear():
        if bot.wall_tilt is None:
            return None
        return adc.wrap(math.pi + bot.wall_tilt - bot.yaws[0]), WALL_X
    return rear


class FlipRun:
    """make_flip 만 가짜 로봇에 붙여 돌린다."""

    def __init__(self, dead=0.12, lag=0.15, rear=True):
        """가짜 로봇과 회전 논리."""
        self.clock = Clock()
        self.bot = Bot(self.clock, dead, lag)
        self.bot.state = 'IDLE'
        self.start, self.tick = adc.make_flip(
            self.bot, self.bot.finish, self.clock,
            fake_rear(self.bot) if rear else None)

    def run(self, ticks=1200, until=None):
        """FLIP 이 끝나거나 until() 이 참일 때까지."""
        for _ in range(ticks):
            if self.bot.state != 'FLIP' or (until and until()):
                return
            self.tick()
            self.bot.step()

    def acc_deg(self):
        """시작 자세에서 돈 양[도](시작 yaw 0)."""
        return math.degrees(self.bot.odom[2]) % 360.0


def in_trim(bot):
    """in_place 없이 0 이 아닌 회전을 요청한 적이 있는지(마무리 단계)."""
    return any(abs(w) > 1e-6 and not ip for _, w, ip in bot.drives)


def phase(tick):
    """make_flip 의 지금 단계."""
    return tick.flip.get('phase')


class TurnPITest(unittest.TestCase):
    """TurnPI 자체."""

    def test_integral_cleared_on_sign_change(self):
        """목표를 지나쳐 부호가 바뀌면 적분을 비운다."""
        pi = adc.TurnPI(2.0, 1.5)
        for _ in range(5):
            pi.step(math.radians(1.0), 0.3)
        self.assertGreater(pi.integ, 0.0)
        pi.step(math.radians(-0.4), 0.3)
        self.assertAlmostEqual(pi.integ, math.radians(-0.4) * 0.3)

    def test_integral_limit(self):
        """적분 몫은 i_max(0.20 rad/s)를 넘지 않는다."""
        pi = adc.TurnPI(2.0, 1.5)
        for _ in range(200):
            pi.step(math.radians(4.0), 1.0)
        self.assertLessEqual(pi.ki * pi.integ, pi.i_max + 1e-12)
        self.assertLessEqual(abs(pi.step(math.radians(4.0), 1.0)), pi.w_max)

    def test_floor_rises_only_when_not_moved(self):
        """짧게 돌았는데 안 돌았을 때만 최소 세기를 올리고, 상한이 있다."""
        pi = adc.TurnPI(2.0, 1.5)
        w0 = pi.step(math.radians(0.5), 0.3)
        self.assertAlmostEqual(abs(w0), adc.TRIM_FLOOR0)
        pi.step(math.radians(0.5), 0.3, moved=True)
        self.assertAlmostEqual(pi.floor, adc.TRIM_FLOOR0)
        pi.step(math.radians(0.5), 0.3, moved=False)
        self.assertAlmostEqual(pi.floor, adc.TRIM_FLOOR0 + adc.TRIM_FLOOR_STEP)
        for _ in range(50):
            pi.step(math.radians(0.5), 0.3, moved=False)
        self.assertLessEqual(pi.floor, pi.w_max)


class TrimTest(unittest.TestCase):
    """make_flip 의 회전 마무리(가짜 바퀴)."""

    def setUp(self):
        """마무리 켬(기본값)."""
        p = mock.patch.object(adc, 'COUNTER_TRIM', True)
        p.start()
        self.addCleanup(p.stop)

    def flip(self, dead, lag):
        """한 번 돌리고 (최종 오차, 최대 지나침, DONE 문장)."""
        r = FlipRun(dead, lag, rear=False)
        r.start(DETAIL)
        over = 0.0
        for _ in range(1200):
            if r.bot.state != 'FLIP':
                break
            r.tick()
            r.bot.step()
            over = max(over, r.acc_deg() - 180.0
                       if r.acc_deg() > 90 else 0.0)
        return r.acc_deg() - 180.0, over, r.bot

    def test_converges_with_dead_band_and_lag(self):
        """0.12 rad/s 불감대 + 0.15초 지연: 0.3도 안, 지나침 0.5도 이하."""
        err, over, bot = self.flip(0.12, 0.15)
        self.assertEqual(bot.out[-1][0], 'DONE', bot.out)
        self.assertLess(abs(err), 0.3)
        self.assertLessEqual(over, 0.5)
        self.assertTrue(in_trim(bot))

    def test_converges_other_wheels(self):
        """불감대 0~0.15, 지연 0.1~0.2초에서도 0.3도 안."""
        for dead in (0.0, 0.05, 0.15):
            for lag in (0.1, 0.2):
                with self.subTest(dead=dead, lag=lag):
                    err, over, bot = self.flip(dead, lag)
                    self.assertEqual(bot.out[-1][0], 'DONE', bot.out)
                    self.assertLess(abs(err), 0.3)
                    self.assertLessEqual(over, 0.5)

    def test_trim_does_not_force_minimum_speed(self):
        """마무리 단계는 in_place 없이 낸다(0.15 rad/s 강제 없음)."""
        _, _, bot = self.flip(0.12, 0.15)
        first = next(i for i, (_, w, ip) in enumerate(bot.drives)
                     if abs(w) > 1e-6 and not ip)
        self.assertFalse(any(ip for _, _, ip in bot.drives[first:]))

    def test_old_flip_when_trim_off(self):
        """COUNTER_TRIM=0: 예전처럼 in_place 로만 돌고 DONE 에 flip 만."""
        with mock.patch.object(adc, 'COUNTER_TRIM', False):
            r = FlipRun(0.0, 0.15)
            r.bot.wall_tilt = math.radians(1.5)
            r.start(DETAIL)
            r.run()
        state, detail = r.bot.out[-1]
        self.assertEqual(state, 'DONE')
        self.assertRegex(detail, r'^gap=14\.0 angle=0\.1 offset=0\.2 '
                                 r'flip=\d+\.\d$')
        self.assertFalse(in_trim(r.bot))

    def test_no_rear_wall(self):
        """뒤 벽이 안 잡히면 보정 없이 DONE(rear_angle=?)."""
        r = FlipRun(0.12, 0.15)
        r.start(DETAIL)
        r.run()
        state, detail = r.bot.out[-1]
        self.assertEqual(state, 'DONE')
        m = DONE_RE.match(detail)
        self.assertIsNotNone(m, detail)
        self.assertEqual((m['gap'], m['angle']), ('?', '?'))
        self.assertLess(abs(r.acc_deg() - 180.0), 0.3)

    def test_rear_correction_with_fake_wall(self):
        """뒤 벽 대역 +-1.5도: 보정 뒤 rear_angle 0.5도 이하."""
        for tilt in (1.5, -1.5):
            with self.subTest(tilt=tilt):
                r = FlipRun(0.12, 0.15)
                r.bot.wall_tilt = math.radians(tilt)
                r.start(DETAIL)
                r.run()
                state, detail = r.bot.out[-1]
                self.assertEqual(state, 'DONE', detail)
                m = DONE_RE.match(detail)
                self.assertLessEqual(abs(float(m['angle'])), 0.5)
                self.assertLess(abs(r.acc_deg() - 180.0 - tilt), 0.5)


class RearGuardTest(unittest.TestCase):
    """[수정 2026-12-23] 작업 지시 98 보충 1: 뒤 벽 보정의 각도·거리 한도."""

    def setUp(self):
        """마무리 켬(기본값)."""
        p = mock.patch.object(adc, 'COUNTER_TRIM', True)
        p.start()
        self.addCleanup(p.stop)

    def flip(self, tilt, front=WALL_X, rear=None):
        """뒤 벽이 tilt 도 틀어진 대역 앞에서 돈다. (DONE 맞춤, 돈 양[도])."""
        r = FlipRun(0.12, 0.15)
        r.bot.wall_tilt = math.radians(tilt)
        if rear is not None:
            r = FlipRun(0.12, 0.15, rear=False)
            r.bot.wall_tilt = math.radians(tilt)
            r.start, r.tick = adc.make_flip(r.bot, r.bot.finish, r.clock,
                                            rear)
        r.start(DETAIL, front)
        r.run()
        state, detail = r.bot.out[-1]
        self.assertEqual(state, 'DONE', detail)
        m = DONE_RE.match(detail)
        self.assertIsNotNone(m, detail)
        return m, r.acc_deg()

    def test_big_angle_is_not_a_wall(self):
        """뒤 벽 +10도(가짜 물체): 돌지 않고 DONE, rear_skip=angle."""
        m, acc = self.flip(10.0)
        self.assertEqual(m['skip'], 'angle')
        self.assertAlmostEqual(float(m['angle']), 10.0, delta=0.5)
        self.assertLess(abs(acc - 180.0), 0.3)

    def test_gap_mismatch_is_not_a_wall(self):
        """회전 전 앞 벽보다 5 cm 다르면 돌지 않고 rear_skip=gap."""
        m, acc = self.flip(1.5, front=WALL_X + 0.05)
        self.assertEqual(m['skip'], 'gap')
        self.assertLess(abs(acc - 180.0), 0.3)

    def test_matching_wall_is_corrected(self):
        """+1.5도, 거리 일치: 예전처럼 보정."""
        m, acc = self.flip(1.5)
        self.assertIsNone(m['skip'])
        self.assertLessEqual(abs(float(m['angle'])), 0.5)
        self.assertLess(abs(acc - 181.5), 0.5)

    def test_limit_edges(self):
        """잰 뒤 벽 각도 3.9도는 보정, 4.1도는 건너뜀(부호 양쪽)."""
        for deg, skip in ((3.9, None), (-3.9, None),
                          (4.1, 'angle'), (-4.1, 'angle')):
            with self.subTest(deg=deg):
                m, acc = self.flip(0.0, rear=lambda d=deg: (
                    math.radians(d), WALL_X))
                self.assertEqual(m['skip'], skip)
                if skip:
                    self.assertLess(abs(acc - 180.0), 0.3)
                else:
                    self.assertGreater(abs(acc - 180.0), 3.5)
                    self.assertLessEqual(abs(acc - 180.0),
                                         adc.REAR_MAX_DEG + 0.3)

    def test_wall_tilted_3_5_degrees(self):
        """실제로 3.5도 틀어진 벽은 보정해 0.5도 안."""
        m, acc = self.flip(3.5)
        self.assertIsNone(m['skip'])
        self.assertLessEqual(abs(float(m['angle'])), 0.5)
        self.assertLess(abs(acc - 183.5), 0.5)

    def test_total_correction_limited(self):
        """늘 +3도로 보이는 것(돌아도 안 바뀜): 두 번 합쳐도 4도 안."""
        m, acc = self.flip(0.0, rear=lambda: (math.radians(3.0), WALL_X))
        self.assertIsNone(m['skip'])
        self.assertLessEqual(acc, 180.0 + adc.REAR_MAX_DEG + 0.3)
        self.assertGreater(acc, 183.0)

    def test_limit_env_default(self):
        """기본 한도 4.0도, 거리 3 cm."""
        self.assertAlmostEqual(adc.REAR_MAX_DEG, 4.0)
        self.assertAlmostEqual(adc.REAR_GAP_TOL, 0.03)


class TrimSafetyTest(unittest.TestCase):
    """마무리 중 정지·odom 끊김·밀림."""

    def setUp(self):
        """마무리 단계에 들어갈 때까지 돌린다."""
        p = mock.patch.object(adc, 'COUNTER_TRIM', True)
        p.start()
        self.addCleanup(p.stop)
        self.r = FlipRun(0.12, 0.15)
        self.r.bot.wall_tilt = math.radians(1.5)
        self.r.start(DETAIL)
        self.r.run(until=lambda: phase(self.r.tick) == 'trim')
        self.assertEqual(self.r.bot.state, 'FLIP')
        self.r.run(until=lambda: in_trim(self.r.bot))
        self.assertEqual(phase(self.r.tick), 'trim')

    def after(self, ticks=20):
        """몇 주기 더 돌린다(상태가 바뀌어도)."""
        for _ in range(ticks):
            self.r.tick()
            self.r.bot.step()

    def test_stop_command(self):
        """stop: 원본 finish 가 FAIL, 그 뒤 회전 논리는 명령을 내지 않음."""
        bot = self.r.bot
        bot.finish('FAIL', '사용자가 정지시킴')
        n = len(bot.drives)
        self.after()
        self.assertEqual(bot.out[-1][0], 'FAIL')
        self.assertEqual(len(bot.drives), n)
        self.assertEqual(bot.cmd_w, 0.0)

    def test_odom_lost(self):
        """회전 마무리 중 odom 끊김: 0 속도와 FAIL."""
        bot = self.r.bot
        bot.odom = None
        self.r.tick()
        self.assertEqual(bot.out[-1], ('FAIL', '회전 중 /odom 끊김'))
        self.assertEqual(bot.drives[-1][:2], (0.0, 0.0))

    def test_drift(self):
        """3 cm 넘게 밀림: 0 속도와 FAIL."""
        bot = self.r.bot
        x, y, yaw = bot.odom
        bot.odom = (x + 0.035, y, yaw)
        self.r.tick()
        self.assertEqual(bot.out[-1][0], 'FAIL')
        self.assertIn('밀림', bot.out[-1][1])
        self.assertEqual(bot.drives[-1][:2], (0.0, 0.0))

    def test_drift_while_measuring_rear(self):
        """뒤 벽을 재는 중에 밀려도 FAIL."""
        bot = self.r.bot
        self.r.run(until=lambda: phase(self.r.tick) == 'rear')
        self.assertEqual(phase(self.r.tick), 'rear')
        x, y, yaw = bot.odom
        bot.odom = (x, y + 0.035, yaw)
        self.r.tick()
        self.assertEqual(bot.out[-1][0], 'FAIL')
        self.assertEqual(bot.drives[-1][:2], (0.0, 0.0))


class Installed(unittest.TestCase):
    """install 로 덧씌운 실제 노드 함수(가짜 로봇, 가짜 시계)."""

    def setUp(self):
        """조리대 SETTLE 을 끝낸 로봇에 조리대 기능을 붙인다."""
        self.clock = Clock()
        self.bot = Bot(self.clock)
        mod = types.SimpleNamespace(build_node=lambda: self.bot,
                                    fit_wall=adc.aruco_dock.fit_wall)
        for p in (mock.patch.object(adc, 'warn_global_topics',
                                    lambda n: None),
                  mock.patch.object(adc, 'IDLE_SAVE', False),
                  mock.patch.object(adc, 'COUNTER_TRIM', True),
                  mock.patch.object(time, 'monotonic', self.clock)):
            p.start()
            self.addCleanup(p.stop)
        adc.install(mod)
        mod.build_node()
        self.flip = self.bot.timers[0]

    def dock(self, target):
        """새 dock 명령을 한 번 처리한다(모드 전환까지)."""
        self.bot.target = target
        self.bot.t_start = self.clock.t
        self.bot.state = 'SEARCH'
        self.bot.do_search()


class FlipWithWallTest(Installed):
    """실제 뒤 벽 맞춤(원본 fit_wall)과 보정 방향."""

    def run_flip(self, tilt):
        """기울어진 뒤 벽 앞에서 끝까지 돈다."""
        self.bot.wall_tilt = None if tilt is None else math.radians(tilt)
        self.bot.finish('DONE', DETAIL)
        self.assertEqual(self.bot.state, 'FLIP')
        for _ in range(1500):
            if self.bot.state != 'FLIP':
                break
            self.flip()
            self.bot.step()
        return self.bot.out[-1]

    def test_rear_wall_tilted(self):
        """뒤 벽 +-1.5도: 최종 rear_angle 0.5도 이하, 보정 방향이 맞음."""
        for tilt in (1.5, -1.5):
            with self.subTest(tilt=tilt):
                self.setUp()
                state, detail = self.run_flip(tilt)
                self.assertEqual(state, 'DONE', detail)
                m = DONE_RE.match(detail)
                self.assertIsNotNone(m, detail)
                self.assertEqual(m['detail'], DETAIL)
                self.assertLessEqual(abs(float(m['angle'])), 0.5)
                self.assertAlmostEqual(float(m['gap']), WALL_X * 100,
                                       delta=0.3)
                self.assertLess(float(m['drift']), 0.1)
                acc = math.degrees(self.bot.odom[2]) % 360.0
                self.assertLess(abs(acc - 180.0 - tilt), 0.5)

    def test_rear_wall_missing(self):
        """뒤 벽이 안 보이면 rear_angle=? 로 DONE."""
        state, detail = self.run_flip(None)
        self.assertEqual(state, 'DONE')
        self.assertIn('rear_gap=? rear_angle=?', detail)

    def test_front_gap_passed_from_settle(self):
        """보충 1: 회전 전 앞 벽 거리와 5 cm 다르면 rear_skip=gap."""
        self.bot.wall = lambda _: (0.0, WALL_X + 0.05)
        state, detail = self.run_flip(1.5)
        self.assertEqual(state, 'DONE')
        self.assertIn('rear_skip=gap', detail)

    def test_mobile_controller_still_sees_done(self):
        """mobile_controller 는 'DONE' 으로 시작하는지만 본다."""
        state, detail = self.run_flip(1.5)
        self.assertTrue(f'{state} {detail}'.startswith('DONE'))


class AlignTest(Installed):
    """조리대만 좌우 허용 0.7 cm, 3번 옮긴 뒤 1.2 cm 넘으면 FAIL."""

    def test_counter_and_charger_tolerance(self):
        """조리대 번호 0.7 cm, 충전대 번호로 바뀌면 원래 2.5 cm."""
        self.dock(adc.COUNTER_ID)
        self.assertAlmostEqual(self.bot.align_tol, 0.007)
        self.assertAlmostEqual(self.bot.stop_dist, adc.COUNTER_STOP)
        self.dock(1)
        self.assertAlmostEqual(self.bot.align_tol, 0.025)
        self.assertAlmostEqual(self.bot.stop_dist, adc.HOME_STOP)
        self.dock(adc.COUNTER_ID)
        self.assertAlmostEqual(self.bot.align_tol, 0.007)

    def approach(self, shifts, offset):
        """원본 do_measure 가 APPROACH 로 넘어가는 순간을 흉내 낸다."""
        self.bot.out.clear()
        self.bot.state = 'MEASURE'
        self.bot.shifts, self.bot.offset = shifts, offset
        self.bot.set_state('APPROACH', 'APPROACH marker=29')
        return self.bot.state

    def test_fail_after_three_shifts(self):
        """3번 옮긴 뒤 좌우 1.5 cm: 들어가지 않고 FAIL."""
        self.dock(adc.COUNTER_ID)
        self.assertEqual(self.approach(3, 0.015), 'FAIL')
        state, why = self.bot.out[-1]
        self.assertTrue(f'{state} {why}'.startswith('FAIL 좌우를 맞추지 못함'))
        self.assertEqual(self.bot.drives[-1][:2], (0.0, 0.0))
        self.assertEqual(self.approach(3, -0.013), 'FAIL')

    def test_within_limit_goes_in(self):
        """3번 옮긴 뒤 1.0 cm 는 들어간다."""
        self.dock(adc.COUNTER_ID)
        self.assertEqual(self.approach(3, 0.010), 'APPROACH')
        self.assertEqual(self.bot.out, [])

    def test_charger_unchanged(self):
        """충전대는 예전처럼 좌우와 관계없이 들어간다."""
        self.dock(1)
        self.assertEqual(self.approach(3, 0.03), 'APPROACH')

    def test_check_off(self):
        """COUNTER_ALIGN_FAIL_CM=0 이면 확인하지 않는다(되돌리기)."""
        self.dock(adc.COUNTER_ID)
        with mock.patch.object(adc, 'COUNTER_ALIGN_FAIL', 0.0):
            self.assertEqual(self.approach(3, 0.03), 'APPROACH')


if __name__ == '__main__':
    unittest.main()
