"""camera_hub 스텁 시험 (가짜 카메라, 이 PC 에서 실행; pinkylib·rclpy 불필요).

  python3 -m unittest discover -s tools/marker_dock/tests -v

guest_tracker.split_jpegs 는 팀 파일을 import 해서 쓴다 (수정하지 않음). import 가 안 되면 그 시험만 건너뛴다.
"""
import importlib.util
import os
import socket
import sys
import threading
import time
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MD = os.path.dirname(HERE)
sys.path.insert(0, MD)
import camera_hub  # noqa: E402

# [수정 2026-12-16] 작업 지시 64: 팀 저장소(frybot/)와 우리 작업 공간
# (src/frybot/) 어느 쪽에서도 찾게 함(전에는 여기서 이 시험을 건너뜀)
_ROOT = os.path.join(MD, '..', '..')
_SRC = 'src' if os.path.isdir(os.path.join(_ROOT, 'src', 'frybot')) else ''
GT = os.path.join(_ROOT, _SRC, 'frybot', 'frybot_ai', 'frybot_ai',
                  'guest_tracker.py')


def load_split_jpegs():
    try:
        spec = importlib.util.spec_from_file_location('guest_tracker_for_test', GT)
        m = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(m)
        return m.split_jpegs
    except Exception:
        return None


class FakeCamera:
    """합성 영상. 프레임마다 값이 달라지고 호출 수를 센다."""
    opened = 0
    fail_first = 0
    closed = 0
    instances = []

    def __init__(self):
        FakeCamera.instances.append(self)
        self.n = 0

    def start(self, w, h):
        FakeCamera.opened += 1
        if FakeCamera.opened <= FakeCamera.fail_first:
            raise RuntimeError('카메라 열기 실패(가짜)')
        self.w, self.h = w, h

    def get_frame(self):
        time.sleep(0.01)
        self.n += 1
        f = np.zeros((self.h, self.w, 3), np.uint8)
        f[:, :, 0] = self.n % 256          # B 채널에 순번
        f[:, :, 2] = 200
        return f

    def close(self):
        FakeCamera.closed += 1


def reset_fake(fail_first=0):
    FakeCamera.opened, FakeCamera.closed, FakeCamera.fail_first = 0, 0, fail_first
    FakeCamera.instances = []


def make_hub(**kw):
    kw.setdefault('port', 0)
    kw.setdefault('bind', '127.0.0.1')
    kw.setdefault('retry_sec', 0.05)
    kw.setdefault('retry_max', 0.2)
    kw.setdefault('log', lambda m: None)
    kw.setdefault('rotate', 'none')      # 기존 시험은 회전 없음을 가정 (기본 180 은 아래 RotateTest 에서 확인)
    return camera_hub.CameraHub(FakeCamera, **kw)


def wait_for(cond, t=5.0):
    end = time.monotonic() + t
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def connect(hub):
    assert wait_for(lambda: hub._server is not None)
    return socket.create_connection(('127.0.0.1', hub.port), timeout=5)


def recv_for(sock, secs):
    sock.settimeout(0.2)
    buf, end = b'', time.monotonic() + secs
    while time.monotonic() < end:
        try:
            d = sock.recv(65536)
        except socket.timeout:
            continue
        if not d:
            break
        buf += d
    return buf


def count_jpegs(buf):
    """SOI(FFD8) 로 시작해 EOI(FFD9) 로 끝나는 완성 JPEG 수 (cv2 출력에 썸네일 없음 전제)."""
    return buf.count(b'\xff\xd8'), buf.count(b'\xff\xd9')


class HubTest(unittest.TestCase):
    def setUp(self):
        reset_fake()
        self.hubs = []

    def tearDown(self):
        for h in self.hubs:
            h.stop()

    def hub(self, **kw):
        h = make_hub(**kw)
        self.hubs.append(h)
        h.start()
        return h

    def test_stream_complete_jpegs_and_split(self):
        import cv2
        h = self.hub(fps=15)
        s = connect(h)
        buf = recv_for(s, 2.0)
        s.close()
        soi, eoi = count_jpegs(buf)
        self.assertGreater(soi, 15)
        self.assertEqual(buf[:2], b'\xff\xd8')            # 헤더 없이 JPEG 로 시작
        self.assertEqual(soi, eoi)
        # 모든 JPEG 를 SOI 로 잘라 디코드: 640x480 이어야 함
        parts = [b'\xff\xd8' + p for p in buf.split(b'\xff\xd8') if p]
        bad = 0
        for p in parts[:-1]:
            im = cv2.imdecode(np.frombuffer(p, np.uint8), cv2.IMREAD_COLOR)
            if im is None or im.shape != (480, 640, 3):
                bad += 1
        self.assertEqual(bad, 0)
        # fps: 약 15 (2초에 20~34장 허용)
        self.assertTrue(20 <= soi <= 34, soi)

    def test_split_jpegs_from_guest_tracker(self):
        split = load_split_jpegs()
        if split is None:
            self.skipTest('guest_tracker import 불가 [미확인]')
        h = self.hub(fps=15)
        s = connect(h)
        s.settimeout(3)
        buf = b''
        got = []
        end = time.monotonic() + 2.0
        while time.monotonic() < end:     # guest_tracker 수신 루프와 같은 방식 (받을 때마다 마지막 한 장)
            buf += s.recv(65536)
            j, buf = split(buf)
            if j is not None:
                got.append(j)
        s.close()
        import cv2
        self.assertGreater(len(got), 10)
        for j in got:
            im = cv2.imdecode(np.frombuffer(j, np.uint8), cv2.IMREAD_COLOR)
            self.assertIsNotNone(im)
            self.assertEqual(im.shape, (480, 640, 3))
        # 한 번에 JPEG 여러 장이 이어진 바이트를 split 하면 마지막 한 장만 완성본으로 나오는지 (규칙 확인)
        two = got[0] + got[1]
        j, rest = split(two)
        self.assertEqual(j, got[1])
        self.assertEqual(rest, b'')

    def test_new_connection_kicks_old(self):
        h = self.hub(fps=15)
        a = connect(h)
        self.assertGreater(len(recv_for(a, 0.5)), 0)
        b = connect(h)
        self.assertGreater(len(recv_for(b, 0.5)), 0)
        a.settimeout(2)
        # 옛 접속: 남은 바이트 뒤에 EOF(빈 바이트) 가 와야 함
        eof = False
        end = time.monotonic() + 3
        while time.monotonic() < end:
            try:
                d = a.recv(65536)
            except (socket.timeout, ConnectionError):
                break
            if not d:
                eof = True
                break
        self.assertTrue(eof, '옛 접속이 끊기지 않음')
        self.assertEqual(h.client_count(), 1)
        a.close()
        b.close()

    def test_no_encoding_without_client(self):
        h = self.hub(fps=15)
        self.assertTrue(wait_for(lambda: h._frame_seq > 5))
        time.sleep(0.6)
        self.assertEqual(h.stats['encoded'], 0)
        s = connect(h)
        self.assertTrue(wait_for(lambda: h.stats['encoded'] > 0))
        s.close()
        self.assertTrue(wait_for(lambda: h.client_count() == 0))
        time.sleep(0.3)
        n = h.stats['encoded']
        time.sleep(0.6)
        self.assertEqual(h.stats['encoded'], n)    # 접속 끊긴 뒤 다시 멈춤

    def test_open_retry(self):
        reset_fake(fail_first=3)
        h = self.hub()
        self.assertTrue(wait_for(lambda: h.latest(0) is not None))
        self.assertEqual(h.stats['open_fail'], 3)
        self.assertGreaterEqual(FakeCamera.opened, 4)

    def test_proxy_camera_latest_bgr_and_close_noop(self):
        h = self.hub()
        P = h.proxy_class()
        c = P()
        c.start(640, 480)
        f1 = c.get_frame()
        f2 = c.get_frame()
        self.assertEqual(f1.shape, (480, 640, 3))
        self.assertEqual(f1.dtype, np.uint8)
        self.assertEqual(int(f1[0, 0, 2]), 200)       # 원본 BGR 그대로 (JPEG 손실 없음: 정확한 값)
        self.assertNotEqual(int(f1[0, 0, 0]), int(f2[0, 0, 0]))   # 새 프레임을 준다
        c.close()
        self.assertEqual(FakeCamera.closed, 0)        # 대역 close 는 카메라를 닫지 않음
        h.stop()
        self.assertGreaterEqual(FakeCamera.closed, 1)  # 허브 종료 시 닫음

    def test_proxy_raises_when_no_new_frame(self):
        reset_fake(fail_first=10 ** 6)
        h = self.hub()
        c = h.proxy_class()()
        t0 = time.monotonic()
        with self.assertRaises(RuntimeError):
            c.get_frame()
        self.assertLess(time.monotonic() - t0, 2.0)
        self.assertEqual(h.frame_age(), float('inf'))

    def test_docking_fps_zero_pauses_but_keeps_connection(self):
        h = self.hub(fps=15, fps_docking=0)
        s = connect(h)
        self.assertGreater(len(recv_for(s, 0.5)), 0)
        h.set_docking(True)
        recv_for(s, 0.4)
        self.assertEqual(len(recv_for(s, 0.8)), 0)
        self.assertEqual(h.client_count(), 1)
        h.set_docking(False)
        self.assertGreater(len(recv_for(s, 0.8)), 0)
        s.close()

    def test_port_in_use_does_not_kill_hub(self):
        blocker = socket.socket()
        blocker.bind(('127.0.0.1', 0))
        blocker.listen(1)
        h = self.hub(port=blocker.getsockname()[1])
        self.assertTrue(wait_for(lambda: h.latest(0) is not None))   # 카메라 쪽은 정상
        blocker.close()

    def test_stale_camera_reopens(self):
        class Stuck(FakeCamera):
            def get_frame(self):
                if self.n >= 3:
                    raise RuntimeError('멈춤')
                return super().get_frame()
        reset_fake()
        h = camera_hub.CameraHub(Stuck, port=0, bind='127.0.0.1', retry_sec=0.05, stale_sec=0.3,
                                 log=lambda m: None)
        self.hubs.append(h)
        h.start()
        self.assertTrue(wait_for(lambda: h.stats['reopen'] >= 1, 5))


class TopMarkCamera:
    """위쪽 절반은 밝고(200) 아래쪽 절반은 어두운(30) 프레임. 위아래를 구분할 수 있다."""

    def __init__(self):
        self.w = self.h = 0

    def start(self, w, h):
        self.w, self.h = w, h

    def get_frame(self):
        time.sleep(0.01)
        f = np.full((self.h, self.w, 3), 30, np.uint8)
        f[:self.h // 2] = 200
        return f

    def close(self):
        pass


def _top_bottom(img):
    h = img.shape[0]
    return float(img[:h // 4].mean()), float(img[-(h // 4):].mean())


class RotateTest(unittest.TestCase):
    def setUp(self):
        self.hubs = []
        self._env = os.environ.pop('CAMERA_STREAM_ROTATE', None)

    def tearDown(self):
        for h in self.hubs:
            h.stop()
        if self._env is not None:
            os.environ['CAMERA_STREAM_ROTATE'] = self._env

    def hub(self, **kw):
        kw.setdefault('port', 0)
        kw.setdefault('bind', '127.0.0.1')
        kw.setdefault('log', lambda m: None)
        h = camera_hub.CameraHub(TopMarkCamera, **kw)
        self.hubs.append(h)
        h.start()
        return h

    def first_jpeg(self, h):
        import cv2
        s = connect(h)
        buf = recv_for(s, 1.0)
        s.close()
        a, b = buf.find(b'\xff\xd8'), buf.find(b'\xff\xd9')
        self.assertTrue(0 <= a < b)
        img = cv2.imdecode(np.frombuffer(buf[a:b + 2], np.uint8), cv2.IMREAD_COLOR)
        self.assertIsNotNone(img)
        return img

    def test_default_is_180_stream_rotated_dock_frame_raw(self):
        h = self.hub()                       # rotate 지정 없음, 환경변수 없음 -> 기본 180, 실제 encoder 경로
        self.assertEqual(h.rotate, '180')
        img = self.first_jpeg(h)
        top, bottom = _top_bottom(img)
        self.assertLess(top, 80)             # 송출: 원본 위(밝음)가 아래로 감
        self.assertGreater(bottom, 150)
        got = h.latest(0, timeout=2.0)
        self.assertIsNotNone(got)
        raw_top, raw_bottom = _top_bottom(got[1])
        self.assertEqual((raw_top, raw_bottom), (200.0, 30.0))   # 도킹용 프레임은 원본 그대로
        proxy = h.proxy_class()()
        proxy.start()
        pt, pb = _top_bottom(proxy.get_frame())
        self.assertEqual((pt, pb), (200.0, 30.0))

    def test_rotate_none_keeps_orientation(self):
        h = self.hub(rotate='none')
        top, bottom = _top_bottom(self.first_jpeg(h))
        self.assertGreater(top, 150)
        self.assertLess(bottom, 80)

    def test_invalid_rotate_warns_once_and_uses_180(self):
        logs = []
        h = self.hub(rotate='90', log=logs.append)
        self.assertEqual(h.rotate, '180')
        self.assertEqual(sum('90' in m and '180' in m for m in logs), 1)
        top, bottom = _top_bottom(self.first_jpeg(h))
        self.assertLess(top, 80)
        self.assertGreater(bottom, 150)
        for v in ('none', '180', 'cw', 'ccw'):
            lg = []
            hh = camera_hub.CameraHub(TopMarkCamera, rotate=v.upper(), log=lg.append)
            self.assertEqual(hh.rotate, v)       # 대소문자 무시, 경고 없음
            self.assertEqual(lg, [])


class AcceptRecoveryTest(unittest.TestCase):
    def test_accept_oserror_reopens_server_and_accepts(self):
        reset_fake()
        Orig = socket.socket
        state = {'listeners': 0, 'failed': 0}

        class Flaky(Orig):
            def accept(self):
                if state['failed'] == 0 and self.gettimeout() == 0.5:
                    state['failed'] = 1
                    raise OSError('accept 실패(가짜)')
                return super().accept()

            def listen(self, *a):
                state['listeners'] += 1
                return super().listen(*a)

        socket.socket = Flaky
        h = make_hub()
        try:
            h.start()
            self.assertTrue(wait_for(lambda: state['listeners'] >= 2, 6.0))   # 서버 소켓을 다시 열었다
            self.assertTrue(wait_for(lambda: h._server is not None))
            s = socket.create_connection(('127.0.0.1', h.port), timeout=5)
            buf = recv_for(s, 1.5)
            s.close()
            self.assertGreater(buf.count(b'\xff\xd8'), 0)
            self.assertEqual(h.stats['accepted'], 1)
            self.assertTrue(any(t.name == 'camhub-server' and t.is_alive() for t in h._threads))
        finally:
            socket.socket = Orig
            h.stop()
        self.assertFalse(any(t.is_alive() for t in h._threads))


class CounterWiringTest(unittest.TestCase):
    """aruco_dock_counter 가 pinkylib·rclpy 없이도 불러지고 CAMERA_STREAM=0 이면 pinkylib 를 건드리지 않는지."""

    def test_default_off_keeps_pinkylib_untouched(self):
        sentinel = type(sys)('pinkylib')
        sentinel.Camera = object
        sys.modules['pinkylib'] = sentinel
        os.environ.pop('CAMERA_STREAM', None)
        try:
            try:
                import aruco_dock_counter as c
            except Exception as e:      # aruco_dock 모듈이 PC 에서 import 안 되면 [미확인]
                self.skipTest(f'aruco_dock_counter import 불가: {e}')
            self.assertFalse(c.CAMERA_STREAM)
            self.assertIsNone(c.HUB['hub'])
            self.assertIs(sentinel.Camera, object)
        finally:
            sys.modules.pop('pinkylib', None)

    def test_start_camera_hub_swaps_camera(self):
        fake = type(sys)('pinkylib')
        fake.Camera = FakeCamera
        sys.modules['pinkylib'] = fake
        try:
            try:
                import aruco_dock_counter as c
            except Exception as e:
                self.skipTest(f'aruco_dock_counter import 불가: {e}')
            os.environ['CAMERA_STREAM_PORT'] = '0'
            os.environ['CAMERA_STREAM_BIND'] = '127.0.0.1'
            reset_fake()
            hub = c.start_camera_hub()
            try:
                self.assertIsNot(fake.Camera, FakeCamera)
                from pinkylib import Camera       # aruco_dock.camera_loop 와 같은 방식
                cam = Camera()
                cam.start(640, 480)
                self.assertEqual(cam.get_frame().shape, (480, 640, 3))
                self.assertIsInstance(FakeCamera.instances[0], FakeCamera)   # 허브가 원래 클래스로 연 것
            finally:
                hub.stop()
                c.HUB['hub'] = None
        finally:
            sys.modules.pop('pinkylib', None)
            os.environ.pop('CAMERA_STREAM_PORT', None)
            os.environ.pop('CAMERA_STREAM_BIND', None)


if __name__ == '__main__':
    unittest.main()
