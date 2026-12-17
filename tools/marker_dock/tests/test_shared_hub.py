"""따로 띄운 camera_hub.py 와 공유 메모리 시험(가짜 카메라, ROS 불필요).

[수정 2026-12-16] 작업 지시 64: 신규. 허브는 실제 명령 그대로 다른 프로세스로
띄운다. SHARED_HUB_SECONDS 로 섞인 화면을 찾는 시간을 바꾼다(기본 3초).

  python3 -m unittest discover -s tools/marker_dock/tests -v
"""
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MD = os.path.dirname(HERE)
sys.path.insert(0, MD)
import shared_frames  # noqa: E402

SECONDS = float(os.environ.get('SHARED_HUB_SECONDS', '3'))


def free_port() -> int:
    """비어 있는 TCP 포트 번호."""
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def wait_for(check, timeout: float = 8.0) -> bool:
    """check() 가 참이 될 때까지 기다린다. 끝내 거짓이면 False."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if check():
            return True
        time.sleep(0.02)
    return False


class SharedHubTest(unittest.TestCase):
    """허브 프로세스 하나와 이 프로세스의 읽는 쪽."""

    def setUp(self):
        """시험마다 다른 공유 메모리 파일과 포트를 쓴다."""
        folder = tempfile.TemporaryDirectory(dir='/dev/shm')
        self.addCleanup(folder.cleanup)
        self.path = os.path.join(folder.name, 'camera')
        self.port = free_port()
        self.reader = shared_frames.FrameReader(self.path)

    def start_hub(self, **env) -> subprocess.Popen:
        """camera_hub.py 를 띄운다."""
        proc = subprocess.Popen(
            [sys.executable, os.path.join(MD, 'camera_hub.py')],
            env=dict(os.environ, PYTHONPATH=os.path.join(HERE, 'fake'),
                     CAMERA_SHM=self.path, CAMERA_STREAM_BIND='127.0.0.1',
                     CAMERA_STREAM_PORT=str(self.port), **env),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.addCleanup(proc.stdout.close)
        self.addCleanup(proc.wait)
        self.addCleanup(proc.kill)
        return proc

    def fresh(self) -> bool:
        """허브의 새 화면이 오고 있는지."""
        return self.reader.age() < 0.5

    def read_for(self, seconds: float) -> tuple[int, int]:
        """화면을 읽어 (받은 장 수, 섞인 장 수)를 센다."""
        got = torn = 0
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            frame = self.reader.read(0.5)
            if frame is None:
                time.sleep(0.0005)
                continue
            got += 1
            torn += bool((frame != frame[0, 0]).any())
        return got, torn

    def test_no_torn_frames_at_default_rate(self):
        """기본 15 fps 로 장마다 다른 화면이 섞이지 않고 온다."""
        self.start_hub()
        self.assertTrue(wait_for(self.fresh))
        got, torn = self.read_for(SECONDS)
        print(f'\n15 fps: {got}장, 섞임 {torn}')
        self.assertEqual(torn, 0)
        self.assertGreater(got, SECONDS * 10)
        self.assertLess(got, SECONDS * 17)

    def test_no_torn_frames_when_fast(self):
        """칸이 빨리 돌아도(수백 fps) 섞이지 않는다."""
        self.start_hub(FAKE_CAMERA_PERIOD='0.0005',
                       CAMERA_CAPTURE_MAX_FPS='1000')
        self.assertTrue(wait_for(self.fresh))
        got, torn = self.read_for(SECONDS)
        print(f'\n빠르게: {got}장, 섞임 {torn}')
        self.assertEqual(torn, 0)
        self.assertGreater(got, SECONDS * 100)

    def test_reader_before_hub_kill_and_restart(self):
        """읽는 쪽이 먼저 떠도 되고, 허브 강제 종료·재기동에도 이어진다."""
        self.assertEqual(self.reader.age(), float('inf'))
        self.assertIsNone(self.reader.read(0.5))
        hub = self.start_hub()
        self.assertTrue(wait_for(lambda: self.reader.read(0.5) is not None))
        hub.kill()
        hub.wait()
        self.assertTrue(wait_for(lambda: self.reader.age() > 1.0))
        self.assertIsNone(self.reader.read(0.5))  # 옛 화면은 주지 않음
        self.start_hub()
        self.assertTrue(wait_for(lambda: self.reader.read(0.5) is not None))

    def test_second_hub_says_why_and_exits(self):
        """두 번째 허브는 이유를 말하고 끝나고, 첫 허브는 그대로다."""
        self.start_hub()
        self.assertTrue(wait_for(self.fresh))
        second = self.start_hub()
        out = second.communicate(timeout=10)[0]
        self.assertEqual(second.returncode, 1)
        self.assertIn('이미 실행 중', out)
        time.sleep(0.5)
        self.assertTrue(self.fresh())

    def test_signals_close_camera_port_and_file(self):
        """SIGINT·SIGTERM 이면 카메라와 포트를 닫고 파일을 지운다."""
        for sig in (signal.SIGINT, signal.SIGTERM):
            with self.subTest(sig=sig.name):
                hub = self.start_hub()
                self.assertTrue(wait_for(self.fresh))
                hub.send_signal(sig)
                out = hub.communicate(timeout=10)[0]
                self.assertEqual(hub.returncode, 0, out)
                self.assertIn('fake camera closed', out)
                self.assertFalse(os.path.exists(self.path))
                self.assertEqual(self.reader.age(), float('inf'))
                with self.assertRaises(ConnectionRefusedError):
                    socket.create_connection(('127.0.0.1', self.port), 1)

    def test_stream_survives_reader_death(self):
        """화면을 읽던 프로세스가 죽어도 8554 영상은 이어진다."""
        self.start_hub()
        self.assertTrue(wait_for(self.fresh))
        code = ('import shared_frames, time\n'
                'r = shared_frames.FrameReader()\n'
                'while True:\n'
                '    if r.read(0.5) is not None: print("got", flush=True)\n'
                '    r.set_docking(True)\n'
                '    time.sleep(0.01)\n')
        dock = subprocess.Popen(
            [sys.executable, '-c', code], stdout=subprocess.PIPE, text=True,
            env=dict(os.environ, PYTHONPATH=MD, CAMERA_SHM=self.path))
        self.addCleanup(dock.stdout.close)
        self.addCleanup(dock.wait)
        self.addCleanup(dock.kill)
        self.assertEqual(dock.stdout.readline(), 'got\n')
        with socket.create_connection(('127.0.0.1', self.port), 5) as s:
            self.assertGreater(self.jpegs(s, 1.0), 5)
            dock.kill()
            dock.wait()
            self.assertGreater(self.jpegs(s, 2.0), 15)

    def jpegs(self, sock, seconds: float) -> int:
        """정한 시간(초) 동안 받은 JPEG 끝 표시의 수."""
        sock.settimeout(1.0)
        data, end = b'', time.monotonic() + seconds
        while time.monotonic() < end:
            data += sock.recv(65536)
        return data.count(b'\xff\xd9')

    def test_file_is_private_and_docking_flag_expires(self):
        """파일은 600 이고, 도킹 표시는 새로 오지 않으면 저절로 풀린다."""
        writer = shared_frames.FrameWriter(8, 6, self.path)
        self.addCleanup(writer.close)
        self.assertEqual(os.stat(self.path).st_mode & 0o777, 0o600)
        self.assertFalse(writer.docking())
        self.reader.set_docking(True)
        self.assertTrue(writer.docking())
        self.assertTrue(wait_for(lambda: not writer.docking(), 3.0))
        with self.assertRaises(ValueError):
            writer.write(np.zeros((5, 8, 3), np.uint8), 0.0)


class DockSideTest(unittest.TestCase):
    """aruco_dock_counter 의 허브 화면 대역과 토픽 이름."""

    def setUp(self):
        """도킹 프로그램 모듈을 읽는다."""
        import aruco_dock_counter
        self.ac = aruco_dock_counter

    def test_idle_does_not_read_frames(self):
        """쉬는 중에는 화면을 읽지 않고, 도킹 중에만 읽는다."""
        shared = self.ac.SharedCamera()
        reads = []

        class Reader:
            def read(self, max_age):
                reads.append(max_age)
                return 'frame'
        shared.reader = Reader()
        camera = shared.proxy_class()()
        camera.start(640, 480)
        with self.assertRaises(RuntimeError):
            camera.get_frame()
        self.assertEqual(reads, [])
        shared.active = lambda: True
        self.assertEqual(camera.get_frame(), 'frame')

    def test_robot_remaps(self):
        """로봇 이름 하나로 여섯 토픽을 모두 잇고, 틀린 이름은 거절한다."""
        args = self.ac.robot_remaps('pinky2')
        self.assertEqual(args[0], '--ros-args')
        for topic in ('scan', 'odom', 'cmd_vel', 'dock/cmd', 'dock/state',
                      'us_sensor/range'):
            self.assertIn(f'/{topic}:=/pinky2/{topic}', args)
        self.assertEqual(self.ac.robot_remaps(''), [])
        with self.assertRaises(ValueError):
            self.ac.robot_remaps('pinky 2')


if __name__ == '__main__':
    unittest.main()
