#!/usr/bin/env python3
"""전면 카메라 허브 (Pinky 에서 혼자 실행).

  python3 camera_hub.py        # 끄기: Ctrl-C 또는 SIGTERM

[수정 2026-12-16] 작업 지시 64: 독립 프로그램으로 나눔. 카메라는 이 프로그램만
열고, 도킹 프로그램(CAMERA_HUB=1)은 공유 메모리(shared_frames.py)로 원본 화면을
받는다. 도킹 프로그램이 죽어도 8554 영상은 계속 나간다.

허브는 카메라를 항상 쥐고,
  1) 같은 영상을 관제 PC 의 guest_tracker 로 TCP 8554 로 보낸다
     (rpicam-vid mjpeg 와 같은 바이트 형식: 접속 즉시 송신, 헤더 없음, 완성 JPEG 연속),
  2) 마커 도킹이 쓰는 원본 BGR 프레임(JPEG 거치지 않음)을 준다.

예전 방식 (CAMERA_STREAM=1 이면 aruco_dock_counter.py 가 안에서 한다):
    hub = CameraHub(real_camera_factory())    # 팩토리() -> start/get_frame/close 가 있는 객체
    hub.start()
    pinkylib.Camera = hub.proxy_class()       # aruco_dock.camera_loop 의 `from pinkylib import Camera` 가 대역을 받는다
    ...
    hub.stop()                                # 카메라를 닫는다

환경변수 (모두 선택):
  CAMERA_STREAM_PORT 8554 / CAMERA_STREAM_BIND 0.0.0.0 / CAMERA_STREAM_FPS 15 / CAMERA_STREAM_FPS_DOCKING (기본 = CAMERA_STREAM_FPS, 0 이면 도킹 중 송출 중지)
  CAMERA_STREAM_QUALITY 70 / CAMERA_STREAM_MAX_CLIENTS 1 / CAMERA_STREAM_ROTATE 180(none|180|cw|ccw; 그 외 값은 경고 후 180) / CAMERA_RETRY_SEC 2 (재시도 대기 상한 5)
  CAMERA_SHM /dev/shm/frybot_front_camera (혼자 실행할 때의 공유 메모리)
  CAMERA_CAPTURE_MAX_FPS 혼자 실행하면 15, 예전 방식은 30
                      (캡처 상한. get_frame 이 기다리지 않고 바로 돌려줄 때 CPU 를 태우지 않으려는 안전장치)
회전(ROTATE)은 관제 PC 로 보내는 JPEG 에만 적용한다. 도킹용 원본 프레임(get_frame)은 회전하지 않는다.

검증 수준: 가짜 카메라로 한 스텁 시험만 했다. 실제 pinkylib.Camera 의 동작은 미확인.
"""
import os
import signal
import socket
import sys
import threading
import time


def _env_float(name, default):
    try:
        return float(os.environ.get(name, default))
    except ValueError:
        return float(default)


def _env_int(name, default):
    try:
        return int(os.environ.get(name, default))
    except ValueError:
        return int(default)


ROTATE_VALUES = ('none', '180', 'cw', 'ccw')


class CameraHub:
    def __init__(self, camera_factory, width=640, height=480, fps=None, fps_docking=None,
                 quality=None, port=None, bind=None, max_clients=None, rotate=None,
                 retry_sec=None, retry_max=5.0, capture_max_fps=None, stale_sec=2.0,
                 send_timeout=3.0, log=None, encoder=None, writer=None):
        self.camera_factory = camera_factory
        # [수정 2026-12-16] 작업 지시 64: 원본 화면을 쓸 공유 메모리
        # (shared_frames.FrameWriter). None 이면 예전 방식(같은 프로세스)
        self.writer = writer
        self.width, self.height = width, height
        self.fps = fps if fps is not None else _env_float('CAMERA_STREAM_FPS', 15)
        self.fps_docking = (fps_docking if fps_docking is not None
                            else _env_float('CAMERA_STREAM_FPS_DOCKING', self.fps))
        self.quality = quality if quality is not None else _env_int('CAMERA_STREAM_QUALITY', 70)
        self.port = port if port is not None else _env_int('CAMERA_STREAM_PORT', 8554)
        self.bind = bind if bind is not None else os.environ.get('CAMERA_STREAM_BIND', '0.0.0.0')
        self.max_clients = max(1, max_clients if max_clients is not None
                               else _env_int('CAMERA_STREAM_MAX_CLIENTS', 1))
        self.rotate = str(rotate if rotate is not None
                          else os.environ.get('CAMERA_STREAM_ROTATE', '180')).strip().lower()
        self.retry_sec = retry_sec if retry_sec is not None else _env_float('CAMERA_RETRY_SEC', 2)
        self.retry_max = retry_max
        self.min_capture_dt = 1.0 / (capture_max_fps if capture_max_fps is not None
                                     else _env_float('CAMERA_CAPTURE_MAX_FPS', 30))
        self.stale_sec = stale_sec
        self.send_timeout = send_timeout
        self._log = log or (lambda msg: print(f'[카메라 허브] {msg}', flush=True))
        self._encoder = encoder          # 시험용: (frame, quality) -> bytes. None 이면 cv2.imencode
        if self.rotate not in ROTATE_VALUES:
            self._log(f'CAMERA_STREAM_ROTATE 값 {self.rotate!r} 은 허용값(none/180/cw/ccw)이 아님: 180 으로 대체')
            self.rotate = '180'

        self._stop = threading.Event()
        self._cond = threading.Condition()        # 프레임·JPEG 슬롯 보호
        self._frame = None                        # 최신 원본 BGR 프레임 (읽기 전용으로 다룬다)
        self._frame_seq = 0
        self._frame_t = 0.0                       # time.monotonic()
        self._jpeg = None
        self._jpeg_seq = 0
        self._docking = False
        self._clients = []                        # [(sock, event)]
        self._clients_lock = threading.Lock()
        self._server = None
        self._threads = []
        self.stats = {'encoded': 0, 'sent': 0, 'open_fail': 0, 'reopen': 0, 'accepted': 0}

    # ------------------------------------------------------------ 공개
    def start(self):
        for target, name in ((self._capture_loop, 'capture'), (self._encode_loop, 'encode'),
                             (self._server_loop, 'server')):
            t = threading.Thread(target=target, name=f'camhub-{name}', daemon=True)
            t.start()
            self._threads.append(t)

    def stop(self):
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        with self._clients_lock:
            for s, ev in self._clients:
                ev.set()
                self._close_sock(s)
            self._clients = []
        if self._server is not None:
            self._close_sock(self._server)
        for t in self._threads:
            t.join(timeout=3.0)

    def set_docking(self, docking):
        """도킹·출차 중이면 True. 송출 fps 를 fps_docking 으로 바꾼다."""
        self._docking = bool(docking)

    def frame_age(self):
        """최신 프레임이 몇 초 전인지. 프레임이 아직 없으면 무한대."""
        with self._cond:
            if self._frame is None:
                return float('inf')
            return time.monotonic() - self._frame_t

    def client_count(self):
        with self._clients_lock:
            return len(self._clients)

    def latest(self, last_seq=0, timeout=0.0):
        """last_seq 보다 새 (seq, frame). 없으면 timeout 까지 기다린 뒤 None."""
        end = time.monotonic() + timeout
        with self._cond:
            while self._frame_seq <= last_seq and not self._stop.is_set():
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self._cond.wait(left)
            if self._frame_seq <= last_seq:
                return None
            return self._frame_seq, self._frame

    def proxy_class(self):
        """pinkylib.Camera 와 같은 start/get_frame/close 인터페이스의 대역 클래스."""
        hub = self

        class ProxyCamera:
            def __init__(self, *a, **kw):
                self._seq = 0

            def start(self, width=None, height=None):
                if (width, height) != (hub.width, hub.height) and None not in (width, height):
                    hub._log(f'도킹이 요청한 크기 {width}x{height} 와 허브 크기 {hub.width}x{hub.height} 가 다름 (허브 크기로 줌)')

            def get_frame(self):
                got = hub.latest(self._seq, timeout=1.0)
                if got is None:
                    raise RuntimeError('새 카메라 프레임이 1초 안에 오지 않음')
                self._seq, frame = got
                return frame

            def close(self):
                pass    # 카메라 수명은 허브가 관리한다

        return ProxyCamera

    # ------------------------------------------------------------ 캡처
    def _open_camera(self):
        cam = self.camera_factory()
        cam.start(self.width, self.height)
        return cam

    def _capture_loop(self):
        wait, fail_logged = self.retry_sec, False
        while not self._stop.is_set():
            cam = None
            try:
                cam = self._open_camera()
            except Exception as e:
                self.stats['open_fail'] += 1
                if not fail_logged:
                    self._log(f'카메라를 열 수 없습니다: {e} ({wait:.0f}초 뒤 다시 시도, 계속 실패하면 로그는 다시 남기지 않음)')
                    fail_logged = True
                self._safe_close(cam)
                if self._stop.wait(wait):
                    return
                wait = min(wait * 2, self.retry_max)
                continue
            if fail_logged:
                self._log('카메라 열기 성공')
            else:
                self._log(f'카메라 열림 ({self.width}x{self.height})')
            fail_logged, wait = False, self.retry_sec
            last_ok = time.monotonic()
            bad = 0
            while not self._stop.is_set():
                t0 = time.monotonic()
                try:
                    frame = cam.get_frame()
                    if frame is None:
                        raise RuntimeError('빈 프레임')
                    now = time.monotonic()
                    # [수정 2026-12-16] 작업 지시 64: pinkylib 은 매번 새 배열을
                    # 돌려주므로(pinky2 확인) 복사 대신 공유 메모리에 씀
                    if self.writer is not None:
                        self.writer.write(frame, now)
                    else:
                        frame = frame.copy()
                    bad = 0
                    last_ok = now
                    with self._cond:
                        self._frame = frame
                        self._frame_seq += 1
                        self._frame_t = last_ok
                        self._cond.notify_all()
                except Exception as e:
                    bad += 1
                    if bad == 1:
                        self._log(f'카메라 프레임 오류: {e}')
                    if self._stop.wait(0.1):
                        break
                if bad >= 20 or time.monotonic() - last_ok > self.stale_sec:
                    self._log(f'카메라 프레임이 {self.stale_sec:.0f}초 넘게 안 옴: 닫고 다시 엽니다')
                    self.stats['reopen'] += 1
                    break
                left = self.min_capture_dt - (time.monotonic() - t0)
                if left > 0 and self._stop.wait(left):
                    break
            self._safe_close(cam)
            if not self._stop.is_set() and self._stop.wait(wait):
                return
        # 종료 시 카메라는 위에서 닫혔다

    def _safe_close(self, cam):
        if cam is None:
            return
        try:
            cam.close()
        except Exception:
            pass

    # ------------------------------------------------------------ 인코딩
    def _encode(self, frame):
        if self._encoder is not None:
            return self._encoder(frame, self.quality)
        import cv2
        if self.rotate == '180':
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        elif self.rotate == 'cw':
            frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
        elif self.rotate == 'ccw':
            frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            raise RuntimeError('JPEG 인코딩 실패')
        return buf.tobytes()

    def _encode_loop(self):
        last_enc, last_seq = 0.0, 0
        while not self._stop.is_set():
            if self.client_count() == 0:        # 접속자가 없으면 인코딩하지 않는다 (CPU 절약)
                self._stop.wait(0.1)
                continue
            # [수정 2026-12-16] 작업 지시 64: 다른 프로세스의 도킹 표시도 봄
            docking = self._docking or (
                self.writer is not None and self.writer.docking())
            fps = self.fps_docking if docking else self.fps
            if fps <= 0:                        # 도킹 중 송출 중지 (접속은 유지)
                self._stop.wait(0.1)
                continue
            wait = last_enc + 1.0 / fps - time.monotonic()
            if wait > 0:
                self._stop.wait(min(wait, 0.1))
                continue
            got = self.latest(last_seq, timeout=0.2)
            if got is None:
                continue
            last_seq, frame = got
            try:
                data = self._encode(frame)
            except Exception as e:
                self._log(f'JPEG 인코딩 오류: {e}')
                self._stop.wait(0.5)
                continue
            last_enc = time.monotonic()
            self.stats['encoded'] += 1
            with self._cond:
                self._jpeg, self._jpeg_seq = data, self._jpeg_seq + 1
                self._cond.notify_all()

    # ------------------------------------------------------------ 송출 서버
    @staticmethod
    def _close_sock(s):
        try:
            s.shutdown(socket.SHUT_RDWR)
        except Exception:
            pass
        try:
            s.close()
        except Exception:
            pass

    def _server_loop(self):
        logged = False
        while not self._stop.is_set():
            try:
                srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                srv.bind((self.bind, self.port))
                srv.listen(4)
            except OSError as e:
                if not logged:
                    self._log(f'송출 포트 {self.port} 를 열 수 없습니다: {e} (5초마다 다시 시도, 도킹은 계속 동작)')
                    logged = True
                try:
                    srv.close()
                except Exception:
                    pass
                if self._stop.wait(5.0):
                    return
                continue
            self.port = srv.getsockname()[1]
            self._server = srv
            self._log(f'송출 대기: {self.bind}:{self.port} ({self.width}x{self.height}, {self.fps:g} fps, 품질 {self.quality}, 접속 {self.max_clients}개)')
            srv.settimeout(0.5)
            while not self._stop.is_set():
                try:
                    conn, _ = srv.accept()
                except socket.timeout:
                    continue
                except OSError as e:
                    if self._stop.is_set():
                        break
                    self._log(f'접속 받기 오류: {e} (0.5초 뒤 서버 소켓을 다시 엽니다)')
                    break
                self._add_client(conn)
            self._close_sock(srv)
            if self._stop.wait(0.5):
                return

    def _add_client(self, conn):
        try:
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 128 * 1024)
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.settimeout(self.send_timeout)
        except OSError:
            pass
        ev = threading.Event()
        with self._clients_lock:
            while len(self._clients) >= self.max_clients:   # 새 접속이 옛 접속을 끊는다
                old, old_ev = self._clients.pop(0)
                old_ev.set()
                self._close_sock(old)
                self._log('새 접속이 와서 옛 접속을 끊음')
            self._clients.append((conn, ev))
        self.stats['accepted'] += 1
        self._log(f'손님 추적 접속 (접속 {self.client_count()}개)')
        threading.Thread(target=self._send_loop, args=(conn, ev), name='camhub-send', daemon=True).start()

    def _send_loop(self, conn, ev):
        with self._cond:
            last = self._jpeg_seq     # 옛 프레임은 보내지 않고 다음 새 프레임부터 (접속 직후 바로 옴)
        try:
            while not self._stop.is_set() and not ev.is_set():
                with self._cond:
                    while self._jpeg_seq == last and not ev.is_set() and not self._stop.is_set():
                        self._cond.wait(0.5)
                    if ev.is_set() or self._stop.is_set():
                        break
                    data, last = self._jpeg, self._jpeg_seq   # 최신 한 장만 (밀린 프레임은 버림)
                conn.sendall(data)
                self.stats['sent'] += 1
        except OSError:
            pass     # 끊김·송신 시간 초과
        finally:
            with self._clients_lock:
                self._clients = [(s, e) for s, e in self._clients if s is not conn]
            ev.set()
            self._close_sock(conn)


def real_camera_factory():
    """실제 pinkylib.Camera 를 만드는 함수를 돌려준다 (Pinky 에서만 있음).
    pinkylib.Camera 를 대역으로 바꾸기 전에 불러야 한다 (원래 클래스를 붙잡아 둔다)."""
    import pinkylib
    cls = pinkylib.Camera
    return lambda: cls()


# [수정 2026-12-16] 작업 지시 64: 신규. 허브를 혼자 실행
def main() -> int:
    """허브를 띄우고 SIGINT·SIGTERM·SIGHUP 이 올 때까지 돈다.

    Returns:
        종료 코드. 이미 떠 있거나 시작하지 못하면 1.
    """
    import shared_frames
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        if signal.getsignal(sig) != signal.SIG_IGN:  # nohup 이면 그대로 둠
            signal.signal(sig, lambda *_: stop.set())
    width, height = 640, 480  # aruco_dock.py 가 쓰는 크기
    try:
        factory = real_camera_factory()
        writer = shared_frames.FrameWriter(width, height)
    except (ImportError, OSError, shared_frames.AlreadyRunningError) as e:
        print(f'[카메라 허브] 시작하지 못함: {e}', file=sys.stderr, flush=True)
        return 1
    hub = CameraHub(
        factory, width, height, writer=writer,
        capture_max_fps=max(1.0, _env_float('CAMERA_CAPTURE_MAX_FPS', 15)))
    hub.start()
    print(f'[카메라 허브] 시작: 원본 화면 {writer.path}', flush=True)
    try:
        stop.wait()
    finally:
        hub.stop()
        writer.close()
        print('[카메라 허브] 끝', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
