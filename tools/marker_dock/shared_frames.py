"""카메라 허브의 원본 화면을 다른 프로세스에 넘기는 공유 메모리.

[수정 2026-12-16] 작업 지시 64: 신규. 쓰는 쪽(FrameWriter, camera_hub.py)은
하나, 읽는 쪽(FrameReader, aruco_dock_counter.py)은 여럿이어도 된다.

/dev/shm 의 파일을 mmap 한다(권한 600). Python 3.12 의
multiprocessing.shared_memory 는 읽는 쪽이 끝날 때 파일을 지워 쓰지 않는다.

화면 칸 3개를 돌려 쓰고, 칸마다 장 번호와 찍은 시각(time.monotonic, 같은
기기의 프로세스끼리 비교 가능)을 둔다. 쓰는 동안 장 번호를 0 으로 두므로,
읽는 쪽은 복사 앞뒤의 장 번호가 같을 때만 그 화면을 쓴다. 같은 칸은 세 장
뒤에야 다시 쓰여, 읽는 동안 덮일 일은 거의 없다.

파일 모양: 앞 4096바이트는 8바이트 칸(아래 _U·_F 번호), 그 뒤로 화면 3장.
"""
import fcntl
import mmap
import os
import time

import numpy as np

DEFAULT_PATH = '/dev/shm/frybot_front_camera'
HEADER = 4096
SLOTS = 3
MAGIC = 0x46425943414D3031
# 머리 부분의 8바이트 칸 번호. 정수: 형식 표시, 너비, 높이, 마지막 장 번호,
# 칸별 장 번호(3). 실수: 칸별 찍은 시각(3), 도킹 중 표시의 만료 시각
_U_MAGIC, _U_WIDTH, _U_HEIGHT, _U_LATEST, _U_SEQ = 0, 1, 2, 3, 4
_F_TIME, _F_DOCKING = 8, 11
DOCKING_HOLD_SEC = 1.5  # 도킹 표시가 이 시간 안에 새로 오지 않으면 풀림


def shared_path() -> str:
    """공유 메모리 파일 이름(환경변수 CAMERA_SHM 으로 바꿈)."""
    return os.environ.get('CAMERA_SHM') or DEFAULT_PATH


class AlreadyRunningError(RuntimeError):
    """같은 파일에 쓰는 허브가 이미 있다."""


class FrameWriter:
    """화면을 공유 메모리에 쓴다. 한 기기에 하나만 만들 수 있다."""

    def __init__(self, width: int, height: int, path: str | None = None):
        """잠금을 잡고 새 파일을 만든다.

        Args:
            width: 화면 너비.
            height: 화면 높이.
            path: 파일 이름. 없으면 shared_path().

        Raises:
            AlreadyRunningError: 다른 허브가 쓰고 있음.
            OSError: 파일을 만들 수 없음.
        """
        self.path = path or shared_path()
        self.shape = (height, width, 3)
        # 잠금은 프로세스가 죽으면 커널이 풀어 줌(잠금 파일은 지우지 않음)
        self._lock = os.open(self.path + '.lock',
                             os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
        try:
            fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            os.close(self._lock)
            raise AlreadyRunningError(
                f'카메라 허브가 이미 실행 중입니다({self.path})') from None
        try:
            self._create(width, height)
        except OSError:
            os.close(self._lock)
            raise

    def _create(self, width, height) -> None:
        size = HEADER + SLOTS * width * height * 3
        # 다 만든 뒤 이름을 바꿔, 읽는 쪽이 만들다 만 파일을 보지 않게 함
        temp = self.path + '.new'
        if os.path.lexists(temp):
            os.unlink(temp)
        fd = os.open(temp, os.O_RDWR | os.O_CREAT | os.O_EXCL, 0o600)
        try:
            os.posix_fallocate(fd, 0, size)
            self._ints, self._floats, self._slots = _views(
                mmap.mmap(fd, size), self.shape)
        finally:
            os.close(fd)
        self._ints[_U_WIDTH], self._ints[_U_HEIGHT] = width, height
        self._ints[_U_MAGIC] = MAGIC
        os.replace(temp, self.path)

    def write(self, frame: np.ndarray, stamp: float) -> None:
        """화면 한 장을 다음 칸에 쓴다.

        Args:
            frame: 높이 x 너비 x 3, uint8.
            stamp: 찍은 시각(time.monotonic).

        Raises:
            ValueError: 화면 크기나 형식이 다름.
        """
        if frame.shape != self.shape or frame.dtype != np.uint8:
            raise ValueError(f'화면 형식이 다름: {frame.shape} {frame.dtype}')
        seq = int(self._ints[_U_LATEST]) + 1
        i = seq % SLOTS
        self._ints[_U_SEQ + i] = 0
        np.copyto(self._slots[i], frame)
        self._floats[_F_TIME + i] = stamp
        self._ints[_U_SEQ + i] = seq
        self._ints[_U_LATEST] = seq

    def docking(self) -> bool:
        """읽는 쪽이 도킹 중이라고 알렸는지."""
        return time.monotonic() < self._floats[_F_DOCKING]

    def close(self) -> None:
        """파일을 지우고 잠금을 푼다. 읽는 쪽은 화면 없음으로 본다."""
        if self._lock is None:
            return
        try:
            os.unlink(self.path)
        except FileNotFoundError:
            pass
        os.close(self._lock)
        self._lock = None


class FrameReader:
    """공유 메모리의 최신 화면을 읽는다. 허브가 다시 뜨면 스스로 이어진다."""

    def __init__(self, path: str | None = None):
        """읽을 파일을 정한다. 아직 없어도 된다."""
        self.path = path or shared_path()
        self._inode = None
        self._ints = self._floats = self._slots = None
        self._last = 0  # 마지막으로 준 장 번호

    def _attach(self) -> bool:
        """파일이 있으면 연결한다. 허브가 새로 만든 파일이면 바꿔 연결."""
        try:
            inode = os.stat(self.path).st_ino
            if inode == self._inode:
                return True
            self._inode = None
            fd = os.open(self.path, os.O_RDWR | os.O_NOFOLLOW)
        except OSError:  # 없거나(허브 꺼짐) 권한 없음
            self._inode = None
            return False
        try:
            info = os.fstat(fd)
            buf = mmap.mmap(fd, info.st_size)
        except (OSError, ValueError):
            return False
        finally:
            os.close(fd)
        if len(buf) < HEADER:
            return False
        head = np.frombuffer(buf, np.uint64, HEADER // 8)
        shape = (int(head[_U_HEIGHT]), int(head[_U_WIDTH]), 3)
        if (head[_U_MAGIC] != MAGIC
                or len(buf) != HEADER + SLOTS * shape[0] * shape[1] * 3):
            return False
        self._ints, self._floats, self._slots = _views(buf, shape)
        self._inode, self._last = info.st_ino, 0
        return True

    def age(self) -> float:
        """최신 화면이 몇 초 전 것인지. 허브나 화면이 없으면 무한대."""
        if not self._attach():
            return float('inf')
        seq = int(self._ints[_U_LATEST])
        if seq == 0:
            return float('inf')
        return time.monotonic() - float(self._floats[_F_TIME + seq % SLOTS])

    def read(self, max_age: float) -> np.ndarray | None:
        """아직 주지 않은 최신 화면의 복사본.

        Args:
            max_age: 이보다 오래된 화면(초)은 주지 않는다.

        Returns:
            화면. 새 화면이 없거나, 오래됐거나, 읽는 동안 바뀌었으면 None.
        """
        if not self._attach():
            return None
        seq = int(self._ints[_U_LATEST])
        i = seq % SLOTS
        if seq == self._last or self._ints[_U_SEQ + i] != seq:
            return None
        if time.monotonic() - self._floats[_F_TIME + i] > max_age:
            return None
        frame = self._slots[i].copy()
        if self._ints[_U_SEQ + i] != seq:
            return None
        self._last = seq
        return frame

    def set_docking(self, docking: bool) -> None:
        """도킹 중임을 허브에 알린다. 잠시 뒤 풀리므로 되풀이해 부른다."""
        if self._attach():
            self._floats[_F_DOCKING] = (
                time.monotonic() + DOCKING_HOLD_SEC if docking else 0.0)


def _views(buf, shape) -> tuple:
    """머리의 정수·실수 칸과 화면 칸을 같은 메모리의 배열로 준다."""
    ints = np.frombuffer(buf, np.uint64, HEADER // 8)
    floats = np.frombuffer(buf, np.float64, HEADER // 8)
    slots = np.frombuffer(buf, np.uint8, offset=HEADER).reshape(SLOTS, *shape)
    return ints, floats, slots
