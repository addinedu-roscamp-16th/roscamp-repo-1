"""BNO055 IMU 레지스터 해석과 초기화(ROS 없음, 버스는 밖에서 받음).

pinky_imu 노드가 쓴다. 레지스터·단위는 Bosch BST-BNO055-DS000-12 를 따른다.
"""
# [수정 2026-12-15] 작업 지시 60: 새 파일. pinky_pro(pinklab-art, Apache-2.0)의
# pinky_imu_bno055/src/main_node.cpp 순서를 참고해 Python 으로 새로 씀. 다른 점:
# 각속도를 rad/s 로 바꿈(원본은 deg/s 그대로), 기다림마다 시간 한도를 둠,
# 리셋 중 I2C 실패를 견딤, 칩 ID 와 쿼터니언 크기를 확인함.
# 동작 모드는 원본과 같은 IMU 모드로 고정(자력계 안 씀, 사용자 결정 2026-12-15)
from collections.abc import Callable
import math
import struct
import time
from typing import NamedTuple
from typing import Protocol

ADDRESS = 0x28
CHIP_ID = 0xA0

REG_CHIP_ID = 0x00
REG_DATA = 0x08  # 가속도 X 하위 바이트. 여기부터 쿼터니언 Z 까지 32바이트
# [수정 2026-12-17] 작업 지시 85(T-149): 각속도 X 부터 중력 Z 까지 32바이트.
# 선형가속도 + 중력 = 가속도라서, 의심값을 다른 자리에서 읽어 확인함
REG_CHECK = 0x14
REG_OPR_MODE = 0x3D
REG_PWR_MODE = 0x3E
REG_SYS_TRIGGER = 0x3F

RESET = 0x20  # SYS_TRIGGER 의 RST_SYS
POWER_NORMAL = 0x00
MODE_IMU = 0x08  # 가속도 + 자이로 융합(자력계는 꺼짐)
MODE_MASK = 0x0F  # OPR_MODE 의 모드 비트(나머지는 예약)

DATA_LEN = 32
# 리셋 뒤 UNIT_SEL(0x3B) 기본값은 가속도 m/s^2, 각속도 deg/s 임
ACC_LSB = 100.0  # 1 m/s^2
GYRO_LSB = 16.0  # 1 deg/s
QUAT_LSB = 16384.0  # 2^14
# [수정 2026-12-15] 작업 지시 61: pinky2 에서 I2C 값이 자주 깨져(주로 바이트의
# 맨 위 비트) 범위와 앞 값과의 뜀으로 거른다. 정상 값의 크기는 1.000 이었음
# (이전 0.1)
QUAT_NORM_TOLERANCE = 0.01
ACC_MAX = 40.0  # m/s^2, 융합 모드의 측정 범위 4 g
GYRO_MAX = 5.0  # rad/s, 로봇 회전 속도보다 훨씬 큼
# [수정 2026-12-17] 작업 지시 85(T-149): 세게 치면 6 rad/s 까지 돌아 위 한도에
# 걸림. 충돌 감지 중에는 센서의 측정 범위(2000도/초)까지 받고 따로 확인함
GYRO_FULL = 35.0  # rad/s
# 두 자리에서 읽은 가속도가 이 안이면 같은 값(추정, 실기기 확인 필요)
ACC_MATCH = 2.0  # m/s^2
# 앞 값과 이보다 다르면 다음 값이 비슷할 때만 받는다(한 번 튄 값은 버림)
ACC_JUMP = 5.0  # m/s^2
GYRO_JUMP = 0.5  # rad/s
ANGLE_JUMP = 0.2  # rad, 자세

RESET_SEC = 0.65  # 리셋 -> 동작까지(데이터시트 POR time)
POWER_SEC = 0.5  # 전원 모드를 쓴 뒤(원본과 같음)
POLL_SEC = 0.1
INIT_TIMEOUT_SEC = 5.0
READY_READS = 3  # 올바른 값을 이만큼 읽으면 준비된 것으로 봄


class Bno055Error(Exception):
    """센서가 BNO055 가 아니거나 시간 한도 안에 준비되지 않음."""


class BadDataError(ValueError):
    """읽은 값이 깨졌음. reason 은 버린 이유별로 셀 때 쓰는 짧은 이름."""

    def __init__(self, reason: str, message: str) -> None:
        """이유와 설명을 담는다.

        Args:
            reason: 'quaternion', 'range', 'jump', 'mode' 가운데 하나.
            message: 로그에 남길 설명.
        """
        super().__init__(message)
        self.reason = reason


class Bus(Protocol):
    """smbus2.SMBus 에서 쓰는 메서드만 적은 모양."""

    def read_byte_data(self, address: int, register: int) -> int:
        """레지스터 한 바이트를 읽는다."""

    def write_byte_data(self, address: int, register: int,
                        value: int) -> None:
        """레지스터 한 바이트를 쓴다."""

    def read_i2c_block_data(self, address: int, register: int,
                            length: int) -> list[int]:
        """이어진 레지스터를 읽는다(최대 32바이트)."""


class ImuSample(NamedTuple):
    """한 번 읽은 값. 축은 센서 축 그대로다."""

    acceleration: tuple[float, float, float]  # m/s^2, 중력 포함
    angular_velocity: tuple[float, float, float]  # rad/s
    orientation: tuple[float, float, float, float]  # x, y, z, w


def decode(data: bytes, gyro_max: float = GYRO_MAX) -> ImuSample:
    """0x08 부터 읽은 32바이트를 SI 단위로 바꾼다.

    배치(int16, 하위 바이트 먼저): 가속도 3, 지자기 3, 각속도 3, 오일러 3,
    쿼터니언 4(w, x, y, z). 지자기와 오일러는 쓰지 않는다.

    Args:
        data: 레지스터 값 32바이트.
        gyro_max: 각속도 한도(rad/s).

    Returns:
        가속도·각속도·자세.

    Raises:
        ValueError: 길이가 다를 때.
        BadDataError: 쿼터니언 크기가 1 이 아니거나 가속도·각속도가 한도를
            넘을 때. 설정 모드로 돌아가면 값이 모두 0 이라 여기서 걸린다.
    """
    _check_length(data)
    raw = struct.unpack('<3h6x3h6x4h', data)
    return _sample(raw[:3], raw[3:6], raw[6:], gyro_max)


# [수정 2026-12-17] 작업 지시 85(T-149): 아래 셋은 decode 에서 나눔과 신규
def decode_check(data: bytes, gyro_max: float = GYRO_FULL) -> ImuSample:
    """REG_CHECK 부터 읽은 32바이트를 decode 와 같은 값으로 바꾼다.

    배치: 각속도 3, 오일러 3, 쿼터니언 4, 선형가속도 3, 중력 3.

    Args:
        data: 레지스터 값 32바이트.
        gyro_max: 각속도 한도(rad/s).

    Raises:
        ValueError: 길이가 다르거나 값이 깨졌을 때(decode 와 같음).
    """
    _check_length(data)
    raw = struct.unpack('<3h6x4h3h3h', data)
    acc = [a + b for a, b in zip(raw[7:10], raw[10:], strict=True)]
    return _sample(acc, raw[:3], raw[3:7], gyro_max)


def _check_length(data: bytes) -> None:
    """길이가 다르면 ValueError."""
    if len(data) != DATA_LEN:
        raise ValueError(f'BNO055 data is {len(data)} bytes, not {DATA_LEN}')


def _sample(acc, gyro, quat, gyro_max: float) -> ImuSample:
    """원값을 SI 단위로 바꾸고 크기와 범위를 본다."""
    w, x, y, z = (value / QUAT_LSB for value in quat)
    norm = math.hypot(w, x, y, z)
    if abs(norm - 1.0) > QUAT_NORM_TOLERANCE:
        raise BadDataError('quaternion',
                           f'BNO055 quaternion norm is {norm:.3f}, not 1')
    sample = ImuSample(
        acceleration=tuple(value / ACC_LSB for value in acc),
        angular_velocity=tuple(
            math.radians(value / GYRO_LSB) for value in gyro),
        orientation=(x, y, z, w))
    if (max(map(abs, sample.acceleration)) > ACC_MAX
            or max(map(abs, sample.angular_velocity)) > gyro_max):
        raise BadDataError('range', f'BNO055 value is out of range: {sample}')
    return sample


def close(a: ImuSample, b: ImuSample, acc: float = ACC_JUMP) -> bool:
    """두 값이 이어진 움직임으로 볼 만큼 가까운지 본다.

    Args:
        a: 한 값.
        b: 다른 값.
        acc: 가속도 차이의 한도(m/s^2).
    """
    # q 와 -q 는 같은 자세
    dot = abs(sum(p * q for p, q in zip(a.orientation, b.orientation,
                                         strict=True)))
    return (math.dist(a.acceleration, b.acceleration) <= acc
            and math.dist(a.angular_velocity, b.angular_velocity) <= GYRO_JUMP
            and 2 * math.acos(min(1.0, dot)) <= ANGLE_JUMP)


class JumpFilter:
    """한 번 튄 값을 버린다.

    앞 값에서 크게 벗어난 값은 우선 버리고 기억한다. 다음 값이 기억한 값과
    비슷하면 실제 움직임으로 보고 받는다. 한도보다 작은 깨짐과, 같은 모양으로
    두 번 이어진 깨짐은 거르지 못한다.
    """

    def __init__(self) -> None:
        """기준 값 없이 시작한다."""
        self._last = None
        self._suspect = None

    def check(self, sample: ImuSample) -> ImuSample:
        """값을 받거나 버린다.

        Args:
            sample: 새로 읽은 값.

        Returns:
            받은 값(sample 그대로).

        Raises:
            BadDataError: 앞 값에서 튀었을 때.
        """
        near = [old for old in (self._last, self._suspect) if old is not None]
        # 첫 값도 기준이 없으므로 다음 값이 맞을 때까지 미룬다
        if not any(close(sample, old) for old in near):
            self._suspect = sample
            raise BadDataError('jump', 'BNO055 value jumped')
        return self.accept(sample)

    # [수정 2026-12-17] 작업 지시 85(T-149): 아래 둘은 신규(따로 확인할 때)
    def far(self, sample: ImuSample) -> bool:
        """마지막으로 받은 값에서 튀었는지(받은 값이 없으면 True)."""
        return self._last is None or not close(sample, self._last)

    def accept(self, sample: ImuSample) -> ImuSample:
        """확인한 값을 새 기준으로 받는다."""
        self._last, self._suspect = sample, None
        return sample


# [수정 2026-12-17] 작업 지시 82(T-140): 신규. 충격 감지용
class Baseline:
    """평소 가속도(중력 포함)를 천천히 따라가며 벗어난 양을 잰다.

    벗어난 값이 크면 기준에 섞지 않는다. 로봇이 기울거나 넘어져 벗어난 채로
    RESET_SEC 이상 이어지면 그 값을 새 기준으로 삼는다.
    """

    SETTLE = 10        # 처음 이만큼은 평균만 냄(벗어난 양은 None)
    GAIN = 0.03        # 새 값을 섞는 비율(30 Hz 에서 약 1초)
    MIX = 2.5          # m/s^2, 이보다 벗어난 값은 섞지 않음
    RESET_SEC = 2.0

    def __init__(self) -> None:
        """기준 없이 시작한다."""
        self._mean, self._count, self._good = (0.0, 0.0, 0.0), 0, 0.0

    # [수정 2026-12-17] 작업 지시 85(T-149): 신규
    def gap(self, acc: tuple) -> float:
        """기준에서 벗어난 크기(기준은 안 바꿈). 기준이 없으면 0."""
        if self._count < self.SETTLE:
            return 0.0
        return math.dist(acc, self._mean)

    def off(self, acc: tuple, now: float) -> tuple | None:
        """기준에서 벗어난 벡터(m/s^2). 기준이 아직 없으면 None.

        Args:
            acc: 가속도 (x, y, z).
            now: 단조 시계(초).
        """
        if self._count and now - self._good > self.RESET_SEC:
            self._count = 0
        if self._count < self.SETTLE:
            self._count += 1
            k = 1.0 / self._count
            self._mean = tuple(m + k * (a - m) for a, m in
                               zip(acc, self._mean, strict=True))
            self._good = now
            return None
        d = tuple(a - m for a, m in zip(acc, self._mean, strict=True))
        if math.hypot(*d) <= self.MIX:
            self._mean = tuple(m + self.GAIN * v for m, v in
                               zip(self._mean, d, strict=True))
            self._good = now
        return d


def _wait_for(check: Callable[[], bool], what: str, deadline: float,
              sleep: Callable[[float], None],
              clock: Callable[[], float]) -> None:
    """준비될 때까지 POLL_SEC 마다 check 를 부른다.

    Args:
        check: 준비됐으면 True 를 돌려주는 함수. I2C 실패와 깨진 값은 아직
            준비되지 않은 것으로 본다.
        what: 실패 설명에 쓸 이름.
        deadline: clock 기준 한도 시각(s).
        sleep: 쉬는 함수.
        clock: 단조 시계.

    Raises:
        Bno055Error: 한도까지 준비되지 않을 때.
    """
    while True:
        last = 'not ready'
        try:
            if check():
                return
        except (OSError, ValueError) as error:
            last = str(error)
        if clock() >= deadline:
            raise Bno055Error(f'{what} is not ready in time (last: {last})')
        sleep(POLL_SEC)


def initialize(bus: Bus, address: int = ADDRESS,
               timeout: float = INIT_TIMEOUT_SEC,
               sleep: Callable[[float], None] = time.sleep,
               clock: Callable[[], float] = time.monotonic) -> None:
    """센서를 리셋하고 IMU 융합 값이 나올 때까지 기다린다.

    [수정 2026-12-15] 작업 지시 61: 상태 레지스터(0x39, 0x3A) 대신 값 블록의
    쿼터니언으로 판정한다. pinky2 에서 상태가 1(오류)로 읽히는 동안에도 값은
    올바르게 나왔다.

    Args:
        bus: I2C 버스.
        address: 센서 주소.
        timeout: 리셋부터 융합 시작까지의 한도(s).
        sleep: 쉬는 함수(시험에서 바꿈).
        clock: 단조 시계(시험에서 바꿈).

    Raises:
        OSError: 첫 읽기부터 I2C 응답이 없을 때(센서 없음·주소 다름).
        Bno055Error: 칩 ID 가 다르거나 한도 안에 준비되지 않을 때.
    """
    chip = bus.read_byte_data(address, REG_CHIP_ID)
    if chip != CHIP_ID:
        raise Bno055Error(f'chip id is 0x{chip:02x}, not 0x{CHIP_ID:02x}')
    deadline = clock() + timeout
    try:
        bus.write_byte_data(address, REG_SYS_TRIGGER, RESET)
    except OSError:
        pass  # 바로 리셋돼 응답이 없을 수 있음. 아래 대기에서 판정함
    sleep(RESET_SEC)
    _wait_for(lambda: bus.read_byte_data(address, REG_CHIP_ID) == CHIP_ID,
              'chip', deadline, sleep, clock)
    bus.write_byte_data(address, REG_PWR_MODE, POWER_NORMAL)
    sleep(POWER_SEC)
    bus.write_byte_data(address, REG_OPR_MODE, MODE_IMU)
    good = 0

    def fusion_ready() -> bool:
        nonlocal good
        try:
            mode = bus.read_byte_data(address, REG_OPR_MODE) & MODE_MASK
            if mode != MODE_IMU:
                raise BadDataError('mode', f'mode is 0x{mode:02x}')
            read(bus, address)
        except (OSError, ValueError):
            # 모드 쓰기가 깨졌을 수 있어 다시 쓴다(원본도 반복해서 씀)
            bus.write_byte_data(address, REG_OPR_MODE, MODE_IMU)
            raise
        good += 1
        return good >= READY_READS

    _wait_for(fusion_ready, 'fusion', deadline, sleep, clock)


def read(bus: Bus, address: int = ADDRESS) -> ImuSample:
    """센서 값을 한 번 읽는다.

    Args:
        bus: I2C 버스.
        address: 센서 주소.

    Returns:
        가속도·각속도·자세.

    Raises:
        OSError: I2C 읽기 실패.
        ValueError: 값이 올바르지 않을 때(decode).
    """
    data = bus.read_i2c_block_data(address, REG_DATA, DATA_LEN)
    return decode(bytes(data))
