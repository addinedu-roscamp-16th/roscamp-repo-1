"""Pinky Pro IMU(BNO055) 값 발행 노드(실기기 전용).

robot.launch.py 가 드라이버와 함께 띄운다(기본 켜짐, 끄기 imu:=false. 사용자
결정 2026-12-15). 가속도(m/s^2, 중력 포함)·각속도(rad/s)·자세를 imu_raw
(sensor_msgs/Imu)로 낸다. 기록용이며 위치 추정과 주행은 이 값을 쓰지 않는다.
센서가 없거나 읽기가 끊기면 경고하고 다시 시도한다. 자력계는 쓰지 않는다.
"""
# [수정 2026-12-15] 작업 지시 60: 새 파일(pinky_pro 의 pinky_imu_bno055 참고)
import collections
from collections.abc import Callable
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from frybot_mobile import bno055

# 늘 떠 있으므로 Pi CPU 와 I2C 점유를 줄이려고 원본(100 Hz)보다 낮춤. 바퀴
# 오도메트리(30 Hz)와 같으면 회전각 비교·기록에 충분함(실기기 CPU 확인 필요)
RATE_DEFAULT = 30.0  # Hz
RATE_MAX = 100.0  # Hz, 센서 융합 주기
# [수정 2026-12-17] 작업 지시 82(T-140): 충돌 감지를 켜면(read_rate > rate) 튄
# 값을 바로 다시 읽어 확인하고, 발행 사이에 지나간 충격을 다음 발행에 실음
REREADS = 2  # 튄 값 하나에 다시 읽는 횟수
HOLD_ACC = 3.0  # m/s^2, 기준에서 이보다 벗어난 값만 실음(추정)
RETRY_SEC = 10.0  # 초기화 실패 뒤 다시 시도하는 간격
LOST_SEC = 1.0  # 읽기가 이만큼 이어서 실패하면 다시 초기화
REPORT_SEC = 30.0  # 버린 비율을 로그에 남기는 간격
# 원본과 같은 값. 측정한 값이 아니므로 융합에 쓰기 전에 다시 정해야 함
COVARIANCE = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]


def _sleep(seconds: float) -> None:
    """쉰 뒤 ROS 가 종료 중이면 초기화를 그만두게 한다.

    Args:
        seconds: 쉬는 시간(s).

    Raises:
        ExternalShutdownException: 종료 신호를 받았을 때.
    """
    time.sleep(seconds)
    if not rclpy.ok():
        raise ExternalShutdownException()


class PinkyImu(Node):
    """BNO055 를 읽어 imu_raw 로 내는 노드."""

    def __init__(self, open_bus: Callable[[int], bno055.Bus]) -> None:
        """파라미터를 읽고 타이머를 건다(센서는 첫 주기에 연다).

        Args:
            open_bus: 버스 번호를 받아 버스를 여는 함수(smbus2.SMBus).
        """
        super().__init__('pinky_imu')
        self._open_bus = open_bus
        self._bus_number = self.declare_parameter('i2c_bus', 0).value
        self._address = self.declare_parameter(
            'i2c_address', bno055.ADDRESS).value
        # 로봇은 자기 /<robot>/tf 를 써서 프레임에 접두사가 없음(URDF imu_link)
        self._frame_id = self.declare_parameter('frame_id', 'imu_link').value
        rate = self.declare_parameter('rate', RATE_DEFAULT).value
        if not 0.0 < rate <= RATE_MAX:
            self.get_logger().warning(
                f'rate {rate} is out of (0, {RATE_MAX}], using {RATE_DEFAULT}')
            rate = RATE_DEFAULT
        self._rate = rate
        # [수정 2026-12-17] 작업 지시 82(T-140): 읽는 속도(Hz). 0 이면 rate 와
        # 같음(예전 동작). imu_raw 는 늘 rate 로 냄
        read = self.declare_parameter('read_rate', 0.0).value
        self._read_rate = min(max(read, rate), RATE_MAX)
        self._fast = self._read_rate > rate
        self._base = bno055.Baseline()
        self._peak = None  # (벗어난 크기, 시각, 값): 다음 발행에 실을 충격
        self._next_pub = 0.0  # time.monotonic 기준
        self._bus = None
        self._next_try = 0.0  # time.monotonic 기준
        self._failures = 0  # 이어서 실패한 읽기 수
        # [수정 2026-12-15] 작업 지시 61: I2C 값이 깨지는 로봇이 있어 튄 값을
        # 버리고, 버린 비율을 이유별로 남김
        self._filter = bno055.JumpFilter()
        self._counts = collections.Counter()  # 'ok' 또는 버린 이유 -> 횟수
        self._next_report = 0.0  # time.monotonic 기준
        self._publisher = self.create_publisher(Imu, 'imu_raw', 10)
        self.create_timer(1.0 / self._read_rate, self.tick)

    def tick(self) -> None:
        """한 주기: 연결돼 있으면 읽어 발행하고, 아니면 연결을 시도한다."""
        if self._bus is None:
            if time.monotonic() >= self._next_try:
                self._connect()
            return
        stamp = self.get_clock().now()
        try:
            sample = self._read()
        except (OSError, ValueError) as error:
            self._failures += 1
            self._count(getattr(error, 'reason', 'i2c'))
            if self._failures >= self._read_rate * LOST_SEC:
                self.get_logger().warning('IMU lost, initializing again')
                self.close()
            return
        self._failures = 0
        self._count('ok')
        if self._fast:
            picked = self._pick(stamp, sample)
            if picked is None:
                return
            stamp, sample = picked
        msg = Imu()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self._frame_id
        (msg.linear_acceleration.x, msg.linear_acceleration.y,
         msg.linear_acceleration.z) = sample.acceleration
        (msg.angular_velocity.x, msg.angular_velocity.y,
         msg.angular_velocity.z) = sample.angular_velocity
        msg.linear_acceleration_covariance = COVARIANCE
        msg.angular_velocity_covariance = COVARIANCE
        (msg.orientation.x, msg.orientation.y, msg.orientation.z,
         msg.orientation.w) = sample.orientation
        msg.orientation_covariance = COVARIANCE
        self._publisher.publish(msg)

    # [수정 2026-12-17] 작업 지시 82(T-140): 신규
    def _read(self) -> bno055.ImuSample:
        """한 번 읽는다. 빨리 읽을 때는 튄 값을 바로 다시 읽어 본다.

        센서 값은 10 ms 마다 바뀌고 한 번 읽는 데 약 3 ms 걸리므로, 실제
        충격이면 다시 읽어도 거의 같고 깨진 값이면 다르다.

        Raises:
            OSError: I2C 읽기 실패.
            ValueError: 깨진 값이거나, 다시 읽은 값과 맞지 않을 때.
        """
        for left in range(REREADS if self._fast else 0, -1, -1):
            try:
                return self._filter.check(
                    bno055.read(self._bus, self._address))
            except bno055.BadDataError as error:
                if error.reason != 'jump' or not left:
                    raise
        raise AssertionError('unreachable')

    # [수정 2026-12-17] 작업 지시 82(T-140): 신규
    def _pick(self, stamp, sample: bno055.ImuSample) -> tuple | None:
        """이번에 낼 값을 고른다.

        Args:
            stamp: 읽은 시각(노드 시계).
            sample: 읽은 값.

        Returns:
            (시각, 값). 발행할 때가 아니면 None. 지난 발행 뒤 HOLD_ACC 넘게
            벗어난 값이 있었으면 그중 가장 큰 값, 아니면 방금 읽은 값.
        """
        now = time.monotonic()
        off = self._base.off(sample.acceleration, now)
        size = math.hypot(*off) if off else 0.0
        if size > HOLD_ACC and (self._peak is None or size > self._peak[0]):
            self._peak = (size, stamp, sample)
        if now < self._next_pub:
            return None
        self._next_pub = max(self._next_pub + 1.0 / self._rate, now)
        peak, self._peak = self._peak, None
        return peak[1:] if peak else (stamp, sample)

    def _count(self, result: str) -> None:
        """읽기 결과를 세고 REPORT_SEC 마다 버린 비율을 남긴다.

        Args:
            result: 'ok' 또는 버린 이유.
        """
        self._counts[result] += 1
        if time.monotonic() < self._next_report:
            return
        total = self._counts.total()
        dropped = total - self._counts.pop('ok', 0)
        reasons = ', '.join(f'{k} {n}' for k, n in self._counts.most_common())
        self.get_logger().info(
            f'IMU dropped {dropped}/{total} reads '
            f'({100 * dropped / total:.1f} %) {reasons}'.rstrip())
        self._counts.clear()
        self._next_report = time.monotonic() + REPORT_SEC

    def _connect(self) -> None:
        """버스를 열고 센서를 초기화한다. 실패하면 RETRY_SEC 뒤로 미룬다."""
        where = f'/dev/i2c-{self._bus_number} 0x{self._address:02x}'
        try:
            self._bus = self._open_bus(self._bus_number)
            bno055.initialize(self._bus, self._address, sleep=_sleep)
        except (OSError, bno055.Bno055Error) as error:
            self.close()
            self._next_try = time.monotonic() + RETRY_SEC
            self.get_logger().warning(
                f'IMU not ready on {where}: {error}. '
                f'Retrying every {RETRY_SEC:.0f} s',
                throttle_duration_sec=60.0)
            return
        self._filter = bno055.JumpFilter()
        self._base, self._peak = bno055.Baseline(), None
        self._counts.clear()
        self._next_report = time.monotonic() + REPORT_SEC
        self.get_logger().info(
            f'IMU ready on {where}, imu_raw at {self._rate:.0f} Hz')

    def close(self) -> None:
        """버스를 닫는다(열려 있지 않으면 아무것도 하지 않음)."""
        self._failures = 0
        if self._bus is not None:
            self._bus.close()
            self._bus = None


def main(args: list[str] | None = None) -> None:
    """pinky_imu 노드를 띄운다. smbus2 가 없으면 안내만 남기고 끝낸다.

    Args:
        args: rclpy.init 에 넘길 명령행 인자.
    """
    rclpy.init(args=args)
    node = None
    try:
        # pinkylib(배터리)이 쓰는 라이브러리라 로봇에만 있음
        try:
            import smbus2
        except ImportError as error:
            rclpy.logging.get_logger('pinky_imu').error(
                f'smbus2 is not usable ({error}): no imu_raw. '
                'Check: python3 -c "import smbus2"')
            return
        node = PinkyImu(smbus2.SMBus)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except _rclpy.RCLError:
        # 종료 신호 뒤의 publish 실패만 정상 종료로 봄(pinky_driver T-62)
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
