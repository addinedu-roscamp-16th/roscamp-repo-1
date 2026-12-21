"""BNO055 해석·초기화와 pinky_imu 노드의 실패 처리(가짜 I2C)."""
# [수정 2026-12-15] 작업 지시 60: 새 파일. 61: 깨진 값 거르기, 버린 비율
import math
import struct
import sys

import pytest
import rclpy

from frybot_mobile import bno055
from frybot_mobile import collision
from frybot_mobile import pinky_imu

NO_REPLY = OSError(121, 'Remote I/O error')


def _frame(acc=(0, 0, 981), gyro=(0, 0, 0), quat=(16384, 0, 0, 0)) -> bytes:
    """원본 배치의 32바이트. 쓰지 않는 지자기·오일러는 눈에 띄는 값."""
    return struct.pack('<16h', *acc, 111, 222, 333, *gyro, 444, 555, 666,
                       *quat)


def _check(data: bytes) -> bytes:
    """_frame 과 같은 순간의 확인 블록(선형가속도 + 중력 = 가속도)."""
    raw = struct.unpack('<16h', data)
    return struct.pack('<16h', *raw[6:9], 444, 555, 666, *raw[12:],
                       raw[0], raw[1], raw[2] - 980, 0, 0, 980)


class _Clock:
    """sleep 한 만큼만 가는 시계."""

    def __init__(self) -> None:
        self.now = 0.0

    def sleep(self, seconds: float) -> None:
        self.now += seconds

    def __call__(self) -> float:
        return self.now


class _Bus:
    """BNO055 대역. 리셋 중 무응답과 늦은 융합 시작을 흉내 낸다."""

    def __init__(self, chip=bno055.CHIP_ID, reset_failures=0,
                 mode_writes_needed=1) -> None:
        self.chip = chip
        self.reset_failures = reset_failures
        self.mode_writes_needed = mode_writes_needed
        self.writes = []
        self.data = _frame()
        self.closed = False

    def read_byte_data(self, address, register):
        assert address == bno055.ADDRESS
        if register == bno055.REG_CHIP_ID:
            # 리셋(첫 쓰기) 뒤에만 무응답
            if self.writes and self.reset_failures > 0:
                self.reset_failures -= 1
                raise NO_REPLY
            return self.chip
        # 상태 레지스터(0x39, 0x3A)는 읽지 않아야 함
        assert register == bno055.REG_OPR_MODE
        done = self.writes.count((0x3D, 0x08)) >= self.mode_writes_needed
        return 0x88 if done else 0x80  # 맨 위 비트가 깨져도 모드는 맞음

    def write_byte_data(self, address, register, value):
        self.writes.append((register, value))

    def read_i2c_block_data(self, address, register, length):
        # [수정 2026-12-17] 작업 지시 85(T-149): 확인 블록(0x14)도 냄
        assert register in (0x08, 0x14) and length == 32
        if isinstance(self.data, Exception):
            raise self.data
        return list(self.data if register == 0x08 else _check(self.data))

    def close(self):
        self.closed = True


def test_decode_units_and_layout():
    """가속도 /100, 각속도 /16 deg/s -> rad/s, 쿼터니언 w 먼저."""
    sample = bno055.decode(_frame(acc=(100, -200, 981), gyro=(16, -32, 1440),
                                  quat=(0, 0, 0, -16384)))
    assert sample.acceleration == pytest.approx((1.0, -2.0, 9.81))
    assert sample.angular_velocity == pytest.approx(
        (math.radians(1), math.radians(-2), math.pi / 2))
    assert sample.orientation == pytest.approx((0.0, 0.0, -1.0, 0.0))


def test_decode_little_endian_bytes():
    """바이트를 직접 놓아도 같은 값(하위 바이트 먼저)."""
    data = bytearray(32)
    data[0:2] = b'\x9c\xff'  # -100 -> -1.0 m/s^2
    data[16:18] = b'\x10\x00'  # 16 -> 1 deg/s
    data[24:26] = b'\x00\x40'  # 16384 -> w 1.0
    sample = bno055.decode(bytes(data))
    assert sample.acceleration[0] == pytest.approx(-1.0)
    assert sample.angular_velocity[2] == pytest.approx(math.radians(1))
    assert sample.orientation == (0.0, 0.0, 0.0, 1.0)


@pytest.mark.parametrize('data', [b'', bytes(31), bytes(32), b'\xff' * 32])
def test_decode_rejects_bad_data(data):
    """길이가 다르거나 모두 0·0xFF 인 값은 받지 않는다."""
    with pytest.raises(ValueError):
        bno055.decode(data)


def test_initialize_order():
    """리셋 -> 일반 전원 -> IMU 모드 순서로 쓴다."""
    bus, clock = _Bus(), _Clock()
    bno055.initialize(bus, sleep=clock.sleep, clock=clock)
    assert bus.writes == [(0x3F, 0x20), (0x3E, 0x00), (0x3D, 0x08)]
    assert clock.now == pytest.approx(0.65 + 0.5 + 0.1 * 2)


def test_initialize_survives_reset_and_rewrites_mode():
    """리셋 중 무응답을 견디고, 융합이 돌 때까지 모드를 다시 쓴다."""
    bus, clock = _Bus(reset_failures=3, mode_writes_needed=3), _Clock()
    bno055.initialize(bus, sleep=clock.sleep, clock=clock)
    assert bus.writes.count((0x3D, 0x08)) == 3


@pytest.mark.parametrize('kwargs', [
    {'reset_failures': 10**6}, {'mode_writes_needed': 10**6}])
def test_initialize_times_out(kwargs):
    """준비되지 않으면 한도에서 멈춘다(원본은 끝없이 기다림)."""
    clock = _Clock()
    with pytest.raises(bno055.Bno055Error):
        bno055.initialize(_Bus(**kwargs), timeout=5.0, sleep=clock.sleep,
                          clock=clock)
    assert 5.0 <= clock.now < 5.3


def test_initialize_rejects_other_chip():
    """칩 ID 가 다르면 아무것도 쓰지 않는다."""
    bus = _Bus(chip=0x00)
    with pytest.raises(bno055.Bno055Error):
        bno055.initialize(bus)
    assert bus.writes == []


@pytest.mark.parametrize('kwargs, reason', [
    ({'quat': (16384, 0, 0, 1 << 13)}, 'quaternion'),
    ({'quat': (16384 - 256, 0, 0, 0)}, 'quaternion'),
    ({'acc': (0, 0, 981 - 32768)}, 'range'),
    ({'gyro': (0, 0, 10 - 32768)}, 'range'),
    ({'gyro': (0, 0, 16 * 300)}, 'range')])
def test_decode_rejects_broken_bits(kwargs, reason):
    """비트가 깨져 한도를 넘은 값은 이유와 함께 버린다."""
    with pytest.raises(bno055.BadDataError) as caught:
        bno055.decode(_frame(**kwargs))
    assert caught.value.reason == reason


def _passed(frames) -> list[int]:
    """JumpFilter 를 지난 프레임의 번호."""
    jump_filter = bno055.JumpFilter()
    kept = []
    for i, frame in enumerate(frames):
        try:
            jump_filter.check(bno055.decode(frame))
            kept.append(i)
        except bno055.BadDataError as error:
            assert error.reason == 'jump'
    return kept


@pytest.mark.parametrize('spike', [
    {'acc': (0, 0, 981 + 1024)}, {'gyro': (0, 0, 16 * 64)},
    {'quat': (15137, 0, 0, 6270)}])
def test_jump_filter_drops_one_spike(spike):
    """한 번 튄 값만 버리고, 첫 값은 다음 값이 맞을 때까지 미룬다."""
    good = _frame()
    assert _passed([good, good, _frame(**spike), good, good]) == [1, 3, 4]


def test_jump_filter_accepts_real_motion():
    """크게 바뀐 값이 이어지면 실제 움직임이므로 두 번째부터 받는다."""
    good, fast = _frame(), _frame(gyro=(0, 0, 16 * 60))
    assert _passed([good, good, fast, fast, fast]) == [1, 3, 4]


def test_jump_filter_keeps_small_errors():
    """한도보다 작은 깨짐(하위 바이트 맨 위 비트)은 거르지 못한다."""
    good = _frame()
    assert _passed([good, good, _frame(gyro=(0, 0, 128)), good]) == [1, 2, 3]


def test_initialize_waits_for_valid_data():
    """모드가 맞아도 값이 모두 0 이면 준비되지 않은 것으로 본다."""
    bus, clock = _Bus(), _Clock()
    bus.data = bytes(32)
    with pytest.raises(bno055.Bno055Error, match='fusion'):
        bno055.initialize(bus, sleep=clock.sleep, clock=clock)


@pytest.fixture(name='make_node')
def _make_node(monkeypatch, tmp_path):
    """이 PC 안에서만 보이는 노드를 만들고 발행 메시지를 모은다."""
    monkeypatch.setattr(pinky_imu, 'RAW_FILE', str(tmp_path / 'hits.csv'))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setattr(pinky_imu.time, 'sleep', lambda s: None)
    rclpy.init(domain_id=99)
    nodes = []

    def make(open_bus):
        node = pinky_imu.PinkyImu(open_bus)
        node.sent = []
        monkeypatch.setattr(node._publisher, 'publish', node.sent.append)
        nodes.append(node)
        return node

    yield make
    for node in nodes:
        node.destroy_node()
    rclpy.try_shutdown()


def test_node_publishes(make_node):
    """첫 주기에 연결하고 다음 주기부터 발행한다."""
    bus = _Bus()
    opened = []
    node = make_node(lambda number: opened.append(number) or bus)
    node.tick()
    node.tick()
    node.tick()
    assert opened == [0]
    assert len(node.sent) == 1
    assert node.sent[0].header.frame_id == 'imu_link'
    assert node.sent[0].linear_acceleration.z == pytest.approx(9.81)
    assert node.sent[0].orientation.w == 1.0


def test_node_waits_before_retry(make_node, monkeypatch):
    """버스를 못 열면 죽지 않고 RETRY_SEC 뒤에만 다시 연다."""
    now = [100.0]
    monkeypatch.setattr(pinky_imu.time, 'monotonic', lambda: now[0])
    tries = []

    def fail(number):
        tries.append(number)
        raise FileNotFoundError(2, 'No such file')

    node = make_node(fail)
    node.tick()
    node.tick()
    assert len(tries) == 1
    now[0] += pinky_imu.RETRY_SEC
    node.tick()
    assert len(tries) == 2
    assert node.sent == []


@pytest.mark.parametrize('bad', [NO_REPLY, bytes(32)])
def test_node_reinitializes_after_lost_reads(make_node, bad):
    """한 번 실패는 건너뛰고, 1초 이어지면 다시 초기화한다."""
    buses = []

    def open_bus(_number):
        buses.append(_Bus())
        return buses[-1]

    node = make_node(open_bus)
    node.tick()
    node.tick()
    good, buses[0].data = buses[0].data, bad
    node.tick()
    buses[0].data = good
    node.tick()
    assert len(node.sent) == 1 and not buses[0].closed
    buses[0].data = bad
    for _ in range(int(pinky_imu.RATE_DEFAULT * pinky_imu.LOST_SEC)):
        node.tick()
    assert buses[0].closed
    for _ in range(3):
        node.tick()
    assert len(buses) == 2 and len(node.sent) == 2


def test_node_reports_drop_ratio(make_node, monkeypatch):
    """REPORT_SEC 마다 버린 비율과 이유를 남기고 다시 센다."""
    now = [100.0]
    monkeypatch.setattr(pinky_imu.time, 'monotonic', lambda: now[0])
    bus = _Bus()
    node = make_node(lambda number: bus)
    logs = []
    node.tick()
    monkeypatch.setattr(node.get_logger(), 'info', logs.append)
    good = bus.data
    for data in (good, good, good, NO_REPLY, bytes(32), good, good):
        bus.data = data
        node.tick()
    assert logs == []
    now[0] += pinky_imu.REPORT_SEC
    node.tick()
    assert len(logs) == 1 and 'dropped 3/8 reads (37.5 %)' in logs[0]
    assert all(word in logs[0] for word in ('i2c 1', 'quaternion 1', 'jump 1'))


# [수정 2026-12-17] 작업 지시 82(T-140): 충돌 감지를 켰을 때의 빠른 읽기
class _Fast:
    """100 Hz 로 읽는 노드와 시계. 읽을 때마다 프레임을 차례로 준다."""

    def __init__(self, make_node, monkeypatch) -> None:
        self.now, self.queue = 100.0, []
        monkeypatch.setattr(pinky_imu.time, 'monotonic', lambda: self.now)
        bus = self.bus = _Bus()
        read = bus.read_i2c_block_data

        def take(address, register, length):
            if self.queue:
                bus.data = self.queue.pop(0)
            return read(address, register, length)

        bus.read_i2c_block_data = take
        node = self.node = make_node(lambda number: bus)
        node._read_rate, node._fast = 100.0, True
        node.tick()
        self.run(0.5)
        node.sent.clear()

    def run(self, sec: float, *frames) -> list:
        """FRAMES 를 먼저 읽히고, 남은 시간은 평소 값. 낸 x 가속도를 준다."""
        n = len(self.node.sent)
        self.queue = list(frames)
        for _ in range(round(sec * 100)):
            if not self.queue:
                self.bus.data = _frame()
            self.now += 0.01
            self.node.tick()
        return [round(m.linear_acceleration.x, 1)
                for m in self.node.sent[n:]]


def test_fast_read_still_publishes_thirty_hz(make_node, monkeypatch):
    """읽기만 100 Hz 이고 발행은 30 Hz 그대로."""
    assert 29 <= len(_Fast(make_node, monkeypatch).run(1.0)) <= 31


@pytest.mark.parametrize('ticks', [1, 2, 3])
def test_short_impact_reaches_the_topic(make_node, monkeypatch, ticks):
    """10~30 ms 충격은 발행 사이에 끝나도 가장 큰 값으로 실린다."""
    node = _Fast(make_node, monkeypatch)
    hit = _frame(acc=(-900, 0, 981))
    # 튄 첫 값은 바로 다시 읽으므로 한 번 더 같은 값이 읽힘
    out = node.run(0.5, hit, hit, *[hit] * (ticks - 1))
    assert out.count(-9.0) >= 1 and out[-1] == 0.0


# [수정 2026-12-17] 작업 지시 85(T-149): 아래 여섯은 신규
@pytest.mark.parametrize('z', [512, 640, 672])
@pytest.mark.parametrize('reads', [1, 2, 3, 4, 8])
def test_repeated_corruption_of_the_value_block(make_node, monkeypatch, z,
                                                reads):
    """같은 모양으로 이어 깨져도(5.12, 6.40, 6.72) 확인 블록과 달라 버린다."""
    node = _Fast(make_node, monkeypatch)
    real, left = node.bus.read_i2c_block_data, [reads]

    def read(address, register, length):
        data = real(address, register, length)
        if register == 0x08 and left[0]:
            left[0] -= 1
            return list(_frame(acc=(0, 0, 981 - z)))
        return data

    monkeypatch.setattr(node.bus, 'read_i2c_block_data', read)
    node.run(0.5)
    assert left == [0]
    assert {round(m.linear_acceleration.z, 2) for m in node.node.sent} \
        == {9.81}


@pytest.mark.parametrize('z', [512, 640, 672])
def test_both_blocks_broken_the_same_way_is_never_strong(
        make_node, monkeypatch, z):
    """두 블록이 똑같이 깨지면 통과하지만 강한 충격은 아니다."""
    node = _Fast(make_node, monkeypatch)
    guard = collision.CollisionGuard('stop', ((0.06, 0.06), (-0.11, -0.06)))
    node.run(0.5, *[_frame(acc=(0, 0, 981 - z))] * 6)
    for k, m in enumerate(node.node.sent * 3):
        a = m.linear_acceleration
        guard.on_imu((a.x, a.y, a.z), k / 30, 0.0)
    assert not guard.locked


def test_fast_spin_of_a_hard_hit_is_kept(make_node, monkeypatch):
    """6 rad/s 로 도는 강한 충격도 버리지 않는다(전에는 range 로 버림)."""
    hit = _frame(acc=(-2000, 500, 981), gyro=(0, 0, 344 * 16))
    node = _Fast(make_node, monkeypatch)
    assert -20.0 in node.run(0.5, hit, hit)
    assert max(m.angular_velocity.z for m in node.node.sent) \
        == pytest.approx(math.radians(344), abs=0.01)


def test_value_that_changes_between_two_reads(make_node, monkeypatch):
    """두 블록 사이에 센서 값이 바뀌어도 다음 읽기로 맞는다."""
    first, then = _frame(acc=(-900, 0, 981)), _frame(acc=(1500, 0, 981))
    out = _Fast(make_node, monkeypatch).run(0.5, first, then, then)
    assert 15.0 in out and -9.0 not in out


def test_unconfirmed_reads_are_reported(make_node, monkeypatch):
    """끝까지 안 맞으면 버리고 '충격 의심'을 남긴다."""
    node = _Fast(make_node, monkeypatch)
    said = []
    monkeypatch.setattr(node.node.get_logger(), 'warning',
                        lambda text, **kw: said.append(text))
    out = node.run(0.5, *[_frame(acc=(a, 0, 981))
                          for a in (-900, 900, 30000, 2000)])
    assert set(out) == {0.0}
    assert len(said) == 1 and '충격 의심: 4번' in said[0]


def test_raw_file_only_for_suspects(make_node, monkeypatch, tmp_path):
    """평소에는 파일이 없고, 의심값만 원본과 함께 남으며 크기가 묶인다."""
    monkeypatch.setattr(pinky_imu, 'RAW_BYTES', 2000)
    node, path = _Fast(make_node, monkeypatch), tmp_path / 'hits.csv'
    path.unlink(missing_ok=True)     # 첫 값(기준 없음)의 기록
    node.node._raw = None
    node.run(1.0)
    assert not path.exists()
    hit = _frame(acc=(-900, 0, 981))
    node.run(0.1, hit, hit)
    rows = path.read_text(encoding='utf-8').splitlines()
    assert len(rows) == 2            # 충격과 평소로 돌아온 값
    cells = rows[0].split(',')
    assert cells[1:4] == ['ok', '9.00', '2']
    assert cells[5].split() == [hit.hex(), _check(hit).hex()]
    for _ in range(40):
        node.run(0.1, hit, hit)
    names = sorted(p.name for p in tmp_path.iterdir())
    assert names == ['hits.csv', 'hits.csv.1']
    assert all(p.stat().st_size <= 2000 for p in tmp_path.iterdir())


@pytest.mark.parametrize('bad', [
    [_frame(acc=(-900, 0, 981))],
    [_frame(acc=(-900, 0, 981)), _frame(acc=(0, 2000, 981))],
    [_frame(gyro=(0, 900, 0))], [bytes(32), b'\xff' * 32]])
def test_corrupt_reads_do_not_look_like_an_impact(make_node, monkeypatch,
                                                  bad):
    """깨진 값 1~2개는 다시 읽으면 달라 버려진다."""
    out = _Fast(make_node, monkeypatch).run(0.5, *bad, _frame())
    assert set(out) == {0.0}


def test_baseline_follows_a_new_posture():
    """기울어진 채로 2초가 지나면 그 자세를 새 기준으로 삼는다."""
    base, t = bno055.Baseline(), 0.0
    for _ in range(40):
        t += 0.03
        off = base.off((0.0, 0.0, 9.8), t)
    assert math.hypot(*off) < 0.01
    assert base.off((5.0, 0.0, 8.4), t + 0.03)[0] == pytest.approx(5.0)
    for _ in range(90):
        t += 0.03
        off = base.off((5.0, 0.0, 8.4), t)
    assert math.hypot(*off) < 0.01


def test_main_without_smbus2(monkeypatch):
    """smbus2 가 없으면 예외 없이 끝난다."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setitem(sys.modules, 'smbus2', None)
    pinky_imu.main([])
    assert not rclpy.ok()
