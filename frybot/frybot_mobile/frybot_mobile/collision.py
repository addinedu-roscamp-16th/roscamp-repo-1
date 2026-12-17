"""외부 충돌 판정과 로봇 안의 정지 잠금(작업 지시 82, T-140). ROS 없음.

[수정 2026-12-17] 작업 지시 82(T-140): 신규. IMU 로 충격을 보고, 앞뒤 0.5초의
라이다 스캔에서 몸체 둘레 5 cm 안에 물체가 있었는지 사방으로 본다. 벽이나 다른
로봇도 물체로 센다. stop 모드면 충격을 본 즉시 잠그고, 잠금은 관제가 이 로봇을
정지 목록에 넣은 것을 확인한 뒤 관제가 뺄 때만 풀린다.

관제에는 RobotStatus.state 문자열로 알린다(I/F 승인 전 이름):
  COLLISION:<번호>:<크기 m/s^2>:<부딪힌 쪽 도 또는 v>:<물체 거리 cm>
  COLLISION_CHECK:<번호>:<크기>:<쪽>:-       (가까운 물체가 안 보임)
"""
from __future__ import annotations

import collections
import dataclasses
import math

from . import bno055
from . import known_front

MODES = ('off', 'log', 'stop')
QUIET_SEC = 1.0     # 충격이 이만큼 잦아들어야 새 충격으로 셈
SCAN_AGE = 0.35     # 라이다에서 이보다(m) 먼 점은 몸체 5 cm 안일 수 없음
INSIDE = 0.01       # 외곽보다 이만큼(m) 넘게 안쪽은 자기 몸으로 봄
BEAT_GAP = 1.0      # 관제 신호가 이만큼 끊기면 정지 확인을 다시 함


@dataclasses.dataclass
class Hit:
    """충격 하나."""

    key: str             # 번호(관제가 같은 충격을 두 번 세지 않게)
    at: float            # 처음 본 시각(단조 시계, 초)
    peak: float          # 기준에서 벗어난 크기(m/s^2)
    off: tuple           # 그때 벗어난 벡터(로봇 축)
    lock: bool           # 로봇을 세우는 충격인지
    near: float | None = None  # 가까운 물체까지(m), None 은 없음
    done: bool = False   # 라이다 확인까지 끝났는지

    def side(self) -> str:
        """부딪힌 쪽(도, 앞 0·왼쪽 90). 위아래 충격이면 'v'."""
        x, y, z = self.off
        if math.hypot(x, y) < abs(z):
            return 'v'
        return str(round(math.degrees(math.atan2(-y, -x))))

    def text(self) -> str:
        """관제에 보낼 상태 문자열."""
        name = 'COLLISION_CHECK' if self.near is None else 'COLLISION'
        near = '-' if self.near is None else f'{self.near * 100:.1f}'
        return f'{name}:{self.key}:{self.peak:.1f}:{self.side()}:{near}'


def nearest(scan, lidar_yaw: float, shape: tuple) -> float:
    """몸체 외곽에서 가장 가까운 점까지의 거리(m, 사방).

    Args:
        scan: 라이다 스캔(LaserScan).
        lidar_yaw: 라이다가 돌아 붙은 각도(rad).
        shape: 몸체 꼭짓점((x, y), ...), 반듯한 네모.
    """
    xs, ys = [p[0] for p in shape], [p[1] for p in shape]
    best = math.inf
    for i, r in enumerate(scan.ranges):
        if not 0.0 < r < SCAN_AGE:
            continue
        a = scan.angle_min + i * scan.angle_increment + lidar_yaw
        x = known_front.LIDAR_X + r * math.cos(a)
        y = r * math.sin(a)
        dx = max(min(xs) - x, x - max(xs))
        dy = max(min(ys) - y, y - max(ys))
        d = math.hypot(max(dx, 0.0), max(dy, 0.0)) or max(dx, dy)
        if d > -INSIDE:
            best = min(best, max(d, 0.0))
    return best


class CollisionGuard:
    """충격 판정과 잠금.

    Attributes:
        hit: 마지막 충격(없으면 None). 잠긴 동안은 잠근 충격.
        locked: 로봇이 스스로 건 정지가 남아 있는지.
    """

    def __init__(self, mode: str, shape: tuple, lidar_yaw: float = math.pi,
                 impact: float = 5.0, near: float = 0.05,
                 window: float = 0.5, ack: float = 1.0) -> None:
        """값을 받는다.

        Args:
            mode: 'off', 'log'(기록만), 'stop'(세움).
            shape: 몸체 꼭짓점.
            lidar_yaw: 라이다가 돌아 붙은 각도(rad).
            impact: 충격으로 볼 크기(m/s^2). 추정, 실기기 확인 필요.
            near: 부딪힌 물체로 볼 거리(m, 외곽 기준). 추정.
            window: 충격 앞뒤로 라이다를 볼 시간(초).
            ack: 잠근 뒤 이만큼(초) 지나 받은 정지 목록부터 확인으로 침.

        Raises:
            ValueError: 모르는 mode.
        """
        if mode not in MODES:
            raise ValueError(f'collision_mode {mode!r}: {MODES} 중 하나여야 함')
        self.mode, self.shape, self.lidar_yaw = mode, shape, lidar_yaw
        self.impact, self.near, self.window = impact, near, window
        self.ack = ack
        self.hit: Hit | None = None
        self.locked = False
        self._base = bno055.Baseline()
        self._scans = collections.deque(maxlen=20)
        self._last_over = -math.inf
        self._acked, self._beat = '', None

    def on_scan(self, scan, now: float) -> None:
        """스캔을 잠깐 모아 둔다. 거리는 충격이 있을 때만 잰다."""
        self._scans.append((now, scan))
        while self._scans[0][0] < now - 2 * self.window:
            self._scans.popleft()

    def on_imu(self, acc: tuple, now: float, stamp: float,
               held: bool = False) -> Hit | None:
        """가속도를 받는다.

        Args:
            acc: 가속도 (x, y, z), m/s^2, 중력 포함.
            now: 단조 시계(초).
            stamp: 벽시계(초). 충격 번호로 씀.
            held: 관제가 이미 세운 로봇인지(사람이 손대는 중일 수 있어
                세우거나 알리지 않고 기록만 함).

        Returns:
            새 충격이면 그 값, 아니면 None.
        """
        off = self._base.off(acc, now)
        size = math.hypot(*off) if off else 0.0
        if size < self.impact:
            return None
        fresh = now - self._last_over > QUIET_SEC
        self._last_over = now
        hit = self.hit
        if hit is not None and not hit.done and now - hit.at <= self.window:
            if size > hit.peak:          # 같은 충격의 더 큰 값
                hit.peak, hit.off = size, off
            return None
        if self.locked or not fresh:
            return None
        self.hit = Hit(key=str(int(stamp * 10)), at=now, peak=size, off=off,
                       lock=self.mode == 'stop' and not held)
        if self.hit.lock:
            self.locked, self._acked, self._beat = True, '', None
        return self.hit

    def step(self, now: float) -> Hit | None:
        """라이다 확인을 마친다.

        Returns:
            방금 판정이 끝난 충격, 없으면 None.
        """
        hit = self.hit
        if hit is None or hit.done:
            return None
        seen = min((nearest(s, self.lidar_yaw, self.shape)
                    for t, s in self._scans if abs(t - hit.at)
                    <= self.window), default=math.inf)
        if seen <= self.near:
            hit.near = seen
        elif now - hit.at < self.window:
            return None
        hit.done = True
        return hit

    def on_beat(self, session: str, listed: bool, now: float) -> None:
        """관제 생존 신호를 받는다. 풀어도 되면 잠금을 푼다.

        이어진 신호로 정지 목록에 든 것을 본 뒤, 같은 관제가 목록에서 뺐을
        때만 푼다. 끊겼다 이어졌거나 관제가 다시 켜졌으면 새로 확인한다.

        Args:
            session: 관제 실행 이름.
            listed: 정지 목록에 이 로봇이 있는지.
            now: 단조 시계(초).
        """
        if not self.locked:
            return
        if self._beat is None or now - self._beat > BEAT_GAP \
                or session != self._acked:
            self._acked = ''
        self._beat = now
        if listed:
            if now - self.hit.at >= self.ack:
                self._acked = session
        elif self._acked:
            self.locked, self._acked = False, ''
