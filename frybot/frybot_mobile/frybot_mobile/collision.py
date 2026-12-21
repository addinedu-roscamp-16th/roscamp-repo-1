"""외부 충돌 판정과 로봇 안의 정지 잠금(작업 지시 82, T-140). ROS 없음.

[수정 2026-12-17] 작업 지시 82(T-140): 신규. IMU 로 충격을 보고, 앞뒤 0.5초의
라이다 스캔에서 몸체 둘레 5 cm 안에 물체가 있었는지 사방으로 본다. 벽이나 다른
로봇도 물체로 센다. stop 모드면 충격을 본 즉시 잠그고, 잠금은 관제가 이 로봇을
정지 목록에 넣은 것을 확인한 뒤 관제가 뺄 때만 풀린다.

[수정 2026-12-17] 작업 지시 85(T-149): 실기기에서 손으로 친 값으로 세기를
나눴다. 약한 충격(impact 이상)은 기록만 하고, 강한 충격(strong 이상)과
넘어짐만 세우고 알린다. 크기는 충격 앞뒤 window 의 최댓값이다. 회전이 거의
없거나 가까운 점이 지도 벽이면 "확인 필요"로 둔다.

관제에는 RobotStatus.state 문자열로 알린다(I/F 승인 전 이름):
  COLLISION:<번호>:<크기 m/s^2>:<부딪힌 쪽 도 또는 v>:<물체 거리 cm>[:<이유>]
  COLLISION_CHECK:<번호>:<크기>:<쪽>:<거리 또는 ->:<이유>
[수정 2026-12-17] 작업 지시 85 후속: 이유 칸 추가(사용자 승인). REASONS 의
이름을 + 로 잇는다. 이유가 없으면 칸을 붙이지 않는다(예전과 같은 모양).
예전 관제는 다섯째 칸까지만 읽어 이유를 무시한다.
"""
from __future__ import annotations

import collections
from collections.abc import Callable
import dataclasses
import math

from . import bno055
from . import known_front

MODES = ('off', 'log', 'stop')
QUIET_SEC = 1.0     # 충격이 이만큼 잦아들어야 새 충격으로 셈
SCAN_AGE = 0.35     # 라이다에서 이보다(m) 먼 점은 몸체 5 cm 안일 수 없음
INSIDE = 0.01       # 외곽보다 이만큼(m) 넘게 안쪽은 자기 몸으로 봄
BEAT_GAP = 1.0      # 관제 신호가 이만큼 끊기면 정지 확인을 다시 함
# [수정 2026-12-17] 작업 지시 85(T-149): 아래는 신규
TURNING = 0.3       # 바퀴가 이보다(rad/s) 빨리 돌리던 중이면 자이로는 근거가
#                     되지 않음(추정)
TIP_CLEAR = 30.0    # 도, 이 안으로 다시 서야
TIP_CLEAR_SEC = 1.0  # 이만큼 이어지면 일어난 것으로 봄
TIP_GAP = 0.2       # 초, 값이 이보다 오래 비면 기운 시간을 다시 잼
FREE_FALL = 3.0     # m/s^2, 이보다 작으면 중력 방향을 알 수 없음
# [수정 2026-12-17] 작업 지시 85 후속: 상태 문자열의 이유 이름
REASONS = ('tip',     # 넘어짐
           'turn',    # 스스로 돌던 중이라 회전은 근거가 아님
           'still',   # 회전이 거의 없음
           'wall',    # 가까운 점이 모두 지도 벽
           'none')    # 라이다에 물체 없음


@dataclasses.dataclass
class Hit:
    """충격이나 넘어짐 하나."""

    key: str             # 번호(관제가 같은 충격을 두 번 세지 않게)
    at: float            # 처음 본 시각(단조 시계, 초)
    peak: float          # 기준에서 벗어난 크기(m/s^2)
    off: tuple           # 그때 벗어난 벡터(로봇 축)
    lock: bool           # 로봇을 세우는 충격인지
    near: float | None = None  # 가까운 물체까지(m), None 은 없음
    done: bool = False   # 앞뒤 값을 다 보고 판정이 끝났는지
    # [수정 2026-12-17] 작업 지시 85(T-149)
    strong: bool = False   # 강한 충격인지
    tip: bool = False      # 넘어졌는지
    turning: bool = False  # 로봇이 스스로 돌던 중인지(회전이 근거가 아님)
    spin: float = 0.0      # 앞뒤의 가장 큰 회전(rad/s)
    still: bool = False    # 회전이 거의 없었는지
    wall: bool = False     # 가까운 점이 모두 지도 벽인지

    def side(self) -> str:
        """부딪힌 쪽(도, 앞 0·왼쪽 90). 위아래 충격이면 'v'.

        넘어졌으면 넘어진 쪽.
        """
        x, y, z = self.off
        if math.hypot(x, y) < abs(z) and not self.tip:
            return 'v'
        return str(round(math.degrees(math.atan2(-y, -x))))

    def reasons(self) -> list[str]:
        """판정의 이유(REASONS 의 이름). 확실한 충돌이면 빈 목록."""
        if self.tip:
            return ['tip']
        out = ['turn'] if self.turning else ['still'] if self.still else []
        if self.wall:
            out.append('wall')
        elif self.near is None:
            out.append('none')
        return out

    def text(self) -> str:
        """관제에 보낼 상태 문자열.

        [수정 2026-12-17] 작업 지시 85 후속: 끝에 이유 칸을 붙인다. 확인
        필요여도 가까운 물체가 있으면 거리를 보낸다(회전만 없을 때).
        """
        sure = self.tip or (self.near is not None and not self.still)
        name = 'COLLISION' if sure else 'COLLISION_CHECK'
        near = '-' if self.near is None else f'{self.near * 100:.1f}'
        why = '+'.join(self.reasons())
        return (f'{name}:{self.key}:{self.peak:.1f}:{self.side()}:{near}'
                + (f':{why}' if why else ''))

    def note(self) -> str:
        """로그에 남길 세기와 근거."""
        level = '강함' if self.strong else '약함'
        if self.tip:
            level = '넘어짐'
        why = [f'회전 {self.spin:.1f} rad/s']
        if self.turning:
            why.append('스스로 돌던 중이라 회전은 근거가 아님')
        elif self.still and not self.tip:
            why.append('확인 필요: 회전이 거의 없음')
        if self.wall:
            why.append('확인 필요: 가까운 점이 지도 벽')
        elif self.near is None and not self.tip:
            why.append('확인 필요: 라이다에 물체 없음')
        return f'{level}({", ".join(why)})'


def nearest(scan, lidar_yaw: float, shape: tuple,
            wall: Callable[[float, float], bool] | None = None) -> float:
    """몸체 외곽에서 가장 가까운 점까지의 거리(m, 사방).

    Args:
        scan: 라이다 스캔(LaserScan).
        lidar_yaw: 라이다가 돌아 붙은 각도(rad).
        shape: 몸체 꼭짓점((x, y), ...), 반듯한 네모.
        wall: 로봇 기준 점이 지도 벽인지 보는 함수. 벽인 점은 뺀다.
    """
    xs, ys = [p[0] for p in shape], [p[1] for p in shape]
    best = math.inf
    for i, r in enumerate(scan.ranges):
        # [수정 2026-12-17] 작업 지시 85(T-149): 0 -> MIN_R(0.06 m). 그보다
        # 가까운 값은 자기 몸이나 무효(앞 정지 검사와 같음)
        if not known_front.MIN_R <= r < SCAN_AGE:
            continue
        a = scan.angle_min + i * scan.angle_increment + lidar_yaw
        x = known_front.LIDAR_X + r * math.cos(a)
        y = r * math.sin(a)
        dx = max(min(xs) - x, x - max(xs))
        dy = max(min(ys) - y, y - max(ys))
        d = math.hypot(max(dx, 0.0), max(dy, 0.0)) or max(dx, dy)
        if -INSIDE < d < best and not (wall and wall(x, y)):
            best = max(d, 0.0)
    return best


class CollisionGuard:
    """충격 판정과 잠금.

    Attributes:
        hit: 마지막 충격(없으면 None). 잠긴 동안은 잠근 충격.
        locked: 로봇이 스스로 건 정지가 남아 있는지.
        tipped: 넘어져 있는지. 다시 설 때까지 풀리지 않음.
    """

    def __init__(self, mode: str, shape: tuple, lidar_yaw: float = math.pi,
                 impact: float = 5.0, near: float = 0.05,
                 window: float = 0.5, ack: float = 1.0,
                 strong: float = 11.0, spin: float = 0.5,
                 tip: float = 45.0, tip_sec: float = 0.5) -> None:
        """값을 받는다.

        Args:
            mode: 'off', 'log'(기록만), 'stop'(세움).
            shape: 몸체 꼭짓점.
            lidar_yaw: 라이다가 돌아 붙은 각도(rad).
            impact: 충격으로 기록할 크기(m/s^2).
            near: 부딪힌 물체로 볼 거리(m, 외곽 기준). 추정.
            window: 충격 앞뒤로 크기·회전·라이다를 볼 시간(초).
            ack: 잠근 뒤 이만큼(초) 지나 받은 정지 목록부터 확인으로 침.
            strong: 강한 충격으로 볼 크기(m/s^2). stop 모드는 이 값을 넘은
                순간 섬.
            spin: 회전이 이보다(rad/s) 작으면 확인 필요로 둠.
            tip: 넘어진 것으로 볼 기울기(도).
            tip_sec: 기운 채 이만큼(초) 이어지면 넘어짐.

        [수정 2026-12-17] 작업 지시 85(T-149): impact·strong·spin 은 서 있는
        pinky1 을 손으로 친 두 번의 값으로 정함(약 4.9~9.5, 강 13.2~26.4).
        추정이며 주행 중 값 확인 필요.

        Raises:
            ValueError: 모르는 mode.
        """
        if mode not in MODES:
            raise ValueError(f'collision_mode {mode!r}: {MODES} 중 하나여야 함')
        self.mode, self.shape, self.lidar_yaw = mode, shape, lidar_yaw
        self.impact, self.near, self.window = impact, near, window
        self.ack = ack
        self.strong, self.spin = strong, spin
        self.tip, self.tip_sec = math.radians(tip), tip_sec
        self.hit: Hit | None = None
        self.locked = self.tipped = False
        self._base = bno055.Baseline()
        self._scans = collections.deque(maxlen=20)
        self._last_over = -math.inf
        self._acked, self._beat = '', None
        self._lock_at = -math.inf
        self._spins = collections.deque()   # (시각, 회전 rad/s)
        self._tip_t = self._up_t = None     # 기울기 시작·다시 선 시각
        self._tilt_t = -math.inf            # 기울기를 마지막으로 잰 시각

    def on_scan(self, scan, now: float) -> None:
        """스캔을 잠깐 모아 둔다. 거리는 충격이 있을 때만 잰다."""
        self._scans.append((now, scan))
        while self._scans[0][0] < now - 2 * self.window:
            self._scans.popleft()

    def on_imu(self, acc: tuple, now: float, stamp: float,
               held: bool = False, spin: float = 0.0,
               turn: float = 0.0) -> Hit | None:
        """가속도와 각속도를 받는다.

        Args:
            acc: 가속도 (x, y, z), m/s^2, 중력 포함.
            now: 단조 시계(초).
            stamp: 벽시계(초). 충격 번호로 씀.
            held: 관제가 이미 세운 로봇인지(사람이 손대는 중일 수 있어
                세우거나 알리지 않고 기록만 함).
            spin: 자이로 각속도의 크기(rad/s).
            turn: 바퀴(odom)가 재는 회전 속도(rad/s).

        Returns:
            새 충격·넘어짐이거나 이제 세워야 하면 그 값, 아니면 None.
        """
        self._spins.append((now, spin))
        while self._spins[0][0] < now - 4 * self.window:
            self._spins.popleft()
        may_lock = self.mode == 'stop' and not held
        if self._tilted(acc, now):
            return self._fall(acc, now, stamp, may_lock)
        if self.tipped:        # 누워 있거나 일으키는 중의 흔들림은 세지 않음
            return None
        off = self._base.off(acc, now)
        size = math.hypot(*off) if off else 0.0
        if size < self.impact:
            return None
        fresh = now - self._last_over > QUIET_SEC
        self._last_over = now
        hit, strong = self.hit, size >= self.strong
        if hit is not None and not hit.done and now - hit.at <= self.window:
            if size > hit.peak:          # 같은 충격의 더 큰 값
                hit.peak, hit.off = size, off
            hit.strong = hit.strong or strong
            return self._lock(hit, now) if strong and may_lock else None
        # 약한 충격에 바로 이어 온 강한 충격은 새로 셈
        if self.locked or not (fresh or (strong and not hit.strong)):
            return None
        hit = self.hit = Hit(
            key=str(int(stamp * 10)), at=now, peak=size, off=off, lock=False,
            strong=strong, turning=abs(turn) > TURNING)
        if strong and may_lock:
            self._lock(hit, now)
        return hit

    # [수정 2026-12-17] 작업 지시 85(T-149): 아래 셋은 신규
    def _lock(self, hit: Hit, now: float) -> Hit | None:
        """로봇을 잠근다.

        Returns:
            새로 잠갔으면 hit, 이미 잠겨 있었으면 None.
        """
        hit.lock = True
        if self.locked:
            return None
        self.locked, self._acked, self._beat = True, '', None
        self._lock_at = now
        return hit

    def _tilted(self, acc: tuple, now: float) -> bool:
        """기울기를 보고, 방금 넘어진 것으로 정했으면 True.

        똑바로 선 방향은 센서 축 +z 로 고정한다(서 있을 때 세 대 모두 5도
        안). 평소 값을 따라가는 Baseline 을 쓰면 누운 자세가 2초 뒤 새 기준이
        되어 넘어짐이 저절로 풀린다.
        """
        size = math.hypot(*acc)
        if size < FREE_FALL:
            return False
        if now - self._tilt_t > TIP_GAP:
            self._tip_t = self._up_t = None
        self._tilt_t = now
        angle = math.acos(max(-1.0, min(1.0, acc[2] / size)))
        if self.tipped:
            if angle >= math.radians(TIP_CLEAR):
                self._up_t = None
            elif self._up_t is None:
                self._up_t = now
            elif now - self._up_t >= TIP_CLEAR_SEC:
                self.tipped, self._tip_t = False, None
                self._base = bno055.Baseline()
            return False
        if angle <= self.tip:
            self._tip_t = None
            return False
        if self._tip_t is None:
            self._tip_t = now
        self.tipped = now - self._tip_t >= self.tip_sec
        return self.tipped

    def _fall(self, acc: tuple, now: float, stamp: float,
              may_lock: bool) -> Hit:
        """넘어짐을 남긴다. 충격을 판정하는 중이면 그 충격에 합친다."""
        self._up_t = None
        hit = self.hit
        if hit is not None and not hit.done:
            hit.tip, hit.off = True, acc
        else:
            # 기울기 시작한 때부터 이미 지켜봤으므로 바로 판정이 끝남
            hit = self.hit = Hit(
                key=str(int(stamp * 10)), at=now - self.window,
                peak=math.dist(acc, (0.0, 0.0, 9.8)), off=acc,
                lock=self.locked, tip=True)
        if may_lock:
            self._lock(hit, now)
        return hit

    def step(self, now: float,
             wall: Callable[[float, float], bool] | None = None
             ) -> Hit | None:
        """앞뒤 window 를 다 본 충격의 판정을 마친다.

        [수정 2026-12-17] 작업 지시 85(T-149): 라이다에 물체가 이미 보여도
        창이 끝날 때까지 기다린다(전에는 첫 값에서 끝나 25.9 가 6.1 로 남음).
        정지는 on_imu 가 바로 하므로 늦어지지 않는다.

        Args:
            now: 단조 시계(초).
            wall: 로봇 기준 점이 지도 벽인지 보는 함수. 위치를 모르면 None.

        Returns:
            방금 판정이 끝난 충격, 없으면 None.
        """
        hit = self.hit
        if hit is None or hit.done or now - hit.at < self.window:
            return None
        scans = [s for t, s in self._scans if abs(t - hit.at) <= self.window]

        def gap(skip) -> float:
            return min((nearest(s, self.lidar_yaw, self.shape, skip)
                        for s in scans), default=math.inf)

        near = gap(None)
        if near <= self.near:
            near = gap(wall) if wall else near
            hit.wall = near > self.near
        hit.near = near if near <= self.near else None
        hit.spin = max((w for t, w in self._spins
                        if abs(t - hit.at) <= self.window), default=0.0)
        hit.still = not hit.turning and hit.spin < self.spin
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
            if now - self._lock_at >= self.ack:
                self._acked = session
        # [수정 2026-12-17] 작업 지시 85: 누워 있는 동안에는 풀지 않음(상태를
        # 계속 알리므로 관제가 2초 뒤 다시 사고로 등록함)
        elif self._acked and not self.tipped:
            self.locked, self._acked = False, ''
