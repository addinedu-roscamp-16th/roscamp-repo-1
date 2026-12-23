"""벽시계가 뛰어도 그대로인 판정(79)과 하나로 합친 스캔 구독(80).

[수정 2026-12-17] 신규. 작업 지시 79(R09-15), 80.
"""
import math
import pathlib
import types

import pytest
from frybot_mobile import auto_localize as al
from frybot_mobile import mobile_controller as mcm

SRC = pathlib.Path(mcm.__file__)


def _scan(dist: float) -> types.SimpleNamespace:
    """앞뒤 모두 DIST(m)에 점이 있는 스캔."""
    return types.SimpleNamespace(ranges=[dist] * 360, angle_min=0.0,
                                 angle_increment=math.radians(1))


@pytest.fixture(name='rig', params=[-5.0, 0.0, 5.0])
def _rig(request, monkeypatch):
    """켠 지 3초 된 시계, 그리고 벽시계만 뛰는 양(jump)."""
    clock = types.SimpleNamespace(t=3.0, wall=0.0)
    monkeypatch.setattr(mcm, 'time', types.SimpleNamespace(
        time=lambda: 1.8e9 + clock.t + clock.wall,
        monotonic=lambda: clock.t))
    c = mcm.MobileController.__new__(mcm.MobileController)
    c.guard = c.locz = None
    c.lidar_yaw, c.front_half_w = math.pi, 0.065
    c.front_stop, c.rear_stop = 0.10, 0.12
    c.front = c.rear = c.last_scan = c.track = None
    c.front_t = c.rear_t = c.last_scan_t = 0.0
    c.front_wanted = c.rear_wanted = c.front_since = c.rear_since = 0.0
    # [수정 2026-12-23] 작업 지시 97: guest_track_stale 기본값 1.5 -> 3.0
    c.track_stale, c.track_required = 3.0, True
    return c, clock, request.param


def test_scan_age_ignores_a_wall_clock_jump(rig):
    """새 스캔은 새것, 1초 지난 스캔은 옛것. 벽시계가 뛰어도 같다."""
    c, clock, jump = rig
    assert c._front_clear() is None and c._rear_clear() is None
    clock.t += 0.1
    c._scan(_scan(0.5))
    clock.wall = jump
    assert c._front_clear() is True and c._rear_clear() is True
    assert c._rear_blocked() is False
    assert c._band_min(True) < 0.6
    clock.t += 0.1
    c._scan(_scan(0.08))
    assert c._front_clear() is False and c._rear_clear() is False
    clock.wall = 0.0
    clock.t += 1.1
    assert c._front_clear() is None and c._rear_clear() is None
    assert c._rear_blocked() is True and c._band_min(True) is None


def test_time_limits_ignore_a_wall_clock_jump(rig):
    """제자리 멈춤 판정은 실제로 지난 시간만 센다."""
    c, clock, jump = rig
    c.no_progress_sec, c.no_progress_dist = 4.0, 0.02
    c.no_progress_yaw, c.drive, c.odom = 0.1, 'nav2', (0.0, 0.0, 0.0)
    watch, stuck = c._progress_watch(None, (1, 1))
    for k in range(41):
        clock.t += 0.1
        clock.wall = jump if k % 2 else 0.0
        watch, stuck = c._progress_watch(watch, (1, 1))
        assert stuck is (clock.t - 3.0 > 4.0)
    assert stuck


def test_only_the_hit_number_uses_the_wall_clock():
    """벽시계는 충돌 번호 한 곳뿐(값을 적는 곳과 비교하는 곳이 섞이지 않음)."""
    lines = [s for s in SRC.read_text().splitlines()
             if 'time.time()' in s.split('#')[0]]
    assert len(lines) == 1 and 'held=self.estop' in lines[0]


# ------------------------------------------------------------ 스캔 하나
def test_one_scan_feeds_both(rig):
    """_scan 한 번에 막힘 검사와 위치 찾기가 같은 스캔을 갖는다."""
    c, _, _ = rig
    a, b = _scan(0.5), _scan(0.6)
    c._scan(a)                          # locz 가 None 이어도 됨
    assert c.last_scan is a
    c.locz = types.SimpleNamespace(scan=None)
    c._scan(b)
    assert c.last_scan is b and c.locz.scan is b


@pytest.mark.parametrize('monitor', [True, False])
@pytest.mark.parametrize('state', ['', al.NOT_LOCALIZED])
def test_finish_keeps_the_scan_running(rig, tmp_path, monitor, state):
    """위치 찾기가 끝나도(감시를 꺼도) 스캔은 계속 들어온다."""
    c, _, _ = rig
    made, off = [], []

    def timer(sec, func, callback_group=None):
        made.append(func.__name__)
        return types.SimpleNamespace(cancel=lambda: off.append(1))

    say = types.SimpleNamespace(info=lambda s: None, error=lambda s: None)
    # 구독 만들기·지우기가 없어 부르면 AttributeError
    node = types.SimpleNamespace(rid='pinky1', create_timer=timer,
                                 get_logger=lambda: say)
    c.locz = al.AutoLocalizer(node, None, 'test_map_v08', True, {
        'store_dir': str(tmp_path), 'monitor': monitor, 'camera': False})
    assert ('_watch' in made) is monitor
    c._scan(_scan(0.5))
    c.locz._finish(state, 'test')
    assert off == [1] and c.locz.state == state
    last = _scan(0.6)
    c._scan(last)
    assert c.last_scan is last and c.locz.scan is last


def test_controller_is_the_only_subscriber():
    """이 노드에서 /scan 을 구독하는 곳은 하나다."""
    n = sum(SRC.with_name(f).read_text().count('create_subscription(LaserScan')
            for f in ('mobile_controller.py', 'auto_localize.py'))
    assert n == 1
    assert 'create_subscription' not in SRC.with_name(
        'auto_localize.py').read_text()
