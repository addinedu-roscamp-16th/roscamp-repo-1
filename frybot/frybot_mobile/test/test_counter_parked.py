"""조리대에 이미 도킹한 로봇의 한 노드 경로(작업 지시 67 보충 6).

[수정 2026-12-16] 신규. 실제 _navigate 를 돌리고 바퀴만 대역이다. 자세는 실기기
20261216_05 에서 pinky1 이 DOCK_NO_ENTRY 로 보류된 자리이다.
"""
import math
import types

import pytest
import test_dock_route_guard as guard
from test_dock_route_guard import _no_ros  # noqa: F401 (자동 적용 fixture)

D1_STOP = guard.D1_STOP
PARKED = (-0.046, 0.266, 0.005)
H1 = types.SimpleNamespace(node_id='H1', x=1.681, y=-0.036)


def _robot(pose, md_on=True, drive='nav2'):
    """마커 도킹을 켠 제어기를 pose(x, y, yaw)에 세운다."""
    c, log = guard._ctrl(0.0)
    c.x, c.y, c.yaw = pose
    c.drive, c.md_on, c.md_last = drive, md_on, 'D1_STOP'
    c.md_chg, c.md_chg_yaw = {'H1': ('B5', 10)}, 0.0
    c.docks[(1.681, -0.036)] = dict(
        name='H1', kind='pose', x=1.681, y=-0.036, yaw=math.pi)
    c.md_skip_gh = c.md_out_gh = None
    return c, log


def _moves(c):
    return [k for k in c.calls if k[0] in ('nav2', 'dock', 'step')]


def _refused(pose, mode='NORMAL', **kw):
    c, _ = _robot(pose, **kw)
    res, gh = guard._run(c, [D1_STOP], mode)
    return (gh.end == 'abort' and res.reason == 'DOCK_NO_ENTRY'
            and not _moves(c))


def test_parked_at_the_counter_is_arrived_without_moving():
    """실기기에서 보류된 자세: 움직이지 않고 도착."""
    c, log = _robot(PARKED)
    res, gh = guard._run(c, [D1_STOP])
    assert gh.end == 'succeed' and res.success and res.reached_index == 0
    assert c.node_id == 'D1_STOP' and not _moves(c)
    assert any('already parked' in s for s in log.lines)


@pytest.mark.parametrize('pose', [
    (0.124, 0.2015, 0.0),                  # D1_IN
    (0.124, 0.439, 0.0),                   # A1
    (0.124, -0.036, 0.0),                  # B1
    (0.065, 0.2015, 0.0),                  # 벽에서 5 cm 앞(통로 쪽)
    (-0.046, 0.2015 + 0.10, 0.0),          # 옆 10 cm
    (-0.046, 0.2015 - 0.10, 0.0),
    (-0.046, 0.266, math.pi),              # 벽을 봄
    (-0.046, 0.266, math.radians(35)),
])
def test_other_poses_are_still_refused(pose):
    """통로 쪽 자리, 옆으로 벗어난 자리, 다른 방향은 예외가 아님."""
    assert _refused(pose)


def test_only_for_marker_docking_and_normal_routes():
    """안내·양보 경로와 마커 도킹을 끈 로봇은 예전대로 돌려줌."""
    assert _refused(PARKED, mode='GUIDE')
    assert _refused(PARKED, mode='YIELD')
    assert _refused(PARKED, md_on=False)


def test_direction_comes_from_the_map():
    """도크 방향을 90도 돌리면 예외 자리도 함께 돈다."""
    c, _ = _robot((0.014 - 0.0645, 0.2015 - 0.060, math.pi / 2))
    assert not c._md_counter_parked(D1_STOP)
    c.docks[(0.014, 0.202)]['yaw'] = math.pi / 2
    assert c._md_counter_parked(D1_STOP)


@pytest.mark.parametrize('side, end', [(0.04, 'succeed'), (0.07, 'abort')])
def test_charger_rule_is_unchanged(side, end):
    """충전대는 예전 기준(옆 5 cm) 그대로."""
    c, _ = _robot((1.681 + 0.07, -0.036 + side, 0.0))
    _, gh = guard._run(c, [H1])
    assert gh.end == end and not _moves(c)
