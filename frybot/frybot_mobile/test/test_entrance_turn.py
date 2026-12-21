"""입구 한 노드짜리 GUIDE 경로로 손님 쪽으로 도는지(작업 지시 93, T-152).

[수정 2026-12-21] 작업 지시 93: 신규. 실제 _navigate·_md_turn 을 돌리고
바퀴(_rotate)와 생존 신호만 대역이다.
"""
import math
import types

import pytest
from test_dock_route_guard import _ctrl
from test_dock_route_guard import _run

from frybot_mobile import mobile_controller as mcm

B5 = types.SimpleNamespace(node_id='B5', x=1.474, y=-0.036)
B4 = types.SimpleNamespace(node_id='B4', x=1.199, y=-0.036)
DOWN = -math.pi / 2


@pytest.fixture(autouse=True)
def clock(monkeypatch: pytest.MonkeyPatch):
    """주기 대기만큼만 가는 시계."""
    now = types.SimpleNamespace(t=100.0)
    monkeypatch.setattr(mcm.rclpy, 'ok', lambda *a, **k: True)
    monkeypatch.setattr(mcm.time, 'monotonic', lambda: now.t)
    monkeypatch.setattr(mcm.time, 'sleep',
                        lambda s: setattr(now, 't', now.t + s))
    return now


def _robot(rate=0.05, off=0.02, face=DOWN):
    """B5 근처에서 벽(0도)을 보고 선 로봇. rate 는 한 주기에 도는 각."""
    c, log = _ctrl(B5.x - off)
    c.y, c.greet_yaw, c.md_turn_timeout = B5.y, face, 20.0
    c.turned = 0

    def rotate(err, tol, dt, w_min):
        if abs(err) <= tol:
            return False
        c.turned += 1
        c.yaw += math.copysign(min(abs(err), rate), err)
        return True

    c._rotate = rotate
    return c, log


def test_turns_in_place_and_succeeds():
    """노드에서 2 cm 벗어나 있어도 자리를 옮기지 않고 돈다."""
    c, _ = _robot()
    at = (c.x, c.y)
    res, gh = _run(c, [B5], 'GUIDE')
    assert res.success and gh.end == 'succeed' and c.nav_state == 'IDLE'
    assert abs(c.yaw - DOWN) <= math.radians(3.0) and (c.x, c.y) == at
    assert not [k for k in c.calls if k[0] in ('nav2', 'step')]


def test_gives_up_after_the_limit_but_succeeds():
    """제한 시간 안에 못 돌면 경고를 남기고 성공으로 끝낸다."""
    c, log = _robot(rate=0.0)
    res, _ = _run(c, [B5], 'GUIDE')
    assert res.success
    assert any('다 돌지 못함' in line for line in log.lines)
    assert 0 < c.turned <= mcm.GREET_TURN_SEC / 0.05 + 2


@pytest.mark.parametrize('how', ['estop', 'cancel', 'newer'])
def test_stops_at_once(how):
    """비상 정지·취소·새 경로가 오면 도는 것을 바로 멈추고 돌려준다."""
    c, _ = _robot()
    real = c._rotate

    def rotate(*args):
        if c.turned == 5:
            if how == 'estop':
                c.estop = True
            elif how == 'cancel':
                c.cur.is_cancel_requested = True
            else:
                c.cur = object()
        return real(*args)

    c._rotate = rotate
    res, _ = _run(c, [B5], 'GUIDE')
    assert not res.success and c.turned == 6 and ('stop',) in c.calls
    assert res.reason == {'estop': 'E_STOP', 'cancel': 'CANCELED',
                          'newer': 'PREEMPTED'}[how]


def test_waits_while_the_control_is_silent():
    """관제가 끊기면 서고, 돌아오면 이어서 끝까지 돈다."""
    c, _ = _robot()
    c._md_lost = lambda: 'WAIT_FMS' if 5 <= c.turned < 99 and wait[0] else ''
    wait, turned = [40], []

    def stop():
        turned.append(c.turned)
        wait[0] -= 1

    c._stop = stop
    res, _ = _run(c, [B5], 'GUIDE')
    assert res.success and set(turned[:20]) == {5}
    assert abs(c.yaw - DOWN) <= math.radians(3.0)


@pytest.mark.parametrize('route,mode,face', [
    ([B5], 'NORMAL', DOWN), ([B5, B4], 'GUIDE', DOWN),
    ([B4], 'GUIDE', DOWN), ([B5], 'GUIDE', None)])
def test_other_routes_do_not_turn(route, mode, face):
    """다른 경로와 방향 값이 없는 지도에서는 손님 쪽으로 돌지 않는다."""
    c, _ = _robot(face=face)
    c.follow_check = False
    res, _ = _run(c, route, mode)
    assert res.success and c.turned == 0
