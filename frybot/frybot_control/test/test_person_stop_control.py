"""관제 쪽 사람 감속·정지(작업 지시 76, T-137): 추적 값 전달과 알람.

[수정 2026-12-17] 신규.
"""
import threading
import types

import pytest

from frybot_control import central_control_node as ccn
from frybot_control.mock_fleet import MockFleet
from frybot_control.mock_fleet import TimeModel


def _central(monkeypatch, on: bool, visit: int) -> tuple:
    """ROS 없이 만든 CentralControl 과 발행한 메시지 목록."""
    n = ccn.CentralControl.__new__(ccn.CentralControl)
    sent = []
    n.person_stop, n.lock, n.ai_latest = on, threading.RLock(), {}
    n.rest = types.SimpleNamespace(guiding_visit=lambda rid: visit)
    n.pub_track = types.SimpleNamespace(publish=sent.append)
    monkeypatch.setattr(n, 'get_clock', lambda: types.SimpleNamespace(
        now=lambda: types.SimpleNamespace(
            to_msg=lambda: ccn.GuestTrack().stamp)), raising=False)
    return n, sent


@pytest.mark.parametrize(('on', 'visit', 'out'), [
    (False, 0, []), (False, 7, [7]), (True, 0, [0]), (True, 7, [7])])
def test_track_is_sent_without_a_visit_only_when_on(monkeypatch, on, visit,
                                                    out):
    """안내 중이 아니면 켰을 때만 visit_id 0 으로 나간다."""
    n, sent = _central(monkeypatch, on, visit)
    n._ai_result({'kind': 'GUEST_TRACK', 'robot_id': 'pinky1',
                  'visible': True, 'distance': 0.5})
    assert [m.visit_id for m in sent] == out
    assert all(m.visible for m in sent)


def _alarm(monkeypatch, sec: float, states: list) -> tuple:
    """상태를 1초 간격으로 보고해 알람이 뜬 초와 이력 수를 센다."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v08')
    core = MockFleet(['pinky1'], TimeModel('ideal', 0.08)).core
    core.front_alarm_sec = sec
    logs, (rid, r) = [], next(iter(core.robots.items()))
    monkeypatch.setattr(core.io, 'log', lambda ev, **k: logs.append((ev, k)))
    on = []
    for i, state in enumerate(states):
        core.now = 100.0 + i
        core.on_robot_status(rid, r.x, r.y, 0.0, 90.0, False, state)
        core._note_faults(r)
        if 'FRONT_BLOCKED' in r.fault_since:
            on.append(i)
    return on, sum(ev == 'ALERT' and 'FRONT_BLOCKED' in k['reason']
                   for ev, k in logs)


def test_alarm_after_ten_seconds_once(monkeypatch):
    """10초 넘게 서면 알람, 이력은 한 번, 다시 움직이면 풀린다."""
    states = ['FRONT_BLOCKED'] * 15 + ['MOVING'] * 2 + ['FRONT_BLOCKED'] * 5
    assert _alarm(monkeypatch, 10.0, states) == ([11, 12, 13, 14], 1)


def test_no_alarm_by_default(monkeypatch):
    """기본(0)은 예전처럼 알람을 내지 않는다."""
    assert _alarm(monkeypatch, 0.0, ['FRONT_BLOCKED'] * 15) == ([], 0)


# [수정 2026-12-17] 작업 지시 81: 로봇이 앞의 로봇을 알아보는 데 쓰는 값
@pytest.mark.parametrize(('change', 'ok'), [
    (None, True), ('offline', False), ('LOCALIZING', False),
    ('SENSOR_ERROR', False), ('incident', False)])
def test_snapshot_tells_if_the_pose_can_be_used(monkeypatch, change, ok):
    """받은 뒤 지난 시간과, 끊김·위치 모름·사고면 쓰지 말라는 표시."""
    monkeypatch.setenv('FRYBOT_MAP_ID', 'test_map_v08')
    core = MockFleet(['pinky1'], TimeModel('ideal', 0.08)).core
    core.now = 100.0
    rid, r = next(iter(core.robots.items()))
    core.on_robot_status(rid, 0.5, 0.1, 0.0, 90.0, False, 'IDLE')
    core.now = 100.4
    if change == 'offline':
        r.online = False
    elif change == 'incident':
        assert core.command('INCIDENT', rid)[0]
    elif change:
        core.on_robot_status(
            rid, 0.5, 0.1, 0.0, 90.0, False,
            change if change == 'LOCALIZING' else 'WAIT_LOC',
            error='' if change == 'LOCALIZING' else change)
    row = core.snapshot()['robots'][0]
    assert row['pose_ok'] is ok
    if change != 'SENSOR_ERROR':
        assert row['pose_age'] == 0.4
