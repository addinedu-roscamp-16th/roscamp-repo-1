"""단계별 안내 표와 되풀이 억제(작업 지시 59)."""
import json
import threading
import types

import pytest

from frybot_control import voice_events


def _read(data: str) -> tuple:
    d = json.loads(data)
    return d['event'], d['robot_id'], d['speak']


@pytest.mark.parametrize('task,state,robot,event,speak', [
    ('GUIDE', 'ASSIGNED', 'pinky2', 'welcome', False),
    ('GUIDE', 'AT_START', 'pinky2', 'guide_follow', True),
    ('GUIDE', 'ARRIVED', 'pinky2', 'guide_arrive', True),
    ('GUIDE', 'DONE', 'pinky2', 'go_home', True),
    ('COOK', 'COOKING', '', 'cooking_start', True),
    ('COOK', 'READY', '', 'cooking_done', True),
    ('SERVE', 'SERVING', 'pinky1', 'serve_start', True),
    ('SERVE', 'DELIVERED', 'pinky1', 'serve_arrive', True),
    ('SERVE', 'DONE', 'pinky1', 'go_home', True),
    ('COLLECT', 'COLLECTED', 'pinky3', 'return_done', True),
    ('COLLECT', 'DONE', 'pinky3', 'go_home', True),
    ('SERVE', 'SUSPENDED', 'pinky1', 'error_stop', True),
    ('COOK', 'SUSPENDED', '', 'error_stop', True),
    ('MOVE', 'SUSPENDED', 'pinky1', 'error_stop', True),
    ('SERVE', 'RESUMED', 'pinky1', 'idle', False),
    ('SERVE', 'CANCELED', 'pinky1', 'idle', False),
])
def test_task_event_table(task, state, robot, event, speak):
    """표의 이벤트마다 안내 이름과 로봇 이름이 나온다."""
    out = voice_events.VoiceEvents().from_task(task, state, robot, 0.0)
    assert _read(out) == (event, robot, speak)


@pytest.mark.parametrize('task,state,robot', [
    ('MOVE', 'DONE', 'pinky1'), ('SERVE', 'ARRIVED', 'pinky1'),
    ('SERVE', 'LOADED', 'pinky1'), ('COLLECT', 'RETURNED', 'pinky1'),
    ('COOK', 'RESUMED', ''), ('COOK', 'CANCELED', '')])
def test_events_without_announcement(task, state, robot):
    """표에 없는 이벤트와 로봇 없는 표정 전용 안내는 내지 않는다."""
    v = voice_events.VoiceEvents()
    assert v.from_task(task, state, robot, 0.0) is None


def test_repeat_is_suppressed_per_robot():
    """같은 로봇의 같은 안내만 5초 안에서 막고, 사이에 다른 안내면 냄."""
    v = voice_events.VoiceEvents()
    assert v.from_task('GUIDE', 'AT_START', 'pinky1', 10.0)
    assert v.from_task('GUIDE', 'AT_START', 'pinky1', 14.9) is None
    assert v.from_task('GUIDE', 'AT_START', 'pinky2', 14.9)
    assert v.from_task('GUIDE', 'AT_START', 'pinky1', 15.0)
    assert v.from_task('SERVE', 'SUSPENDED', 'pinky1', 15.1)
    assert v.from_task('SERVE', 'RESUMED', 'pinky1', 15.2)
    assert v.from_task('SERVE', 'SUSPENDED', 'pinky1', 15.3)


def test_low_battery_return_log():
    """배터리 낮음 복귀 기록만 안내하고 보통 복귀는 안내하지 않는다."""
    v = voice_events.VoiceEvents()
    row = dict(event='RETURN_HOME', robot_id='pinky1',
               reason='low_battery=22.0% raw=22.0%')
    assert _read(v.from_log(row, 0.0)) == ('battery_low', 'pinky1', True)
    assert v.from_log(dict(row, reason='released=canceled'), 9.0) is None
    assert v.from_log(dict(event='ROUTE', robot_id='pinky1'), 9.0) is None


def _central(accepted=True, replayed=False):
    """central_control 콜백만 부르기 위한 대역."""
    node_mod = pytest.importorskip('frybot_control.central_control_node')
    sent = []
    rest = types.SimpleNamespace(
        now=0.0, order_requests={(1, 'k')} if replayed else set(),
        check_in=lambda n: (accepted, 1, 2, ''),
        place_order=lambda *a, **k: (accepted, 5, ''))
    n = types.SimpleNamespace(
        lock=threading.RLock(), rest=rest, order_session='s',
        pub_voice=types.SimpleNamespace(
            publish=lambda m: sent.append(_read(m.data))))
    n._say = types.MethodType(node_mod.CentralControl._say, n)
    return node_mod.CentralControl, n, sent


@pytest.mark.parametrize('accepted', [True, False])
def test_check_in_says_welcome_only_when_accepted(accepted):
    """접수를 받은 때만 매장 공통 환영 안내."""
    cls, n, sent = _central(accepted)
    cls._check_in(n, types.SimpleNamespace(party_size=2),
                  types.SimpleNamespace())
    assert sent == ([('welcome', '', True)] if accepted else [])


@pytest.mark.parametrize('replayed', [True, False])
def test_order_says_received_once(replayed):
    """새 주문만 안내하고 같은 요청의 재응답은 안내하지 않는다."""
    cls, n, sent = _central(replayed=replayed)
    cls._place_order(n, types.SimpleNamespace(
        session='s', request_key='k', visit_id=1, table_id=2,
        menu_codes=['FRIED'], quantities=[1]), types.SimpleNamespace())
    assert sent == ([] if replayed else [('order_received', '', True)])


def test_voice_off_publishes_nothing():
    """voice:=false(발행자 없음)면 아무 일도 하지 않는다."""
    cls, n, sent = _central()
    n.pub_voice = None
    cls._check_in(n, types.SimpleNamespace(party_size=2),
                  types.SimpleNamespace())
    assert sent == []
