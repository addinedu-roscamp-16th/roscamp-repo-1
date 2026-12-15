"""/voice_event 해석, 표정·LED, voice_player, server_bridge(작업 지시 59)."""
from collections import deque
import json
from pathlib import Path
import types

from frybot_voice import expressions
from frybot_voice import robot_expression
from frybot_voice import server_bridge
from frybot_voice import voice_player
import pytest
from std_msgs.msg import String

AUDIO = Path(__file__).parents[1] / 'audio'


def _msg(event, robot_id='pinky1', speak=True):
    return String(data=json.dumps(
        {'event': event, 'robot_id': robot_id, 'speak': speak}))


def _logger():
    logs = []
    add = logs.append
    return types.SimpleNamespace(logs=logs, warning=add, info=add, error=add)


class _Client:
    """서비스 클라이언트 대역. 답은 오지 않는다."""

    def __init__(self, ready=True):
        self.ready, self.sent, self.removed = ready, [], []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.sent.append(request)
        return types.SimpleNamespace(done=lambda: False,
                                     add_done_callback=lambda cb: None)

    def remove_pending_request(self, future):
        self.removed.append(future)


@pytest.fixture
def clock(monkeypatch):
    """robot_expression 의 시계를 손으로 돌린다."""
    t = [100.0]
    monkeypatch.setattr(robot_expression, 'time',
                        types.SimpleNamespace(monotonic=lambda: t[0]))
    return t


@pytest.fixture
def node():
    """ROS 없이 콜백만 부르는 pinky1 의 robot_expression 대역."""
    if robot_expression.Emotion is None:
        pytest.skip('pinky_interfaces 없음')
    n = robot_expression.RobotExpression.__new__(
        robot_expression.RobotExpression)
    log = _logger()
    n.__dict__.update(
        robot_id='pinky1', hold_sec=3.0, hold_until=0.0, waiting=None,
        calls={}, warned=set(), emotion=_Client(), led=_Client(), log=log)
    n.get_logger = lambda: log
    return n


def test_parse_accepts_both_formats():
    """관제 JSON 과 예전의 안내 이름·문장을 모두 읽는다."""
    assert expressions.parse(_msg('go_home', 'pinky3', False).data) == (
        'go_home', 'pinky3', False, True)
    assert expressions.parse(' serve_arrive ') == ('serve_arrive', '', True,
                                                   False)
    for bad in ('', '{', '{}', '{"event": 3}'):
        assert expressions.parse(bad) is None


def test_table_names_exist():
    """idle 말고는 모두 phrases.tsv 에 있는 안내 이름이다."""
    names = {line.split('\t')[0] for line in
             (AUDIO / 'phrases.tsv').read_text(encoding='utf-8').splitlines()}
    assert set(expressions.EXPRESSIONS) - {'idle'} <= names


@pytest.mark.parametrize('event', sorted(expressions.EXPRESSIONS))
def test_node_calls_services_from_table(node, clock, event):
    """안내마다 표의 표정과 색으로 서비스를 부른다."""
    node.on_event(_msg(event))
    emotion, color = expressions.EXPRESSIONS[event]
    assert [r.emotion for r in node.emotion.sent] == [emotion]
    assert [(r.command, r.r, r.g, r.b) for r in node.led.sent] == (
        [('fill', *color)] if color else [])


def test_node_ignores_other_robots(node, clock):
    """다른 로봇, 매장 공통, 예전 형식, 표에 없는 안내는 무시한다."""
    for m in (_msg('go_home', 'pinky2'), _msg('order_received', ''),
              String(data='go_home'), _msg('cooking_start')):
        node.on_event(m)
    assert not node.emotion.sent and not node.led.sent


def test_node_holds_then_shows_latest(node, clock):
    """도착 직후의 복귀는 3초 뒤에, 오류는 바로 보인다."""
    node.on_event(_msg('serve_arrive'))
    node.on_event(_msg('go_home'))
    node.on_timer()
    assert [r.emotion for r in node.emotion.sent] == ['happy']
    clock[0] += 3.0
    node.on_timer()
    node.on_event(_msg('error_stop'))
    assert [r.emotion for r in node.emotion.sent] == ['happy', 'basic', 'sad']
    assert len(node.emotion.removed) == 2  # 답 없는 앞 호출은 버림


def test_node_without_server_only_warns_once(node, clock):
    """서버가 없으면 부르지 않고 서비스마다 한 번만 경고한다."""
    node.emotion.ready = node.led.ready = False
    node.on_event(_msg('error_stop'))
    node.on_event(_msg('error_stop'))
    assert not node.emotion.sent and len(node.log.logs) == 2


@pytest.fixture
def player():
    """ROS 없이 say 만 부르는 voice_player 대역."""
    p = voice_player.VoicePlayer.__new__(voice_player.VoicePlayer)
    p.__dict__.update(events_by_text={'문장': 'welcome'},
                      pending_audio=deque(maxlen=10), emotion_client=None)
    return p


def test_player_json_and_plain(player):
    """JSON 은 소리 여부를 따르고 같은 안내는 대기열에 하나만 둔다."""
    player.say(_msg('error_stop', 'pinky1'))
    player.say(_msg('error_stop', 'pinky2'))
    player.say(_msg('welcome', 'pinky1', speak=False))
    player.say(String(data='{bad'))
    player.say(String(data='serve_take'))
    player.say(String(data='문장'))
    assert [e for e, _ in player.pending_audio] == [
        'error_stop', 'serve_take', 'welcome']


def test_bridge_ignores_bad_input():
    """JSON 객체가 아닌 명령은 경고만, 응답도 예외 없이 dict 로 읽는다."""
    log = _logger()
    b = types.SimpleNamespace(get_logger=lambda: log)
    for data in ('not json', '[1]'):
        server_bridge.ServerBridge.on_command(b, String(data=data))
    assert len(log.logs) == 2
    assert server_bridge._json_object(b'<html>') == {'detail': '<html>'}
    assert server_bridge._json_object(b'[1]') == {'detail': [1]}
    assert server_bridge._json_object(b'') == {}
