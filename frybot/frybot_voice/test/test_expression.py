"""/voice_event 해석, LCD·LED, voice_player, server_bridge(작업 지시 59·63)."""
from collections import deque
import json
from pathlib import Path
import sys
import types

from frybot_voice import expressions
from frybot_voice import lcd_screen
from frybot_voice import robot_expression
from frybot_voice import server_bridge
from frybot_voice import voice_player
import pytest
from std_msgs.msg import String

AUDIO = Path(__file__).parents[1] / 'audio'
LCD_DIR = Path(__file__).parents[1] / 'lcd'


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


# [수정 2026-12-16] 작업 지시 63: LCD·타이머 대역
class _Timer:
    """rclpy 타이머 대역. 멈췄는지만 기억한다."""

    def __init__(self):
        self.running = True

    def cancel(self):
        self.running = False

    def reset(self):
        self.running = True


class _Lcd:
    """pinky_lcd.LCD 대역. 보낸 것을 순서대로 남긴다."""

    def __init__(self):
        self.calls = _Gpio.calls = ['clear', 'pwm 100']  # 실제 LCD() 처럼
        self.bl = types.SimpleNamespace(
            stop=lambda: self.calls.append('pwm stop'))

    def img_show(self, image):
        assert image.size == (320, 240) and image.mode == 'RGB'
        self.calls.append(image)

    def clear(self):
        self.calls.append('clear')

    def close(self):
        self.calls.append('close')


# [수정 2026-12-16] 작업 지시 65: 백라이트를 핀으로 직접 켜고 끔
class _Gpio:
    """RPi.GPIO 대역. 백라이트 핀에 쓴 값을 LCD 대역의 기록에 남긴다."""

    HIGH, LOW = 1, 0
    calls = []

    @classmethod
    def output(cls, pin, value):
        assert pin == 18
        cls.calls.append(f'light {value}')


def _use_lcd(monkeypatch, lcd_class):
    module = types.ModuleType('pinky_emotion.pinky_lcd')
    module.LCD, module.GPIO, module.BL_PIN = lcd_class, _Gpio, 18
    package = types.ModuleType('pinky_emotion')
    package.pinky_lcd = module
    monkeypatch.setitem(sys.modules, 'pinky_emotion', package)
    monkeypatch.setitem(sys.modules, 'pinky_emotion.pinky_lcd', module)


def _node():
    """ROS 없이 콜백만 부르는 pinky1 의 robot_expression 대역."""
    if robot_expression.SetLed is None:
        pytest.skip('pinky_interfaces 없음')
    n = robot_expression.RobotExpression.__new__(
        robot_expression.RobotExpression)
    log = _logger()
    n.__dict__.update(
        robot_id='pinky1', hold_sec=3.0, hold_until=0.0, waiting=None,
        calls={}, warned=set(), led=_Client(), log=log)
    n.get_logger = lambda: log
    n.create_timer = lambda sec, func: _Timer()
    n.screen = lcd_screen.LcdScreen(n, LCD_DIR, expressions.TIMED_STILLS)
    return n


@pytest.fixture
def node(monkeypatch):
    """LCD 대역을 쓰는 노드 대역. 켜면서 낸 호출은 지워 둔다."""
    _use_lcd(monkeypatch, _Lcd)
    n = _node()
    assert n.screen.lcd.calls == ['clear', 'pwm 100', 'pwm stop', 'light 0']
    n.screen.lcd.calls.clear()
    return n


def _seen(node):
    """LCD 에 보낸 것을 이름으로. 이어진 표정 프레임은 'happy' 하나."""
    s, out = node.screen, []
    for call in s.lcd.calls:
        name = call
        if not isinstance(call, str):
            name = next((k for k, v in s.stills.items() if v is call),
                        'happy')
            if name == 'happy' and call is not s.clips['happy'][0]:
                continue  # 첫 장만 셈
        out.append(name)
    return out


def _play(node, ticks=100):
    """타이머가 멈출 때까지 돌리고 돈 횟수를 준다."""
    for i in range(ticks):
        if not node.screen.timer.running:
            return i
        node.screen.on_timer()
    raise AssertionError('타이머가 멈추지 않음')


HAPPY = ['happy', 'light 1']
TEXT = 'guide_follow'
ARRIVE = 'guide_arrive'
OFF = ['light 0', 'clear']


def test_parse_accepts_both_formats():
    """관제 JSON 과 예전의 안내 이름·문장을 모두 읽는다."""
    assert expressions.parse(_msg('go_home', 'pinky3', False).data) == (
        'go_home', 'pinky3', False, True)
    assert expressions.parse(' serve_arrive ') == ('serve_arrive', '', True,
                                                   False)
    for bad in ('', '{', '{}', '{"event": 3}'):
        assert expressions.parse(bad) is None


def test_table_names_exist():
    """소리 없는 둘 말고는 모두 phrases.tsv 에 있는 안내 이름이다."""
    names = {line.split('\t')[0] for line in
             (AUDIO / 'phrases.tsv').read_text(encoding='utf-8').splitlines()}
    silent = {'idle', 'guide_resume'}
    assert set(expressions.EXPRESSIONS) - silent <= names


def test_images_match_table():
    """표의 그림이 있고 happy 는 34장(10 Hz, 3.4초)이다."""
    clips, stills = lcd_screen._load(LCD_DIR)
    assert set(expressions.TIMED_STILLS) <= set(stills)
    for clip, still, _ in expressions.EXPRESSIONS.values():
        assert clip is None or clip in {*clips, *expressions.TIMED_STILLS}
        assert still is None or still in stills
    assert len(clips['happy']) == 34


@pytest.mark.parametrize('event', sorted(expressions.EXPRESSIONS))
def test_lcd_and_led_follow_table(node, clock, event):
    """작업 지시 63·66 의 표: 켜는 안내 넷 말고는 LCD 를 끈다."""
    node.on_event(_msg('guide_resume'))  # 문구가 떠 있는 상태에서 시작
    node.screen.lcd.calls.clear()
    node.led.sent.clear()
    clock[0] += 3.0
    node.on_event(_msg(event))
    _play(node)
    assert _seen(node) == {
        'guide_follow': ['happy', TEXT],
        'guide_resume': [],  # 이미 떠 있어 다시 보내지 않음
        'guide_arrive': [ARRIVE, *OFF],
        'serve_arrive': ['happy', *OFF]}.get(event, OFF)
    color = {
        'idle': (80, 80, 80), 'welcome': (0, 0, 255),
        'guide_follow': (0, 0, 255), 'guide_resume': (0, 0, 255),
        'guide_arrive': (0, 255, 0), 'serve_start': (255, 160, 0),
        'serve_arrive': (0, 255, 0), 'return_done': (255, 160, 0),
        'go_home': (80, 80, 80), 'error_stop': (255, 0, 0),
        'battery_low': (255, 60, 0)}.get(event)
    assert [(r.command, r.r, r.g, r.b) for r in node.led.sent] == (
        [('fill', *color)] if color else [])


def test_happy_plays_once_then_text_is_sent_once(node, clock):
    """happy 는 3.4초 한 번, 문구는 한 번만 보내고 타이머가 멈춘다."""
    node.on_event(_msg('guide_follow'))
    assert _play(node) == 34
    assert _seen(node) == [*HAPPY, TEXT]
    sent = len(node.screen.lcd.calls)
    node.screen.on_timer()  # 늦게 온 콜백
    node.on_event(_msg('guide_resume'))
    assert len(node.screen.lcd.calls) == sent
    assert not node.screen.timer.running


def test_off_screen_is_not_cleared_again(node, clock):
    """꺼진 화면에는 아무것도 보내지 않는다."""
    node.on_event(_msg('idle'))
    node.on_event(_msg('go_home'))
    assert node.screen.lcd.calls == [] and not node.screen.timer.running


def test_only_latest_event_is_applied_after_happy(node, clock):
    """재생 중에 온 안내는 재생이 끝난 뒤 마지막 것만 적용한다."""
    node.on_event(_msg('serve_arrive'))
    node.on_event(_msg('guide_resume'))
    node.on_event(_msg('go_home'))
    assert _seen(node) == HAPPY
    assert _play(node) == 34
    assert _seen(node) == [*HAPPY, *OFF]


def test_arrival_during_happy_skips_text(node, clock):
    """안내 시작의 재생 중에 도착하면 도착 문구만 보이고 꺼진다."""
    node.on_event(_msg('guide_follow'))
    node.on_event(_msg('guide_arrive'))
    _play(node)
    assert _seen(node) == [*HAPPY, ARRIVE, *OFF]


# [수정 2026-12-16] 작업 지시 66: 자리 도착 문구
def test_arrival_text_turns_itself_off(node, clock):
    """다음 안내가 없어도 2초 뒤 꺼지고, 그림은 한 번만 보낸다."""
    node.on_event(_msg('guide_resume'))
    node.on_event(_msg('guide_arrive'))
    assert _play(node) * lcd_screen.FRAME_SEC == pytest.approx(2.0)
    assert _seen(node) == [TEXT, 'light 1', ARRIVE, *OFF]


def test_event_during_arrival_text_waits_two_seconds(node, clock):
    """2초 안에 온 안내는 2초를 채운 뒤 바뀐다."""
    node.on_event(_msg('guide_arrive'))
    node.screen.on_timer()
    node.on_event(_msg('go_home'))
    node.on_event(_msg('guide_follow'))
    assert _seen(node) == [ARRIVE, 'light 1']
    for _ in range(18):
        node.screen.on_timer()
    assert _seen(node) == [ARRIVE, 'light 1']
    _play(node)
    assert _seen(node) == [ARRIVE, 'light 1', 'happy', TEXT]


def test_error_turns_arrival_text_off_at_once(node, clock):
    """도착 문구도 오류가 오면 바로 꺼진다."""
    node.on_event(_msg('guide_arrive'))
    node.on_event(_msg('error_stop'))
    assert _seen(node) == [ARRIVE, 'light 1', *OFF]
    assert not node.screen.timer.running


def test_error_stops_happy_at_once(node, clock):
    """오류는 재생을 바로 끊고 미뤄 둔 안내도 버린다."""
    node.on_event(_msg('guide_follow'))
    node.screen.on_timer()
    node.on_event(_msg('go_home'))
    node.on_event(_msg('error_stop'))
    assert _seen(node) == [*HAPPY, *OFF]
    assert not node.screen.timer.running
    node.on_event(_msg('guide_resume'))
    assert _seen(node) == [*HAPPY, *OFF, TEXT, 'light 1']


def test_node_ignores_other_robots(node, clock):
    """다른 로봇, 매장 공통, 예전 형식, 표에 없는 안내는 무시한다."""
    for m in (_msg('guide_follow', 'pinky2'), _msg('order_received', ''),
              String(data='guide_follow'), _msg('cooking_start')):
        node.on_event(m)
    assert not node.screen.lcd.calls and not node.led.sent


def test_led_holds_then_shows_latest(node, clock):
    """LED 는 예전처럼 3초 유지하고, 오류는 바로 보인다."""
    node.on_event(_msg('serve_arrive'))
    node.on_event(_msg('go_home'))
    node.on_timer()
    assert [r.g for r in node.led.sent] == [255]
    clock[0] += 3.0
    node.on_timer()
    node.on_event(_msg('error_stop'))
    assert [(r.r, r.g) for r in node.led.sent] == [
        (0, 255), (80, 80), (255, 0)]
    assert len(node.led.removed) == 2  # 답 없는 앞 호출은 버림


def test_led_without_server_only_warns_once(node, clock):
    """LED 서버가 없으면 부르지 않고 한 번만 경고한다."""
    node.led.ready = False
    node.on_event(_msg('error_stop'))
    node.on_event(_msg('error_stop'))
    assert not node.led.sent and len(node.log.logs) == 1


def _no_gpio():
    raise RuntimeError('GPIO 없음')


@pytest.mark.parametrize('lcd_class', [None, _no_gpio])
def test_led_works_without_lcd(monkeypatch, clock, lcd_class):
    """LCD 모듈이 없거나 초기화에 실패하면 경고 한 번, LED 는 동작."""
    if lcd_class is None:
        monkeypatch.setitem(sys.modules, 'pinky_emotion', None)
    else:
        _use_lcd(monkeypatch, lcd_class)
    n = _node()
    n.on_event(_msg('guide_follow'))
    n.on_event(_msg('error_stop'))
    n.screen.close()
    assert len([x for x in n.log.logs if 'LCD' in x]) == 1
    assert len(n.led.sent) == 2 and not n.screen.timer.running


def test_lcd_error_while_playing_keeps_led(node, clock):
    """재생 중 SPI 오류가 나면 백라이트를 끄고 LED 는 계속 동작한다."""
    lcd = node.screen.lcd
    node.on_event(_msg('guide_follow'))

    def broken(image):
        raise OSError('spi')
    node.screen.lcd.img_show = broken
    _play(node)
    assert lcd.calls[-1] == 'light 0' and node.screen.lcd is None
    node.on_event(_msg('error_stop'))
    assert len(node.log.logs) == 2  # LCD 경고와 LED 의 앞 호출 응답 없음
    assert len(node.led.sent) == 2


def test_close_clears_and_releases_lcd(node, clock):
    """끝낼 때 화면을 지우고 닫는다."""
    lcd = node.screen.lcd
    node.on_event(_msg('guide_resume'))
    lcd.calls.clear()
    node.screen.close()
    assert lcd.calls == [*OFF, 'close']


# [수정 2026-12-16] 작업 지시 65: 실제 pinky_lcd.LCD 를 가짜 핀 위에서 봄
def test_backlight_pin_with_real_lcd_class(monkeypatch):
    """연 뒤 PWM 이 멈추고, 켜기·끄기·오류·종료 때 핀이 한 번씩 바뀐다."""
    pytest.importorskip('pinky_emotion')
    log, pwm = [], types.SimpleNamespace(running=False, stops=0)

    class Pwm:
        """로봇의 rpi-lgpio 0.6 처럼 stop 은 되풀이해도 되고 핀을 끈다."""

        def __init__(self, pin, hz):
            assert (pin, hz) == (18, 1000)

        def start(self, duty):
            pwm.running = True
            log.append(duty)

        def stop(self):
            pwm.running = False
            pwm.stops += 1
            log.append(0)

    def output(pin, value):
        if pin == 18:
            assert not pwm.running
            log.append(value)

    gpio = types.ModuleType('RPi.GPIO')
    gpio.__dict__.update(
        BCM=11, OUT=0, HIGH=1, LOW=0, PWM=Pwm, output=output,
        setmode=lambda mode: None, setwarnings=lambda on: None,
        setup=lambda pin, mode: None, cleanup=lambda pins: log.append('free'))
    rpi, spidev = types.ModuleType('RPi'), types.ModuleType('spidev')
    rpi.GPIO = gpio

    def big_write(data):
        if len(data) > 100:  # 화면 내용(초기화 값은 짧음)
            if log[-1:] != ['image']:
                log.append('image')

    spidev.SpiDev = lambda: types.SimpleNamespace(
        open=lambda bus, device: None, close=lambda: None,
        writebytes=lambda data: None, writebytes2=big_write)
    for name, module in (('RPi', rpi), ('RPi.GPIO', gpio),
                         ('spidev', spidev)):
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.delitem(sys.modules, 'pinky_emotion.pinky_lcd', raising=False)

    n = _node()
    assert log == [100, 'image', 0, 0] and not pwm.running, n.log.logs
    log.clear()
    n.screen.show(None, TEXT)
    assert log == ['image', 1]  # 그린 뒤에 켬
    n.screen.show(None, None)
    assert log == ['image', 1, 0, 'image']  # 끈 뒤에 지움
    log.clear()
    n.screen.show(None, TEXT)
    n.screen.close()  # LCD.close() 가 stop 을 다시 불러도 됨
    assert log == ['image', 1, 0, 'image', 0, 'free'] and pwm.stops == 2
    assert not n.log.logs

    n = _node()
    log.clear()
    n.screen.show(None, TEXT)
    n.screen.lcd.img_show = lambda image: 1 / 0
    n.screen.show('happy', None)
    assert log == ['image', 1, 0] and n.screen.lcd is None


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
