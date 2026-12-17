"""/voice_event 해석, LCD·LED, voice_player, server_bridge(작업 지시 59·63)."""
from collections import deque
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import types

from frybot_interfaces.msg import FleetHeartbeat
from frybot_voice import expressions
from frybot_voice import lcd_screen
from frybot_voice import robot_expression
from frybot_voice import server_bridge
from frybot_voice import tts
from frybot_voice import voice_player
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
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
        calls={}, warned=set(), led=_Client(), log=log,
        fms_timeout=3.0, beats=None, heard=False, alive_at=None, lost=False)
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


# [수정 2026-12-17] 작업 지시 68, T-130: 관제 생존 신호가 끊기면 LCD 끔
def _beat_then_lose(node, clock, sec=3.1):
    node.on_heartbeat(None)
    clock[0] += sec
    node.on_timer()


def test_text_turns_off_when_fms_is_lost(node, clock):
    """3초까지는 두고, 넘기면 끈다. LED 는 부르지 않고 로그는 한 번."""
    node.on_event(_msg('guide_resume'))
    sent = len(node.led.sent)
    _beat_then_lose(node, clock, 2.9)
    assert _seen(node) == [TEXT, 'light 1']
    clock[0] += 0.2
    for _ in range(5):
        node.on_timer()
        clock[0] += 3.1
    assert _seen(node) == [TEXT, 'light 1', *OFF]
    assert len(node.led.sent) == sent and len(node.log.logs) == 1


def test_fms_loss_stops_playing_and_drops_waiting(node, clock):
    """재생 중이면 끊고, 미뤄 둔 화면도 다시 이어진 뒤 나오지 않는다."""
    node.on_event(_msg('serve_arrive'))
    node.on_event(_msg('guide_resume'))
    _beat_then_lose(node, clock)
    assert _seen(node) == [*HAPPY, *OFF]
    assert not node.screen.timer.running
    node.on_heartbeat(None)
    node.on_timer()
    node.screen.on_timer()
    assert _seen(node) == [*HAPPY, *OFF]


def test_without_heartbeat_text_stays(node, clock):
    """생존 신호를 받은 적이 없으면 예전처럼 문구가 남는다."""
    node.on_event(_msg('guide_resume'))
    clock[0] += 60.0
    node.on_timer()
    assert _seen(node) == [TEXT, 'light 1'] and not node.log.logs


def test_new_event_shows_after_fms_returns(node, clock):
    """다시 이어진 뒤의 새 안내는 보이고, 또 끊기면 로그도 다시 남는다."""
    _beat_then_lose(node, clock)
    node.on_heartbeat(None)
    node.on_event(_msg('guide_resume'))
    node.on_timer()
    assert _seen(node) == [TEXT, 'light 1']
    _beat_then_lose(node, clock)
    assert _seen(node) == [TEXT, 'light 1', *OFF]
    assert len([x for x in node.log.logs if '생존' in x]) == 2


def test_event_before_returning_heartbeat(node, clock):
    """생존 신호보다 먼저 온 안내는 보이되, 신호가 안 오면 꺼진다."""
    _beat_then_lose(node, clock)
    node.on_event(_msg('guide_resume'))
    node.on_timer()
    assert _seen(node) == [TEXT, 'light 1']
    clock[0] += 3.1
    node.on_timer()
    assert _seen(node) == [TEXT, 'light 1', *OFF]
    assert len(node.log.logs) == 1


def test_fms_timeout_zero_disables_watch(node, clock):
    """0 이면 끊겨도 문구를 그대로 둔다."""
    node.fms_timeout = 0.0
    node.on_event(_msg('guide_resume'))
    _beat_then_lose(node, clock, 60.0)
    assert _seen(node) == [TEXT, 'light 1'] and not node.log.logs


def test_real_node_reads_heartbeat_in_timer(monkeypatch):
    """실제 구독을 타이머에서 읽는다: 오는 동안 유지, 끊기면 끈다."""
    _use_lcd(monkeypatch, _Lcd)
    rclpy.init(domain_id=87)  # 켜져 있을 수 있는 관제와 섞이지 않게
    executor = SingleThreadedExecutor()
    try:
        n = robot_expression.RobotExpression(
            parameter_overrides=[Parameter('fms_timeout', value=0.6)])
        sender = rclpy.create_node('fms_test_pub')
        pub = sender.create_publisher(FleetHeartbeat, '/fms/heartbeat', 10)
        executor.add_node(n)

        def run(sec, until, beat):
            end = time.monotonic() + sec
            while time.monotonic() < end and not until():
                if beat:
                    pub.publish(FleetHeartbeat())
                executor.spin_once(timeout_sec=0.05)

        run(10.0, lambda: n.heard, True)
        assert n.heard
        n.on_event(_msg('guide_resume'))
        run(1.5, lambda: False, True)
        assert n.screen.lit
        run(5.0, lambda: not n.screen.lit, False)
        assert not n.screen.lit and n.lost
        n.destroy_node()
        sender.destroy_node()
    finally:
        executor.shutdown()
        rclpy.try_shutdown()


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


# [수정 2026-12-17] 작업 지시 68, T-130: 합성은 작업 스레드에서
class _Tts:
    """합성이 gate 를 기다리는 TTS 대역. 재생은 바로 끝난다."""

    def __init__(self):
        self.gate, self.played, self.threads = threading.Event(), [], []
        self.playing = False

    def synth(self, text):
        self.threads.append(threading.current_thread().name)
        if text == '빨리':
            return text
        self.gate.wait(5.0)
        if text == '실패':
            raise OSError('인터넷 없음')
        return text

    def play(self, path):
        assert threading.current_thread() is threading.main_thread()
        self.played.append(getattr(path, 'stem', path))
        return types.SimpleNamespace(
            poll=lambda: None if self.playing else 0)


@pytest.fixture
def speaker(player):
    """느린 TTS 대역을 단 voice_player 대역."""
    log = _logger()
    player.__dict__.update(
        tts=_Tts(), phrases={'welcome': '문장'}, audio_dir=AUDIO,
        playback=None, job=None, job_until=0.0, synth_timeout=20.0, log=log)
    player.get_logger = lambda: log
    yield player
    player.tts.gate.set()


def _run(player, count):
    """재생·실패가 count 건이 될 때까지 타이머를 돌린다."""
    end = time.monotonic() + 5.0
    while len(player.tts.played) + len(player.log.logs) < count:
        assert time.monotonic() < end
        player.play_next()
        time.sleep(0.001)


def test_slow_synth_does_not_block_and_keeps_order(speaker):
    """합성 중에도 안내를 받고, 녹음 안내도 앞지르지 않는다."""
    speaker.say(String(data='첫째'))
    start = time.monotonic()
    speaker.play_next()
    speaker.say(String(data='welcome'))
    speaker.say(String(data='셋째'))
    for _ in range(5):
        speaker.play_next()
    assert time.monotonic() - start < 1.0
    assert not speaker.tts.played and len(speaker.pending_audio) == 2
    speaker.tts.gate.set()
    _run(speaker, 3)
    assert speaker.tts.played == ['첫째', 'welcome', '셋째']
    assert speaker.tts.threads == [voice_player.SYNTH_THREAD] * 2


def test_next_waits_for_playback(speaker):
    """재생이 끝나기 전에는 다음 안내를 꺼내지 않는다."""
    speaker.tts.playing = True
    speaker.say(String(data='welcome'))
    speaker.say(String(data='빨리'))
    for _ in range(3):
        speaker.play_next()
    assert speaker.tts.played == ['welcome'] and speaker.job is None
    speaker.tts.playing = False
    _run(speaker, 2)
    assert speaker.tts.played == ['welcome', '빨리']


# [수정 2026-12-17] 작업 지시 78(T-139): 신규
def test_restart_voice_goes_first_and_reports_start(speaker):
    """재출발 안내는 맨 앞에서 재생하고, 시작하면 관제에 알린다."""
    sent = []
    speaker.phrases['restart_move'] = '다시 움직입니다.'
    speaker.pub_started = types.SimpleNamespace(
        publish=lambda m: sent.append(m.data))
    speaker.tts.playing = True
    speaker.say(_msg('welcome', 'pinky1'))
    speaker.play_next()
    speaker.say(_msg('error_stop', 'pinky1'))
    speaker.say(_msg('restart_move', ''))
    assert not sent and speaker.pending_audio[0][0] == 'restart_move'
    speaker.tts.playing = False
    speaker.play_next()
    assert speaker.tts.played[-1] == 'restart_move'
    assert sent == ['restart_move']


def test_failed_synth_skips_only_that_one(speaker):
    """합성이 실패하면 그 안내만 건너뛴다."""
    speaker.tts.gate.set()
    for text in ('실패', '다음'):
        speaker.say(String(data=text))
    _run(speaker, 2)
    assert speaker.tts.played == ['다음'] and len(speaker.log.logs) == 1


def test_endless_synth_times_out(speaker):
    """제한 시간을 넘기면 버리고 다음으로. 늦은 결과는 재생하지 않는다."""
    speaker.synth_timeout = 0.05
    speaker.say(String(data='끝없음'))
    speaker.say(String(data='빨리'))
    _run(speaker, 2)
    speaker.tts.gate.set()
    time.sleep(0.05)
    speaker.play_next()
    assert speaker.tts.played == ['빨리'] and len(speaker.log.logs) == 1


def test_failed_synth_leaves_no_part_file(monkeypatch, tmp_path):
    """실패한 합성의 임시 파일을 지우고, 성공하면 저장본만 남긴다."""
    def half(text, path):
        Path(path).write_bytes(b'x')
        raise OSError('edge')

    def no_gtts(venv):
        raise ImportError('gtts')
    monkeypatch.setattr(tts, '_edge_tts_save', half)
    monkeypatch.setattr(tts, '_import_gtts', no_gtts)
    maker = tts.KoreanTTS(cache_dir=str(tmp_path))
    with pytest.raises(ImportError):
        maker.synth('문장')
    assert not list(tmp_path.iterdir())
    monkeypatch.setattr(tts, '_edge_tts_save',
                        lambda text, path: Path(path).write_bytes(b'x'))
    saved = Path(maker.synth('문장'))
    assert list(tmp_path.iterdir()) == [saved]


# 합성이 asyncio 의 이름 찾기(DNS) 스레드에서 20초 멈춘 상황으로 종료를 봄
EXIT_SCRIPT = """
import asyncio, time
from frybot_voice import voice_player

def stuck(self, text):
    print('SYNTH', flush=True)
    async def lookup():
        await asyncio.get_running_loop().run_in_executor(
            None, time.sleep, 20)
    asyncio.run(lookup())

voice_player.KoreanTTS.synth = stuck
make = voice_player.VoicePlayer.__init__
def init(self):
    make(self)
    self.pending_audio.append(('x', 'x'))
voice_player.VoicePlayer.__init__ = init
voice_player.main()
"""


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_exit_while_synthesizing(sig):
    """합성이 멈춰 있어도 Ctrl-C·런치 종료에 바로 끝난다."""
    proc = subprocess.Popen([sys.executable, '-c', EXIT_SCRIPT],
                            stdout=subprocess.PIPE, text=True,
                            env=dict(os.environ, ROS_DOMAIN_ID='87'))
    try:
        assert proc.stdout.readline().strip() == 'SYNTH'
        start = time.monotonic()
        proc.send_signal(sig)
        assert proc.wait(timeout=10) == 0
        assert time.monotonic() - start < 3.0
    finally:
        proc.kill()
        proc.wait()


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
