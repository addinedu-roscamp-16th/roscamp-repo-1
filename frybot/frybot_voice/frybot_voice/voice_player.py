from collections import deque
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

# [수정 2026-12-15] 작업 지시 59: 표정 표(EMOTIONS)를 expressions 로 옮김
from frybot_voice import expressions
from frybot_voice.tts import KoreanTTS


class VoicePlayer(Node):
    def __init__(self):
        super().__init__('voice_player')
        self.tts = KoreanTTS(lang=self.declare_parameter('lang', 'ko').value)
        self.audio_dir = Path(get_package_share_directory('frybot_voice')) / 'audio'
        self.phrases = dict(
            line.split('\t', 1)
            for line in (self.audio_dir / 'phrases.tsv').read_text(encoding='utf-8').splitlines()
            if line.strip()
        )
        self.events_by_text = {text: event for event, text in self.phrases.items()}
        self.pending_audio = deque(maxlen=10)
        self.playback = None
        self.emotion_client = None
        try:
            from pinky_interfaces.srv import Emotion
        except ImportError:
            self.get_logger().info('pinky_interfaces unavailable. LCD control is disabled.')
        else:
            self.emotion_type = Emotion
            # [수정 2026-12-15] 작업 지시 59(R09-13): 절대 이름 -> 상대
            # 이름. 로봇 네임스페이스에서 띄우면 /<로봇>/set_emotion
            self.emotion_client = self.create_client(Emotion, 'set_emotion')
        self.create_subscription(String, 'voice_event', self.say, 10)
        self.create_timer(0.1, self.play_next)

    def say(self, msg):
        # [수정 2026-12-15] 작업 지시 59: 관제의 JSON(로봇 이름 포함)도 받음.
        # 이름·문장만 든 예전 형식은 그대로
        item = expressions.parse(msg.data)
        if item is None:
            return
        text = item.event
        event = self.events_by_text.get(text, text)
        emotion = expressions.EXPRESSIONS.get(event, (None, None))[0]
        # 로봇 이름이 있으면 표정은 그 로봇의 robot_expression 이 바꿈
        if (emotion and not item.robot_id and self.emotion_client
                and self.emotion_client.service_is_ready()):
            request = self.emotion_type.Request()
            request.emotion = emotion
            self.emotion_client.call_async(request)
        # 전체 정지처럼 여러 로봇이 같은 안내를 내면 대기열에 하나만 둠
        if item.tagged and (event, text) in self.pending_audio:
            return
        if event != 'idle' and item.speak:
            self.pending_audio.append((event, text))

    def play_next(self):
        if not self.pending_audio or (self.playback is not None and self.playback.poll() is None):
            return
        event, text = self.pending_audio.popleft()
        try:
            if event in self.phrases:
                recording = self.audio_dir / f'{event}.mp3'
                if recording.is_file():
                    self.playback = self.tts.play(recording)
                    return
            self.playback = self.tts.speak(self.phrases.get(event, text))
        # [수정 2026-12-15] 작업 지시 59(R09-13): 넓게 받는 이유: TTS(edge-tts,
        # gTTS)를 실행 중에 불러와 낼 예외를 정할 수 없고, 안내 하나의 실패로
        # 재생 노드가 죽으면 안 됨
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Voice playback failed: {exc}')


def main():
    rclpy.init()
    node = VoicePlayer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
