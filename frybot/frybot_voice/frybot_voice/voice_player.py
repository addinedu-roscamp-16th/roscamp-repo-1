from collections import deque
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from frybot_voice.tts import KoreanTTS


EMOTIONS = {
    'idle': 'basic',
    'welcome': 'hello',
    'guide_follow': 'interest',
    'guide_arrive': 'happy',
    'order_received': 'happy',
    'serve_arrive': 'happy',
    'serve_take': 'basic',
    'error_stop': 'sad',
}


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
            self.emotion_client = self.create_client(Emotion, '/set_emotion')
        self.create_subscription(String, 'voice_event', self.say, 10)
        self.create_timer(0.1, self.play_next)

    def say(self, msg):
        text = msg.data.strip()
        if not text:
            return
        event = self.events_by_text.get(text, text)
        emotion = EMOTIONS.get(event)
        if emotion and self.emotion_client and self.emotion_client.service_is_ready():
            request = self.emotion_type.Request()
            request.emotion = emotion
            self.emotion_client.call_async(request)
        if event != 'idle':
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
        except Exception as exc:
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
