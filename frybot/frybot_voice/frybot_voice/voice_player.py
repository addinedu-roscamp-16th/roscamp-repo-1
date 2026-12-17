from collections import deque
from concurrent.futures import Future
import os
from pathlib import Path
import sys
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

# [수정 2026-12-15] 작업 지시 59: 표정 표(EMOTIONS)를 expressions 로 옮김
from frybot_voice import expressions
from frybot_voice.tts import KoreanTTS


# [수정 2026-12-17] 작업 지시 68, T-130: 합성 스레드 이름(종료 때 찾음)
SYNTH_THREAD = 'tts_synth'
# [수정 2026-12-17] 작업 지시 78(T-139): 정지를 풀고 다시 움직일 때의 안내
RESTART = 'restart_move'


def _synth(tts: KoreanTTS, text: str, job: Future) -> None:
    """작업 스레드에서 음성 파일을 만들어 결과를 job 에 남긴다.

    ROS 호출은 하지 않는다. 로그와 재생은 job 을 본 타이머가 한다.

    Args:
        tts: 음성 합성기.
        text: 읽을 문장.
        job: 파일 경로나 예외를 받을 곳.
    """
    try:
        job.set_result(tts.synth(text))
    # 넓게 받는 이유는 play_next 와 같음(TTS 가 낼 예외를 정할 수 없음).
    # 예외는 버리지 않고 job 으로 넘김
    except Exception as exc:  # noqa: BLE001
        job.set_exception(exc)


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
        # [수정 2026-12-17] 작업 지시 68, T-130: 음성 합성은 작업 스레드에서.
        # 이 시간(초) 안에 못 끝내면 그 안내를 건너뜀
        self.synth_timeout = self.declare_parameter('synth_timeout', 20.0).value
        self.job = None  # 진행 중인 합성(Future). 한 번에 하나
        self.job_until = 0.0  # 합성을 기다릴 마지막 시각(time.monotonic)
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
        # [수정 2026-12-17] 작업 지시 78(T-139): 재출발 안내의 재생이
        # 시작되면 안내 이름을 냄. 관제가 이것을 보고 로봇을 출발시킴
        # (토픽 이름은 I/F 승인 전)
        self.pub_started = self.create_publisher(String, '/voice_started', 10)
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
        # [수정 2026-12-17] 작업 지시 78(T-139): 로봇이 기다리므로 맨 앞에
        if event == RESTART:
            self.pending_audio.appendleft((event, text))
            self.play_next()
        elif event != 'idle' and item.speak:
            self.pending_audio.append((event, text))

    def play_next(self):
        """앞 안내가 끝났으면 다음 안내를 재생하거나 합성을 맡긴다."""
        if self.playback is not None and self.playback.poll() is None:
            return
        # [수정 2026-12-17] 작업 지시 68, T-130: 합성이 끝날 때까지 다음
        # 안내를 꺼내지 않아 온 순서대로 하나씩 나옴
        if self.job is None and not self.pending_audio:
            return
        try:
            if self.job is not None:
                self._play_synthesized()
                return
            event, text = self.pending_audio.popleft()
            if event in self.phrases:
                recording = self.audio_dir / f'{event}.mp3'
                if recording.is_file():
                    self.playback = self.tts.play(recording)
                    if event == RESTART:  # [수정 2026-12-17] T-139
                        self.pub_started.publish(String(data=event))
                    return
            self._start_synth(self.phrases.get(event, text))
        # [수정 2026-12-15] 작업 지시 59(R09-13): 넓게 받는 이유: TTS(edge-tts,
        # gTTS)를 실행 중에 불러와 낼 예외를 정할 수 없고, 안내 하나의 실패로
        # 재생 노드가 죽으면 안 됨
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Voice playback failed: {exc}')

    # [수정 2026-12-17] 작업 지시 68, T-130: 신규
    def _start_synth(self, text: str) -> None:
        """작업 스레드 하나에 합성을 맡긴다.

        Args:
            text: 읽을 문장.
        """
        self.job = Future()
        self.job_until = time.monotonic() + self.synth_timeout
        threading.Thread(target=_synth, args=(self.tts, text, self.job),
                         name=SYNTH_THREAD, daemon=True).start()

    def _play_synthesized(self) -> None:
        """합성이 끝났으면 재생한다. 아직이면 그대로 돌아간다.

        Raises:
            TimeoutError: 제한 시간을 넘김. 남은 스레드의 결과는 버린다.
            Exception: 합성이나 재생이 낸 예외.
        """
        job = self.job
        if job.done():
            self.job = None
            self.playback = self.tts.play(job.result())
        elif time.monotonic() > self.job_until:
            self.job = None
            raise TimeoutError(
                f'음성 합성이 {self.synth_timeout:g}초 안에 끝나지 않음')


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
        # [수정 2026-12-17] 작업 지시 68, T-130: 합성이 이름 찾기(DNS)에서
        # 멈추면 파이썬이 asyncio 의 스레드를 기다리느라 못 끝남. 합성 중일
        # 때만, 정리를 마친 뒤 바로 끝냄
        if any(t.name == SYNTH_THREAD for t in threading.enumerate()):
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(0)
