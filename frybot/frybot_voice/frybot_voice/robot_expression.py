"""로봇 한 대의 LCD 표정과 LED 를 안내에 맞춰 바꾸는 노드.

[수정 2026-12-15] 작업 지시 59: 신규. 로봇에서 네임스페이스 /<robot_id> 로
띄운다. /voice_event 중 자기 로봇의 것만 받아 LCD 를 바꾸고 set_led
(pinky_led)를 부른다. 서버가 없거나 답이 없으면 경고만 남기고 기다리지
않는다(주행과 무관한 별도 프로세스).

[수정 2026-12-16] 작업 지시 63: set_emotion(emotion_server) 호출 대신 LCD 를
직접 그림(lcd_screen). LCD 를 쓰는 다른 프로그램과 함께 띄우지 않는다.
"""
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from frybot_voice import expressions
from frybot_voice import lcd_screen

try:
    from pinky_interfaces.srv import SetLed
except ImportError:  # pinky_interfaces 가 없는 PC
    SetLed = None


class RobotExpression(Node):
    """자기 로봇의 안내를 표정·LED 로 보여 준다."""

    def __init__(self, **kwargs):
        """파라미터 robot_id, hold_sec 를 읽고 구독·클라이언트를 만든다."""
        super().__init__('robot_expression', **kwargs)
        self.robot_id = self.declare_parameter('robot_id', 'pinky1').value
        # 도착 바로 뒤에 복귀가 이어져도 앞 LED 색이 보이게 하는 시간(초)
        # [수정 2026-12-16] 작업 지시 63: LCD 는 재생이 끝날 때까지 따로 미룸
        self.hold_sec = self.declare_parameter('hold_sec', 3.0).value
        self.hold_until = 0.0
        self.waiting = None  # 유지 시간이 끝나면 보일 마지막 안내
        self.calls = {}  # 서비스 이름 -> 답을 기다리는 호출
        self.warned = set()  # 서버 없음 경고를 낸 서비스
        self.led = None
        self.screen = lcd_screen.LcdScreen(self, Path(
            get_package_share_directory('frybot_voice')) / 'lcd',
            expressions.TIMED_STILLS)
        if SetLed is None:
            self.get_logger().warning(
                'pinky_interfaces 없음: LED 를 바꾸지 않음')
        else:
            self.led = self.create_client(SetLed, 'set_led')
        self.create_subscription(String, '/voice_event', self.on_event, 10)
        self.create_timer(0.2, self.on_timer)

    def on_event(self, msg: String) -> None:
        """자기 로봇의 안내면 보이거나, 유지 시간이 끝날 때까지 미룬다."""
        item = expressions.parse(msg.data)
        if (item is None or item.robot_id != self.robot_id
                or item.event not in expressions.EXPRESSIONS):
            return
        # 오류는 바로 보이고, 나머지는 마지막 것만 남김
        error = item.event == 'error_stop'
        clip, still, _ = expressions.EXPRESSIONS[item.event]
        self.screen.show(clip, still, now=error)
        if error or time.monotonic() >= self.hold_until:
            self.show(item.event)
        else:
            self.waiting = item.event

    def on_timer(self) -> None:
        """미뤄 둔 안내를 유지 시간이 끝나면 보인다."""
        if self.waiting and time.monotonic() >= self.hold_until:
            self.show(self.waiting)

    def show(self, event: str) -> None:
        """안내 하나의 LED 색을 요청한다."""
        self.waiting = None
        self.hold_until = time.monotonic() + self.hold_sec
        color = expressions.EXPRESSIONS[event][2]
        if self.led is not None and color:
            r, g, b = color
            self._call('set_led', self.led,
                       SetLed.Request(command='fill', r=r, g=g, b=b))

    def _call(self, name, client, request) -> None:
        """서버가 있을 때만 비동기로 부른다. 앞 호출의 답이 없으면 버린다."""
        old = self.calls.pop(name, None)
        if old is not None and not old.done():
            client.remove_pending_request(old)
            self.get_logger().warning(f'{name} 응답 없음')
        if not client.service_is_ready():
            if name not in self.warned:
                self.warned.add(name)
                self.get_logger().warning(f'{name} 서버 없음: 건너뜀')
            return
        self.warned.discard(name)
        future = client.call_async(request)
        self.calls[name] = future
        future.add_done_callback(lambda f: self._done(name, f))

    def _done(self, name, future) -> None:
        if future.cancelled():
            return
        if future.exception() is not None:
            self.get_logger().warning(f'{name} 실패: {future.exception()}')
        elif not getattr(future.result(), 'success', True):
            self.get_logger().warning(
                f'{name} 실패: {future.result().message}')


def main():
    """노드를 돌린다(Ctrl-C·런치 종료로 끝남)."""
    rclpy.init()
    node = RobotExpression()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.screen.close()
        node.destroy_node()
        rclpy.try_shutdown()
