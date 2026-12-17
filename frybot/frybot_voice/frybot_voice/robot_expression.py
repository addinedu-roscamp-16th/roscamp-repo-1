"""로봇 한 대의 LCD 표정과 LED 를 안내에 맞춰 바꾸는 노드.

[수정 2026-12-15] 작업 지시 59: 신규. 로봇에서 네임스페이스 /<robot_id> 로
띄운다. /voice_event 중 자기 로봇의 것만 받아 LCD 를 바꾸고 set_led
(pinky_led)를 부른다. 서버가 없거나 답이 없으면 경고만 남기고 기다리지
않는다(주행과 무관한 별도 프로세스).

[수정 2026-12-16] 작업 지시 63: set_emotion(emotion_server) 호출 대신 LCD 를
직접 그림(lcd_screen). LCD 를 쓰는 다른 프로그램과 함께 띄우지 않는다.

[수정 2026-12-17] 작업 지시 68, T-130: 관제 생존 신호(/fms/heartbeat)가
끊기면 LCD 를 끈다. LED 는 그대로 둔다.
"""
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from frybot_interfaces.msg import FleetHeartbeat
import rclpy
from rclpy.callback_groups import CallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from frybot_voice import expressions
from frybot_voice import lcd_screen

try:
    from pinky_interfaces.srv import SetLed
except ImportError:  # pinky_interfaces 가 없는 PC
    SetLed = None


# [수정 2026-12-17] 작업 지시 68, T-130: 5 Hz 생존 신호마다 실행기가 깨면
# 대기 CPU 가 두 배가 됨(PC 0.8 -> 1.8 %). 이미 도는 0.2초 타이머에서 읽음
class _PolledGroup(CallbackGroup):
    """실행기가 기다리지 않는 묶음. 메시지는 타이머가 직접 꺼낸다."""

    def can_execute(self, entity) -> bool:
        """실행기의 대기 목록에 넣지 않게 한다."""
        return False

    def beginning_execution(self, entity) -> bool:
        """실행기가 부르지 못하게 한다."""
        return False

    def ending_execution(self, entity) -> None:
        """할 일 없음."""


class RobotExpression(Node):
    """자기 로봇의 안내를 표정·LED 로 보여 준다."""

    def __init__(self, **kwargs):
        """파라미터를 읽고 구독·클라이언트를 만든다."""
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
        # [수정 2026-12-17] 작업 지시 68, T-130: 생존 신호가 이 시간(초) 넘게
        # 끊기면 LCD 를 끔. 0 이하면 감시하지 않음. frybot_mobile 의 FmsWatch
        # 는 음성 패키지가 주행 패키지에 기대게 되어 쓰지 않고 작게 새로 씀
        self.fms_timeout = self.declare_parameter('fms_timeout', 3.0).value
        self.heard = False  # 생존 신호를 한 번이라도 받았는지
        self.alive_at = None  # 마지막 관제 신호 시각. None 이면 볼 것 없음
        self.lost = False  # 끊김 로그를 이미 남겼는지
        self.beats = None
        if self.fms_timeout > 0:
            self.beats = self.create_subscription(
                FleetHeartbeat, '/fms/heartbeat', self.on_heartbeat, 1,
                callback_group=_PolledGroup())
        self.create_timer(0.2, self.on_timer)

    def on_event(self, msg: String) -> None:
        """자기 로봇의 안내면 보이거나, 유지 시간이 끝날 때까지 미룬다."""
        item = expressions.parse(msg.data)
        if (item is None or item.robot_id != self.robot_id
                or item.event not in expressions.EXPRESSIONS):
            return
        # [수정 2026-12-17] 작업 지시 68, T-130: 안내도 관제가 보낸 신호로 봄.
        # 다시 이어질 때 생존 신호보다 먼저 온 안내도 보이고, 생존 신호가
        # 끝내 안 오면 그 화면도 시간이 지나 꺼짐
        if self.heard:
            self.alive_at = time.monotonic()
        # 오류는 바로 보이고, 나머지는 마지막 것만 남김
        error = item.event == 'error_stop'
        clip, still, _ = expressions.EXPRESSIONS[item.event]
        self.screen.show(clip, still, now=error)
        if error or time.monotonic() >= self.hold_until:
            self.show(item.event)
        else:
            self.waiting = item.event

    # [수정 2026-12-17] 작업 지시 68, T-130: 신규
    def on_heartbeat(self, _msg: FleetHeartbeat) -> None:
        """관제 생존 신호를 받은 시각을 남긴다."""
        self.heard, self.lost = True, False
        self.alive_at = time.monotonic()

    def _check_fms(self) -> None:
        """관제가 끊겼으면 재생 중이거나 미뤄 둔 화면까지 버리고 끈다."""
        if self.beats is not None:
            with self.beats.handle:
                got = self.beats.handle.take_message(FleetHeartbeat, False)
            if got is not None:
                self.on_heartbeat(got[0])
        if (self.fms_timeout <= 0 or self.alive_at is None
                or time.monotonic() - self.alive_at <= self.fms_timeout):
            return
        self.alive_at = None
        self.screen.show(None, None, now=True)
        if not self.lost:
            self.lost = True
            self.get_logger().warning(
                f'관제 생존 신호가 {self.fms_timeout:g}초 넘게 끊김: LCD 를 끔')

    def on_timer(self) -> None:
        """관제 끊김을 보고, 미뤄 둔 안내를 유지 시간이 끝나면 보인다."""
        self._check_fms()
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
