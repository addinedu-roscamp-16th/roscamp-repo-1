# ROS <-> FryBot API bridge.
# /voice_command (std_msgs/String, JSON from stt) -> POST {api}/voice/command -> /voice_event (reply sentence)
import http.client
import json
import urllib.error
import urllib.request

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

REPLIES = {  # API result -> what the robot says
    'order_ok': '주문이 접수되었습니다. 잠시만 기다려 주세요.',
    409: '먼저 자리 안내를 받아 주세요.',
    422: '죄송해요, 지금 판매하지 않는 메뉴입니다.',
    'error': '잠시 문제가 생겼어요. 직원을 불러 드릴게요.',
}


# [수정 2026-12-15] 작업 지시 59(R09-13): JSON 이 아닌 응답 처리
def _json_object(raw: bytes) -> dict:
    """응답 본문을 dict 로 읽는다. JSON 객체가 아니면 detail 에 담는다."""
    try:
        body = json.loads(raw or b'{}')
    except ValueError:
        body = raw.decode(errors='replace')[:200]
    return body if isinstance(body, dict) else {'detail': body}


class ServerBridge(Node):
    def __init__(self):
        super().__init__('server_bridge')
        self.api = self.declare_parameter('api_url', 'http://localhost:8000').value
        self.table_id = self.declare_parameter('table_id', 1).value  # where this mic / screen is
        self.say = self.create_publisher(String, 'voice_event', 10)
        self.result = self.create_publisher(String, 'server_result', 10)
        self.create_subscription(String, 'voice_command', self.on_command, 10)
        self.get_logger().info(f'API {self.api}, table {self.table_id}')

    def post(self, path, body):
        req = urllib.request.Request(self.api + path, data=json.dumps(body).encode(),
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=2) as r:
                return r.status, _json_object(r.read())
        except urllib.error.HTTPError as e:
            return e.code, _json_object(e.read())
        # [수정 2026-12-15] 작업 지시 59(R09-13): except Exception 을 좁힘
        except (OSError, http.client.HTTPException) as e:  # 꺼짐, 시간 초과
            return None, {'detail': str(e)}

    def on_command(self, msg):
        # [수정 2026-12-15] 작업 지시 59(R09-13): JSON 객체가 아닌 입력은
        # 경고만(전에는 콜백 예외로 노드가 죽음)
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            cmd = None
        if not isinstance(cmd, dict):
            self.get_logger().warning(f'bad voice_command: {msg.data[:200]}')
            return
        cmd.setdefault('table_id', self.table_id)
        status, body = self.post('/voice/command', cmd)
        self.get_logger().info(f'{cmd.get("intent")} -> {status} {body}')
        self.result.publish(String(data=json.dumps({'status': status, **body}, ensure_ascii=False)))
        if status == 200 and body.get('order_id'):
            text = REPLIES['order_ok']
        elif status in REPLIES:
            text = REPLIES[status]
        elif status is None or status >= 500:
            text = REPLIES['error']
        else:
            return  # non-order intents: other nodes (workflow) decide what to say
        self.say.publish(String(data=text))


def main():
    rclpy.init()
    node = ServerBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
