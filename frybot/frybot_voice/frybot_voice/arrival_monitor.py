# Watch robot pose (map -> base_link) and publish one announcement per waypoint entry
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class ArrivalMonitor(Node):
    def __init__(self):
        super().__init__('arrival_monitor')
        self.radius = self.declare_parameter('radius', 0.25).value
        names = self.declare_parameter('names', ['']).value
        xs = self.declare_parameter('xs', [0.0]).value
        ys = self.declare_parameter('ys', [0.0]).value
        texts = self.declare_parameter('texts', ['']).value
        if not (len(names) == len(xs) == len(ys) == len(texts)):
            raise ValueError('names, xs, ys, texts must have the same length')
        self.waypoints = list(zip(names, xs, ys, texts))
        self.inside = set()  # waypoints the robot is currently in; avoids repeats
        self.pub = self.create_publisher(String, 'voice_event', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.2, self.check)  # 5 Hz
        self.get_logger().info(f'Watching {len(self.waypoints)} waypoints, radius {self.radius} m')

    def check(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform.translation
        except Exception:
            return  # map frame not ready yet (SLAM or localization not running)
        for name, x, y, text in self.waypoints:
            dist = math.hypot(t.x - x, t.y - y)
            if dist < self.radius and name not in self.inside:
                self.inside.add(name)
                self.pub.publish(String(data=text))
                self.get_logger().info(f'Arrived {name} ({dist:.2f} m): {text}')
            elif dist >= self.radius + 0.05 and name in self.inside:  # 5 cm hysteresis
                self.inside.discard(name)
                self.get_logger().info(f'Left {name}')


def main():
    rclpy.init()
    node = ArrivalMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
