"""Local read-only ROS and seat observation endpoint."""
import json
import os
import time
import threading
import uuid
from http.client import HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.request import urlopen

import rclpy
from rclpy.qos import qos_profile_sensor_data
from frybot_interfaces.msg import RobotStatus, ArmStatus
from frybot_ai.occupancy_lab_sender import fetch_monitor, frames_from_monitor

reports = {}
lock = threading.Lock()


def receive(msg):
    robot = isinstance(msg, RobotStatus)
    key = ('robot', msg.robot_id) if robot else ('arm', msg.arm_id)
    with lock:
        reports[key] = (time.monotonic(), msg.state, msg.error)


def status():
    try:
        nonce = uuid.uuid4().hex
        report = fetch_monitor('http://127.0.0.1:5174', nonce, timeout=.45)
        tables, lab = frames_from_monitor(report, time.time(), nonce=nonce)
    except (OSError, HTTPException, ValueError, TypeError, AttributeError):
        tables, lab = [], 'OFFLINE'
    try:
        with urlopen('http://127.0.0.1:8180/api/state', timeout=.35) as response:
            state = json.load(response)
        control = state['rest']['run_id'].startswith('hardware73_') and not state.get('world')
    except (OSError, HTTPException, ValueError, TypeError, KeyError, AttributeError):
        control = False
    with lock:
        now = time.monotonic()
        devices = [dict(kind=k, name=n, state=s, error=e, age=round(now-t, 1))
                   for (k, n), (t, s, e) in sorted(reports.items()) if now-t < 3]
    return dict(devices=devices, cameras=sorted(p.name for p in
                Path('/dev/v4l/by-id').glob('*-index0') if (Path('/sys/class/video4linux') / p.resolve().name).exists()),
                lab=lab, tables=tables, control=control)


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != '/status' or self.headers.get('Host') != '127.0.0.1:8181':
            return self.send_error(404)
        body = json.dumps(status()).encode()
        self.send_response(200)
        if self.headers.get('Origin') in ('http://127.0.0.1:5173', 'http://localhost:5173'):
            self.send_header('Access-Control-Allow-Origin', self.headers['Origin'])
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    assert os.environ['ROS_DOMAIN_ID'] == '73'
    rclpy.init()
    node = rclpy.create_node('hardware_observer')
    for topic, cls in [('robot_status', RobotStatus), ('arm_status', ArmStatus)]:
        node.create_subscription(cls, '/fleet/' + topic, receive, qos_profile_sensor_data)
    server = ThreadingHTTPServer(('127.0.0.1', 8181), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    rclpy.spin(node)
