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

import math
from sensor_msgs.msg import JointState
joints, details, channels = {}, {}, {}
def joint_cb(name):
    def cb(msg):
        values=[round(math.degrees(x),2) for x in msg.position]
        if values and all(map(math.isfinite,values)):
            with lock: joints[name]=(time.monotonic(),values)
    return cb
reports = {}
publishers = {}
counts = {'arm': 0, 'robot': 0}
topics = {'robot': '/fleet/robot_status', 'arm': '/fleet/arm_status'}
lock = threading.Lock()


def receive(msg):
    robot = isinstance(msg, RobotStatus)
    key = ('robot', msg.robot_id) if robot else ('arm', msg.arm_id)
    with lock:
        details[key]=dict(task=getattr(msg,'task_id',''),job=getattr(msg,'job',''))
        if robot and all(math.isfinite(getattr(msg,k,0)) for k in ['x','y','battery']):
            details[key].update({k:round(getattr(msg,k,0),2) for k in ['x','y','battery']})
        counts[key[0]] += 1
        reports[key] = (time.monotonic(), msg.state, msg.error)


def refresh_graph(node):
    sizes={k:node.count_publishers('/'+k+'/arm_job/_action/status') for k in ['cook_arm_a','cook_arm_b']}
    sizes['fms']=node.count_publishers('/fms/heartbeat')
    with lock: channels.update(sizes)
    current = {kind: node.count_publishers(topic) for kind, topic in topics.items()}
    with lock:
        publishers.update(current)


def status():
    try:
        nonce = uuid.uuid4().hex
        report = fetch_monitor('http://127.0.0.1:5174', nonce, timeout=.45)
        tables, lab = frames_from_monitor(report, time.time(), nonce=nonce)
    except (OSError, HTTPException, ValueError, TypeError, AttributeError):
        tables, lab = [], 'OFFLINE'
    monitoring = False
    try:
        with urlopen('http://127.0.0.1:8180/api/state', timeout=.35) as response:
            state = json.load(response)
        run = state['rest']['run_id']
        monitoring = bool(run and state.get('domain') == 73 and state.get('scenario') == 'real'
                          and state.get('read_only') is True and not state.get('world')
                          and isinstance(state.get('fms', {}).get('robots'), list))
        control = not state.get('read_only') and run.startswith('hardware73_') and not state.get('world')
    except (OSError, HTTPException, ValueError, TypeError, KeyError, AttributeError):
        control = False
    try:
        with urlopen('http://127.0.0.1:5174/streams', timeout=.3) as response:
            streams = json.load(response)
    except (OSError, HTTPException, ValueError):
        streams = {}
    with lock:
        now = time.monotonic()
        ages = {}
        for kind in topics:
            last = max((r[0] for (k, _), r in reports.items() if k == kind), default=None)
            ages[kind] = round(now - last, 2) if last is not None else None
        ros = dict(domain=73, publishers=publishers.copy(), received=counts.copy(), last_age_s=ages)
        ros.update(channels=channels.copy(),joints={k:dict(deg=v,age=round(now-t,2)) for k,(t,v) in joints.items() if now-t<3})
        devices = [dict(kind=k, name=n, **details.get((k,n),{}), state=s, error=e, age=round(now-t, 1))
                   for (k, n), (t, s, e) in sorted(reports.items()) if now-t < 3]
    return dict(devices=devices, ros=ros, cameras=sorted(p.name for p in
                Path('/dev/v4l/by-id').glob('*-index0') if p.name.startswith(('usb-046d_HD_Pro_Webcam_C920-', 'usb-LKZC_USB_Camera_')) and (Path('/sys/class/video4linux') / p.resolve().name).exists()),
                lab=lab, tables=tables, control=control, monitoring=monitoring or control, streams=streams)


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
    for kind, cls in [('robot', RobotStatus), ('arm', ArmStatus)]:
        node.create_subscription(cls, topics[kind], receive, qos_profile_sensor_data)
    for name in ['cook_arm_a','cook_arm_b']:
        node.create_subscription(JointState,'/'+name+'/joint_states',joint_cb(name),qos_profile_sensor_data)
    node.create_timer(1.0, lambda: refresh_graph(node))
    server = ThreadingHTTPServer(('127.0.0.1', 8181), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    rclpy.spin(node)
