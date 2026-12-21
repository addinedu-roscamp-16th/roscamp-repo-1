"""Read-only domain 73 view. No robot command clients, HTTP writes or SIM fallback."""
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String

TOPICS = {'rest': ('/frybot/state', 'central_control'), 'fms': ('/fms/state', 'task_manager')}
lock = threading.Lock()
snapshot = (0, {})
page = Path(__file__).with_name('index.html').read_bytes()


def snapshot_for(samples, valid_until, now):
    if now >= valid_until:
        return {}
    if any(k not in samples or now - samples[k][0] >= 3 for k in TOPICS):
        return {}
    rest, fms = (samples[k][1] for k in ('rest', 'fms'))
    if not rest.get('run_id') or not isinstance(fms.get('robots'), list):
        return {}
    return dict(domain=73, scenario='real', read_only=True, world=None,
                rest=rest, fms=fms)


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.headers.get('Host') not in ('127.0.0.1:8180', 'localhost:8180'):
            return self.send_error(403)
        status = 200
        if self.path in ('/', '/admin', '/admin/'):
            content, mime = page, 'text/html; charset=utf-8'
        elif self.path == '/api/state':
            with lock:
                expires, state = snapshot
            if not state or time.monotonic() >= expires:
                status, state = 503, {'error': 'No fresh, verified domain 73 state'}
            content, mime = json.dumps(state).encode(), 'application/json'
        else:
            return self.send_error(404)
        self.send_response(status)
        self.send_header('Content-Type', mime)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(content)))
        self.send_header('Content-Security-Policy', "default-src 'self'; frame-ancestors 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'")
        self.end_headers()
        self.wfile.write(content)

    def log_message(self, *args):
        pass


def main():
    global snapshot
    if os.getenv('ROS_DOMAIN_ID') != '73':
        raise RuntimeError('Requires ROS domain 73')
    rclpy.init()
    node = rclpy.create_node('pc_b_real_view', enable_rosout=False, start_parameter_services=False)
    samples = {}
    def receive(key, msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                samples[key] = time.monotonic(), value
        except ValueError:
            samples.pop(key, None)
    for key, (topic, _) in TOPICS.items():
        node.create_subscription(String, topic, lambda msg, k=key: receive(k, msg), 10)
    client = node.create_client(GetParameters, '/central_control/get_parameters')
    server = ThreadingHTTPServer(('127.0.0.1', 8180), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    valid_until = next_probe = 0
    prev = pending = None
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.1)
        now = time.monotonic()
        if now >= next_probe:
            ids = []
            for topic, name in TOPICS.values():
                pubs = node.get_publishers_info_by_topic(topic)
                if len(pubs) != 1 or pubs[0].node_name != name:
                    break
                ids.append(bytes(pubs[0].endpoint_gid))
            trusted = (len(ids) == 2 and not node.count_publishers('/sim/world_state')
                       and node.get_node_names().count('central_control') == 1)
            if not trusted or ids != prev:
                valid_until = 0
                samples.clear()
                prev = ids
            if pending is not None and not pending.done():
                client.remove_pending_request(pending)
            pending = None
            if trusted and client.service_is_ready():
                pending = client.call_async(GetParameters.Request(names=['scenario','use_sim_time']))
            next_probe = now + 2
        if pending is not None and pending.done():
            values = pending.result().values
            valid_until = now + 5 if (len(values)==2 and values[0].string_value=='real'
                                      and values[1].type==1 and not values[1].bool_value) else 0
            pending = None
        state = snapshot_for(samples, valid_until, now)
        with lock:
            snapshot = (min(valid_until, *(t+3 for t,_ in samples.values())) if state else 0, state)


if __name__ == '__main__':
    main()
