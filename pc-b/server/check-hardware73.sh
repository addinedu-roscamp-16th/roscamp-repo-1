#!/bin/bash
set -e
source "$HOME/FryBot/ros-docker/host-env.bash" 73
python3 - <<'PY'
import json, time, urllib.request
import rclpy
from rclpy.qos import qos_profile_sensor_data
from frybot_interfaces.msg import ArmStatus, RobotStatus
rclpy.init()
node = rclpy.create_node('frybot_status_check', enable_rosout=False, start_parameter_services=False)
seen = {}
def receive(msg, info):
    kind, name = ('arm', msg.arm_id) if isinstance(msg, ArmStatus) else ('robot', msg.robot_id)
    gid = bytes(info.get('publisher_gid') or []).hex() if isinstance(info, dict) else ''
    key = kind, name, gid
    seen[key] = (seen.get(key, (0,))[0]+1, msg.state, msg.error, time.monotonic())
topics = [('/fleet/arm_status', ArmStatus), ('/fleet/robot_status', RobotStatus)]
for topic, cls in topics:
    node.create_subscription(cls, topic, receive, qos_profile_sensor_data)
print('ROS_DOMAIN_ID=73 | 8초간 상태 수신 중', flush=True)
end = time.monotonic()+8
while time.monotonic()<end:
    rclpy.spin_once(node, timeout_sec=.15)
for topic, _ in topics:
    pubs = node.get_publishers_info_by_topic(topic)
    print(topic, 'publishers:', len(pubs))
    for pub in pubs:
        print(pub.node_namespace.rstrip('/')+'/'+pub.node_name, bytes(pub.endpoint_gid).hex())
for (kind,name,gid),(n,state,error,ts) in seen.items():
    print(kind,name,gid,'received:',n,'state:',state,'error:',error or '-', 'age:',round(time.monotonic()-ts,2))
if not seen:
    print('ROS 상태 메시지 미수신')
node.destroy_node()
rclpy.shutdown()
try:
    with urllib.request.urlopen('http://127.0.0.1:8181/status', timeout=4) as response:
        status=json.load(response)
    print('8181 ROS:', status.get('ros', '진단 정보 없음'))
    print('8181 devices:',status['devices'],'control:',status['control'])
    active = {(kind,name) for (kind,name,_),(_,_,_,ts) in seen.items() if time.monotonic()-ts < 3}
    devices = {(d['kind'],d['name']) for d in status['devices']}
    print('PC와 Docker 동시 수신:', sorted(active & devices))
    if active - devices:
        print('PC 수신, Docker 미확인:', sorted(active - devices))
        raise SystemExit(2)
    if not active:
        raise SystemExit('관제 PC의 활성 메시지가 없어 대조할 수 없습니다.')
except (OSError, ValueError, KeyError) as e:
    raise SystemExit(f'8181 조회 실패: {e}')
PY
