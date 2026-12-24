#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/FryBot/ros_ws/install/local_setup.bash"
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/FryBot/ros-docker/udp.xml"
export ROS_LOG_DIR="$(mktemp -d)"
/usr/bin/python3 - <<'PY'
import datetime, json, os, time, pathlib, socket
import rclpy
from rclpy.qos import qos_profile_sensor_data
from frybot_interfaces.msg import RobotStatus
topic='/fleet/robot_status'
rclpy.init()
node=rclpy.create_node('amr77_check_'+str(os.getpid()),enable_rosout=False,start_parameter_services=False)
rows={}
def receive(msg):
    now=time.monotonic()
    row=rows.setdefault(msg.robot_id,dict(count=0,last=now,max_gap_s=0))
    row.update(count=row['count']+1,max_gap_s=max(row['max_gap_s'],round(now-row['last'],3)),last=now)
    for field in 'state x y yaw battery charging node_id task_id error'.split():
        value=getattr(msg,field)
        row[field]=round(value,3) if isinstance(value,float) else value
sub=node.create_subscription(RobotStatus,topic,receive,qos_profile_sensor_data)
try:
    if not any(name!='lo' for _,name in socket.if_nameindex()):
        raise SystemExit('외부 네트워크 인터페이스 없음. 도메인 77 측정 불가')
    print('ROS 77 /fleet/robot_status 10초 수신 중',flush=True)
    end=time.monotonic()+10
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=0.1)
    now=time.monotonic()
    for row in rows.values():
        row['age_s']=round(now-row.pop('last'),3)
    # [수정 2026-12-24] pinky1 사용 불가(사용자 지시): 2·3 만 늘 표시
    for i in range(2,4):
        rows.setdefault('pinky'+str(i),{'count':0})
    pubs=[p.node_namespace.rstrip('/')+'/'+p.node_name for p in node.get_publishers_info_by_topic(topic)]
    dt=datetime.datetime.now().astimezone()
    report=dict(time=dt.isoformat(),domain=77,topic=topic,static_peers=os.getenv('ROS_STATIC_PEERS'),publishers=pubs,robots=rows)
    data=json.dumps(report,ensure_ascii=False,indent=2)
    print(data)
    path=pathlib.Path.home()/'Downloads'/dt.strftime('AMR77_%Y%m%d_%H%M%S_%f.json')
    path.write_text(data+'\n')
    print(path)
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
