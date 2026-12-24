#!/bin/bash
set -e
source "$HOME/FryBot/ros-docker/host-env.bash" 73
python3 -B - "$@" <<'PY'
import time,json,urllib.request,subprocess,sys,math,rclpy
from sensor_msgs.msg import JointState
from frybot_interfaces.msg import RobotStatus,ArmStatus
from rclpy.qos import qos_profile_sensor_data as qos
rclpy.init(args=[])
n=rclpy.create_node('pc_b_motion_watch',enable_rosout=False,start_parameter_services=False)
clock=time.monotonic
status={}; data={}; changed={}
def sample(k,v):
 t=clock()
 if not v or not all(map(math.isfinite,v)):return
 if k in data and t-data[k][0]<3:
  a=data[k][1]
  if len(a)==len(v) and math.dist(v,a)>(.01 if len(v)==2 else .025):changed[k]=t
  elif t-data[k][2]<1:
   data[k]=(t,a,data[k][2]);return
 data[k]=(t,v,t)
def arm(m):status[m.arm_id]=(clock(),m.state,m.error,m.job)
def robot(m):
 status[m.robot_id]=(clock(),m.state,m.error,m.task_id)
 sample(m.robot_id,(m.x,m.y))
def joints(k):
 def cb(m):sample(k,tuple(m.position))
 return cb
arms=['cook_arm_a','cook_arm_b']
for k in arms:n.create_subscription(JointState,'/'+k+'/joint_states',joints(k),qos)
for cls,topic,cb in [(ArmStatus,'arm',arm),(RobotStatus,'robot',robot)]:n.create_subscription(cls,'/fleet/'+topic+'_status',cb,qos)
def get(path):
 try:return json.load(urllib.request.urlopen('http://127.0.0.1:'+path,timeout=.5))
 except Exception:return {}
try:
 while True:
  end=clock()+(6 if '--once' in sys.argv else 2)
  while clock()<end:rclpy.spin_once(n,timeout_sec=.1)
  obs=get('8181/status')
  try:
   port=subprocess.check_output(['docker','exec','frybot-api','python','-c',"import os,urllib.parse;print(urllib.parse.urlsplit(os.getenv('FRYBOT_ROS_WEB_URL','')).port)"],timeout=2,text=True).strip()
  except Exception:port='?'
  print(('' if '--once' in sys.argv else '\033[2J\033[H')+time.strftime('%F %T'),'ROS 73 | 읽기 전용 | Ctrl+C 종료')
  print('주문 포트',port,'시뮬레이션' if port=='8080' and get('8080/api/state').get('world') else '대상 검증 필요','| 실물 관제',obs.get('control','미확인'),'| FMS 발행자',n.count_publishers('/fms/heartbeat'))
  print('관측기 수신',[(x['name'],x['state']) for x in obs.get('devices',[])])
  # [수정 2026-12-24] pinky1 사용 불가(사용자 지시): 늘 보이는 목록에서 뺌
  for k in sorted(set(arms+['pinky2','pinky3'])|set(status)):
   t,s,e,j=status.get(k,(-100,'','',''))
   live=clock()-t<3
   fresh=k in data and clock()-data[k][0]<3
   print(k, (s+' '+e+' '+j) if live else '상태 미수신', '관절' if k in arms else '위치', ('최근 3초 변화 감지' if clock()-changed.get(k,-100)<3 else '변화 미확인') if fresh else '미수신')
  print('센서값 변화만 표시합니다. 실제 동작은 영상과 대조하세요.',flush=True)
  if '--once' in sys.argv:break
except KeyboardInterrupt:pass
finally:
 n.destroy_node()
 rclpy.try_shutdown()
PY
