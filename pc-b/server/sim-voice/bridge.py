import time,os,sys,rclpy,fcntl,json
from std_msgs.msg import String
from frybot_interfaces.msg import TaskEvent
test='--test' in sys.argv
assert os.environ['ROS_DOMAIN_ID']==('174' if test else '74')
assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']=='LOCALHOST'
lock=open('/tmp/voice_'+os.environ['ROS_DOMAIN_ID']+'.lock','w')
fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
rclpy.init(args=[])
node=rclpy.create_node('frybot_sim_voice')
voice=VoiceEvents()
pub=node.create_publisher(String,'/voice_event',10)
seen=None
last=0
def send(payload):
 if payload and node.count_publishers('/voice_event')==1:
  pub.publish(String(data=payload))
def task(m):
 send(voice.from_task(m.task_type,m.state,m.robot_id,time.monotonic()))
def logmsg(m):
 send(voice.from_log(json.loads(m.data),time.monotonic()))
def snapshot(m):
 global seen,last
 d=json.loads(m.data)
 last=time.monotonic()
 new=(d.get('run_id'),{v['id'] for v in d['visits']},{o['id'] for o in d['orders']})
 if seen and seen[0]==new[0]:
  if any(v['id'] not in seen[1] and v['state'] in ('ASSIGNED','GUIDING','SEATED','IN_USE') for v in d['visits']):send(encode('welcome'))
  if new[2]-seen[2]:send(encode('order_received'))
 seen=new
def output(m):
 if node.count_publishers('/voice_event')!=1:return
 try:d=json.loads(m.data)
 except ValueError:return
 if isinstance(d,dict) and d.get('speak') is True:print('SAY '+json.dumps(d),flush=True)
for typ,key,fn in [(TaskEvent,'/fms/task_events',task),(String,'/frybot/event_log',logmsg),(String,'/frybot/state',snapshot),(String,'/voice_event',output)]:
 node.create_subscription(typ,key,fn,50)
def heartbeat():
 status={'ready':time.monotonic()-last<4 and node.count_publishers('/fms/task_events')>0 and node.count_publishers('/voice_event')==1,'domain':int(os.environ['ROS_DOMAIN_ID'])}
 print('STATUS '+json.dumps(status),flush=True)
node.create_timer(2.,heartbeat)
if test:
 source=node.create_publisher(TaskEvent,'/fms/task_events',10)
 states=node.create_publisher(String,'/frybot/state',10)
 def spin(t):
  end=time.monotonic()+t
  while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
 spin(.6)
 for orders in [[],[{'id':1}],[{'id':1}]]:
  states.publish(String(data=json.dumps(dict(visits=[],orders=orders,run_id='test'))))
  spin(.1)
 for role,phase,rid in [('GUIDE','AT_START','pinky1'),('GUIDE','AT_START','pinky1'),('COOK','COOKING',''),('COOK','READY',''),('SERVE','SERVING','pinky2'),('SERVE','DELIVERED','pinky2'),('COLLECT','COLLECTED','pinky3'),('MOVE','DONE','pinky3')]:
  source.publish(TaskEvent(task_type=role,state=phase,robot_id=rid))
  spin(.1)
 spin(.5)
else:
 rclpy.spin(node)
node.destroy_node()
rclpy.shutdown()
