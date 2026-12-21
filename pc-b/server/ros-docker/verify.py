"""Check HTTP paths and ROS subscriber discovery without publishing messages."""
import json,os,subprocess,sys,urllib.request,time
import rclpy
from rclpy.qos import qos_profile_sensor_data

def get(address):
    with urllib.request.urlopen('http://'+address,timeout=6) as response:
        return json.load(response)

if len(sys.argv)==1:
    s=get('127.0.0.1:8080/api/state')
    rid=s['rest']['run_id']
    print('ROS session',rid)
    for addr in ['127.0.0.1:8000','127.0.0.1:5173']:
        o=get(addr+'/api/admin/overview')
        print(addr,o.get('run_id'),o['ros_connected'],len(o['robots']),len(o['tables']))
        assert o['ros_connected'] and len(o['robots'])==5 and len(o['tables'])==6
        if 'run_id' in o: assert o['run_id']==rid
    print('observer',get('127.0.0.1:8181/status'))
    for domain in (73,74):
        subprocess.run([sys.executable,__file__,str(domain)],check=True)
else:
    domain=int(sys.argv[1])
    if domain==74:
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']=os.path.abspath('loopback.xml')
        os.environ['ROS_STATIC_PEERS']='127.0.0.1'
    context=rclpy.context.Context()
    context.init(domain_id=domain)
    n=rclpy.create_node('frybot_deployment_check',context=context)
    try:
        from std_msgs.msg import String
        seen=[]
        n.create_subscription(String,'/fms/state',lambda msg:seen.append(len(msg.data)),qos_profile_sensor_data)
        executor=rclpy.executors.SingleThreadedExecutor(context=context)
        end=time.monotonic()+5
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.15,executor=executor)
            if len(seen)>2:break
        names=set(n.get_node_names())
        print(domain,sorted(names),len(seen),'FMS frames')
        if domain==73:
            assert 'hardware_observer' in names and not seen
            for name in ['robot_status','arm_status']:
                assert any(sub.node_name=='hardware_observer' for sub in n.get_subscriptions_info_by_topic('/fleet/'+name))
        else: assert 'hardware_observer' not in names and seen
    finally:
        n.destroy_node()
        context.shutdown()
