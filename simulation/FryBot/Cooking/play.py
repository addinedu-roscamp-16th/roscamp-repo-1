"""RViz2 cooking playback. Only visualization topics are published."""
import argparse
import os
from pathlib import Path
import select

import subprocess
import sys
import tempfile
import termios
import time
import tty
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster

HERE = Path(__file__).resolve().parent
FPS = 30

def finger_meshes(source, gaps, temp):
    # Reproduce the Unity Jaws vertex deformation in ROS coordinates.
    dtype = np.dtype([('n','<f4',3),('p','<f4',(3,3)),('attr','<u2')])
    original = np.fromfile(source, dtype=dtype, offset=84)
    result = {}
    x = original['p'][:,:,0]
    a = np.clip((original['p'][:,:,2]-.048)/.026,0,1)
    offset = np.sign(x)*.5*a*a*(3-2*a)
    for gap in np.unique(gaps):
        if abs(gap-.015)<1e-7:
            result[gap] = source.as_uri()
            continue
        dst = temp / f'grip_{gap:.8f}.stl'
        if not dst.exists():
            out = original.copy()
            out['p'][:,:,0] += (gap-.015)*offset
            v = out['p']
            normal = np.cross(v[:,1]-v[:,0],v[:,2]-v[:,0])
            out['n'] = normal/np.maximum(1e-18,np.linalg.norm(normal,axis=1)[:,None])
            with dst.open('wb') as f:
                f.write(bytes(80)+len(out).to_bytes(4,'little'))
                out.tofile(f)
        result[gap] = dst.as_uri()
    return result

def marker(i, name, path, color):
    m = Marker()
    m.header.frame_id = 'world'
    m.ns, m.id = name, i
    m.type, m.action = Marker.MESH_RESOURCE, Marker.ADD
    m.mesh_resource = path.as_uri()
    m.pose.orientation.w = 1.
    m.scale.x = m.scale.y = m.scale.z = 1.
    m.color.r,m.color.g,m.color.b = [v/255. for v in bytes.fromhex(color)]
    m.color.a = 1.
    return m

def main():
    cli=argparse.ArgumentParser(description='FryBot 조리 장면을 RViz2에서 재생합니다.')
    cli.add_argument('--start',type=float,default=0,help='시작 위치(시연 초)')
    cli.add_argument('--speed',type=float,choices=[.5,1.,1.5,2.],default=1.)
    cli.add_argument('--paused',action='store_true')
    cli.add_argument('--once',action='store_true',help='마지막 장면에서 정지')
    cli.add_argument('--no-gui',action='store_true',help='이미 열려 있는 RViz에 표시')
    opt=cli.parse_args()
    parts=[line.split('\t') for line in (HERE/'parts.tsv').read_text().splitlines()]
    rows=np.fromfile(HERE/'poses.bin','<f4').reshape(-1,7*len(parts)+2)
    poses=rows[:,:-2].reshape(len(rows),len(parts),7)
    assert np.isfinite(rows).all() and np.max(abs(np.linalg.norm(poses[:,:,3:],axis=2)-1))<1e-4
    with tempfile.TemporaryDirectory(prefix='frybot_rviz_') as folder:
        scene=MarkerArray()
        for i,f in enumerate(sorted((HERE/'static').glob('*.stl'))):
            scene.markers.append(marker(i,'environment',f,f.stem))
        moving=MarkerArray()
        fingers={}
        for i,(name,file,color) in enumerate(parts):
            mesh=HERE/'parts'/file
            moving.markers.append(marker(i,name,mesh,color))
            if name.endswith('_gripper'):
                col={'robot1_gripper':-2,'robot3_gripper':-1}[name]
                fingers[i]=(col,finger_meshes(mesh,rows[:,col],Path(folder)))
        rclpy.init(args=[])
        node=rclpy.create_node('frybot_rviz_cooking')
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        env=node.create_publisher(MarkerArray,'/frybot_demo/kitchen',qos)
        arm=node.create_publisher(MarkerArray,'/frybot_demo/cooking',qos)
        fixed=StaticTransformBroadcaster(node)
        tf=TransformStamped()
        tf.header.frame_id='world'
        tf.child_frame_id='frybot_demo_origin'
        tf.header.stamp=node.get_clock().now().to_msg()
        tf.transform.rotation.w=1.
        fixed.sendTransform(tf)
        env.publish(scene)
        def display(frame):
            for i,(m,pose) in enumerate(zip(moving.markers,poses[frame])):
                p,q=m.pose.position,m.pose.orientation
                p.x,p.y,p.z,q.x,q.y,q.z,q.w=map(float,pose)
                if i in fingers:
                    col,paths=fingers[i]
                    m.mesh_resource=paths[rows[frame,col]]
            arm.publish(moving)
        loc=max(0.,min(opt.start*FPS,len(rows)-1))
        speed,paused=opt.speed,opt.paused
        display(int(loc))
        child=None
        old=None
        try:
            if not opt.no_gui:
                child=subprocess.Popen(['rviz2','-d',str(HERE/'cook.rviz')])
            print(f'FryBot  |  {len(rows)} frames  |  {len(rows)/FPS:.1f} s  |  30 fps',flush=True)
            print('터미널에서 Space 재생/정지, R 처음, A/D ±5초, 1~5 장면, Q 종료',flush=True)
            if sys.stdin.isatty():
                old=termios.tcgetattr(0)
                tty.setcbreak(0)
            last=-1
            ready=None
            restart=None
            prev=time.monotonic()
            while rclpy.ok() and (child is None or child.poll() is None):
                rclpy.spin_once(node,timeout_sec=0.004)
                now=time.monotonic()
                dt,prev=now-prev,now
                if ready is None and arm.get_subscription_count() and env.get_subscription_count():
                    ready=now+3
                if old and select.select([sys.stdin],[],[],0)[0]:
                    key=os.read(0,1).lower()
                    if key==b'q': break
                    restart=None
                    if key==b' ': paused=not paused
                    if key==b'r': loc=0
                    if key in (b'a',b'd'): loc+=(-5 if key==b'a' else 5)*FPS
                    if key in (b'1',b'2',b'3',b'4',b'5'):
                        loc=[0,17,27,51,66][int(key)-1]*FPS
                    loc=max(0.,min(loc,len(rows)-1))
                if not paused and ready is not None and now>=ready:
                    if restart is not None:
                        if now < restart: continue
                        loc=0
                        restart=None
                    loc+=speed*dt*FPS
                    if loc>=len(rows):
                        loc=len(rows)-1
                        if opt.once: paused=True
                        else: restart=now+3
                index=int(loc)
                if index != last:
                    display(index)
                    last=index
            if child and child.poll() not in (None,0):
                raise SystemExit(child.returncode)
        except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
            pass
        finally:
            if old: termios.tcsetattr(0,termios.TCSADRAIN,old)
            if child and child.poll() is None:
                child.terminate()
                try: child.wait(timeout=5)
                except subprocess.TimeoutExpired: child.kill(); child.wait()
            node.destroy_node()
            rclpy.try_shutdown()

if __name__=='__main__':
    main()
