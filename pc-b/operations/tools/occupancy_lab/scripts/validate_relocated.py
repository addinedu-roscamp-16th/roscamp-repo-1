"""Replay paired side, top JPEGs and the robot patch from input.npz in that order."""
from table_pose_server import *
from unittest.mock import patch
import sys
cv2.setNumThreads(1)
side=cv2.imread(sys.argv[1])
top=cv2.imread(sys.argv[2])
robot=np.load(sys.argv[3])['robot']
for k,(x,y) in {'2-2':(231,32),'3-1':(180,184),'4-2':(466,206)}.items():
 for dx in (-6,0,6):
  camera=Camera()
  seen=top.copy()
  seen[y-17:y+18,x-20+dx:x+21+dx]=robot
  with patch('table_pose_server.preview',side_effect=lambda name,link:(b'',side if name=='C920' else seen)):
   for i in range(14):
    with patch('table_pose_server.time.monotonic',return_value=50+i):
     camera.scene.snapshot=None
     r=json.loads(camera.sample()[1])
   print(json.dumps(dict(target=k,dx=dx,states=r['objects'],blocked=r['blocked'],side=r['side_verified'])))
  camera.reader.shutdown()
