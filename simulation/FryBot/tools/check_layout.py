"""시연 맵에서 측정한 주요 치수 (mm). Map 내보내기 후 실행."""
from pathlib import Path
import numpy as np
import json
base=Path(__file__).resolve().parents[1]
def points(color):
    tris=np.fromfile(base/'Map'/'meshes'/(color+'.stl'),dtype='3f4,(3,3)f4,u2',offset=84)
    return tris['f1'].reshape(-1,3)*1000
def check(name,value,expected):
    print(f'{name} {value:.2f} mm')
    if abs(value-expected)>.05:
        raise ValueError(name)
controller=points('92250B')
surface=points('342929')
check('제어 상자 바닥과 받침 상단 높이 차', controller[:,2].min()-surface[:,2].max(),0)
body=points('EDEDED')
body=body[(body[:,0]<300)&(body[:,1]>680)&(body[:,2]<32)]
check('웍 로봇 고정대 X 폭',np.ptp(body[:,0]),110)
check('웍 로봇 고정대 Y 폭',np.ptp(body[:,1]),150)
wall=points('F2F2ED')
tray=points('637A8F')
check('충전 위치 트레이와 뒷벽 간격',np.unique(wall[:,0])[-2]-tray[:,0].max(),31)
scene=json.loads((base/'FryBotDemo/Assets/StreamingAssets/FryBot/scene.json').read_text())
x,_,z=scene['store']['nodes']['D1_STOP']
counter=points('CCCCD1')
floor=points('DBCCB2')
assert len(np.unique(counter[:,1]))==2 and len(np.unique(floor[:,0]))==2
check('직선 칸막이와 매장 바닥 경계 차',counter[:,0].max()-floor[:,0].min(),0)
check('정차 중심과 칸막이 간격',z*1000-counter[:,0].max(),147.9)
home=scene['store']['nodes']['H1'][2]*1000
check('정차 시 트레이 끝과 칸막이 간격',z*1000-(tray[:,0].max()-home)-counter[:,0].max(),10.9)
rack=points('F7F7F2')
upper=rack[rack[:,2]>70]
segments=np.sort(upper[:,0])
edges=np.split(segments,np.flatnonzero(np.diff(segments)>10)+1)
assert len(edges)==8
dishes=[np.concatenate(edges[i:i+2]) for i in range(0,8,2)]
assert len(dishes)==4, len(dishes)
centers=np.array([(p.min()+p.max())/2 for p in dishes])
check('1번 접시 중심과 원래 집기 위치 차',centers[-1]-281.7,0)
for idx,spacing in enumerate(np.diff(centers)[::-1]):
    check(f'{idx+1}번과 {idx+2}번 접시 간격',spacing,54)
