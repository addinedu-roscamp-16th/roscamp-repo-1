"""Paired ROI replay for T3-2, with a real AMR silhouette and controlled labels."""
from pathlib import Path
import csv
import sys
import cv2
import numpy as np
from robot_overlap import CENTRES, OcclusionCheck, chair_tile
from seat_objects import SeatObjects, ObjectMonitor, evidence, nearest_delta
from table_pose import Pose
from occlusion_estimate import Continuity

KEY='3-2'


def generate(source,out):
    out.mkdir(parents=True,exist_ok=True)
    with np.load(source,allow_pickle=False) as data:
        top,robot,side_robot=[data[k] for k in ('top','robot','side_robot')]
    refs=SeatObjects().poses[KEY]
    base=np.full((360,640,3),150,np.uint8)
    base[128:272,120:300]=top
    tiles={KEY:chair_tile(base,CENTRES[KEY])}
    poses=[None]*6
    poses[2]=Pose(220,153,44,40,32)
    frames=[]
    rows=[]
    for occupied in (0,1):
        for case,duration in [('pass',2),('stop',20),('partial',10),('full',10)]:
            o=ObjectMonitor()
            gate=OcclusionCheck(tiles)
            continuity=Continuity()
            for phase in ('before','near','after'):
                front=refs[0].copy()
                overhead=base.copy()
                if occupied:
                    front[10:31,11:30]=(58,45,180)
                    overhead[192:202,183:193]=(58,45,180)
                if phase=='near':
                    y={'pass':210,'stop':210,'partial':196,'full':179}[case]
                    overhead[y:y+robot.shape[0],188-robot.shape[1]//2:188-robot.shape[1]//2+robot.shape[1]]=robot
                    width=40 if case=='full' else 21
                    front[:,:width]=side_robot[:,:width]

                raw=evidence(front,refs)
                # Replay registered crops through the same side recovery used by the service.
                def measure(frame,stamp):
                    o.aligned=base
                    o.tiles[KEY]=front
                    o.deltas[KEY]=nearest_delta(front,refs)
                    return {KEY:raw}
                o.measure=measure
                index=len(frames)
                frames.append(np.hstack([cv2.resize(overhead[158:258,138:238],(100,100)),
                                         cv2.resize(front,(100,100))]))
                for i in range(duration if phase=='near' else 14):
                    now=(o.updated or 0)+1
                    nearby,blocked,empty=gate.check(overhead,poses,now)
                    result=o.update(None,now,blocked,empty,gate.fully_hidden)[KEY]
                    gate.remember(overhead,nearby,{KEY:result},now)
                    estimate=continuity.update(now,{KEY:result},gate.fully_hidden).get(KEY,{})
                    rows.append([index,case,phase,i,occupied,raw[0],KEY in blocked,KEY in empty,
                                 result,estimate.get('state',''),estimate.get('age_s','')])
                    if phase=='near' and case=='partial':
                        assert result==('OCCUPIED' if occupied else 'AVAILABLE')
                if phase!='near':
                    assert result==('OCCUPIED' if occupied else 'AVAILABLE')
                else:
                    assert KEY in nearby
                    if case in ('pass','stop'):
                        assert result==('OCCUPIED' if occupied else 'AVAILABLE')
                    if case=='full':
                        assert result=='UNKNOWN'
                    assert result not in (['AVAILABLE'] if occupied else ['OCCUPIED'])
    np.savez_compressed(out/'frames.npz',paired_bgr=np.stack(frames))
    with (out/'labels.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('frame case phase second true_occupied side_only blocked overhead_empty fused estimate age_s'.split())
        w.writerows(rows)
    print(len(frames),'paired keyframes',len(rows),'observations')


if __name__=='__main__':
    generate(Path(sys.argv[1]),Path(sys.argv[2]))
