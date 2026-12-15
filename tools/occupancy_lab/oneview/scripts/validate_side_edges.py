"""Reproducible crop-level stress test. No camera, timer or robot motion required."""
from collections import Counter
import json
import cv2
import numpy as np
from seat_objects import SeatObjects, visible_side_match


def stress(judge=visible_side_match):
    rng=np.random.default_rng(90531)
    report={k:Counter() for k in ('stable','added','removed')}
    refs=SeatObjects().poses
    for key in ('2-1','3-2','4-1','5-2'):
        empty=refs[key][0]
        for colour in [(20,25,28),(160,65,20),(25,160,70),(20,35,205)]:
            for size in (14,20,26):
                obj=empty.copy()
                start=20-size//2
                obj[start:start+size,start:start+size]=colour
                for turn in range(4):
                    for depth in (12,18,21,23,24,25,27,30):
                        for before,after in ((False,False),(True,True),(False,True),(True,False)):
                            old=obj if before else empty
                            target=(obj if after else empty).copy()
                            target_view=np.rot90(target,turn)
                            target_view[:depth]=rng.integers(18,59,(depth,40,3))
                            noise=rng.integers(-8,9,target.shape,dtype=np.int16)
                            target=cv2.add(target,noise,dtype=cv2.CV_8U)
                            mask=cv2.absdiff(old,empty).max(axis=2)>32 if before else None
                            result=judge(target,old,'OCCUPIED' if before else 'AVAILABLE',mask)
                            kind='stable' if before==after else ('added' if after else 'removed')
                            report[kind]['unknown' if result is None else
                               ('correct' if (result=='OCCUPIED')==after else 'wrong')]+=1
    return report


if __name__=='__main__':
    print(json.dumps(stress(),indent=2))
