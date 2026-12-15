"""Controlled half-frame masks, from one independently labelled paired scene."""
import argparse
import json
from pathlib import Path
from unittest.mock import patch
import cv2
from table_pose_server import Camera
from seat_objects import REGIONS


def evaluate(side,top,occupied):
    if not occupied.issubset(REGIONS):
        raise ValueError('Unrecognized seat')
    results=[]
    for camera in ('C920','LKZC'):
        for axis,reverse,direction in ((0,False,'upper'),(0,True,'lower'),
                                       (1,False,'left'),(1,True,'right')):
            frames={'C920':side.copy(),'LKZC':top.copy()}
            target=frames[camera].swapaxes(0,axis)
            if reverse:
                target=target[::-1]
            target[:len(target)//2]=(50,152,158)
            service=Camera()
            try:
                with patch('table_pose_server.preview',side_effect=lambda name,link:(b'',frames[name])):
                    # Replay the pair at 1 Hz through the real timers. Force a full
                    # decision at the end so a cached state cannot score a hit.
                    for tick in range(14):
                        service.scene.snapshot=None
                        with patch('table_pose_server.time.monotonic',return_value=50+tick):
                            output=json.loads(service.sample()[1])
                states=output['objects']
                if not states or states.keys()!=REGIONS.keys():
                    raise RuntimeError('Missing seat data')
                correct=sum(v==('OCCUPIED' if k in occupied else 'AVAILABLE') for k,v in states.items())
                unknown=sum(v not in ('AVAILABLE','OCCUPIED') for v in states.values())
                results.append(dict(camera=camera,mask=direction,correct=correct,
                                    unresolved=unknown,wrong=len(states)-correct-unknown,
                                    states=states))
            finally:
                service.reader.shutdown()
                for link in service.links.values():
                    link.close()
    return dict(total=len(results)*len(REGIONS),correct=sum(r['correct'] for r in results),
                wrong=sum(r['wrong'] for r in results),unresolved=sum(r['unresolved'] for r in results),
                occupied=sorted(occupied),results=results)


if __name__=='__main__':
    cv2.setNumThreads(1)
    parser=argparse.ArgumentParser()
    parser.add_argument('side',type=Path)
    parser.add_argument('top',type=Path)
    parser.add_argument('--occupied',nargs='*',required=True)
    args=parser.parse_args()
    print(json.dumps(evaluate(cv2.imread(str(args.side)),cv2.imread(str(args.top)),set(args.occupied)),
                     indent=2))
