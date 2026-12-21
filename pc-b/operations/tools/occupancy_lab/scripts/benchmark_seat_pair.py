"""Alternating CPU runs on one decoded camera pair, excluding capture and timers."""
from pathlib import Path
from time import perf_counter_ns
import json
from urllib.request import urlopen
import numpy as np
import cv2
from project_mode import SeatMonitor
from algorithms import Matcher
from compare_mode import load_reference,seat_mask,seat_crop,classify,load_settings,anchor_hit
from seat_objects import ObjectMonitor
from robot_overlap import OcclusionCheck
from camera_alignment import Alignment,FILE
from table_pose import Tracker


def benchmark():
    cv2.setNumThreads(1)
    def get(cam):
        with urlopen('http://127.0.0.1:5174/preview/'+cam,timeout=3) as r:
            return cv2.imdecode(np.frombuffer(r.read(),np.uint8),1)
    top,side=get('LKZC'),get('C920')
    preset=FILE.parents[1]/'c920_1920x1080'
    seats=SeatMonitor(preset,(1920,1080)).seats
    cfg=load_settings(preset/'compare')['lab']
    mats={k:Matcher('lab',load_reference(preset/'compare',s),seat_mask(s),'128') for k,s in seats.items()}
    objects=ObjectMonitor()
    with np.load(FILE.with_name('chairs.npz'),allow_pickle=False) as f:
        gate=OcclusionCheck(dict(f))
    tracker=Tracker()
    a=Alignment()
    native=cv2.resize(side,(1920,1080))
    def old(i):
        for k,s in seats.items():
            score=mats[k].compare(seat_crop(s,native),cfg.common.cell_threshold,cfg.brightness_weight)['score']
            classify(score,anchor_hit(s,native),cfg.common)
    def new(i):
        aligned=a.correct(top)
        if aligned is None:
            raise RuntimeError('No alignment')
        poses,_=tracker.update(aligned)
        nearby,blocked,empty=gate.check(aligned,poses,i)
        result=objects.update(side,i,blocked,empty)
        gate.remember(aligned,nearby,result,i)
    times={'old_lab':[],'new_pair':[]}
    for i in range(110):
        for name,fn in [('old_lab',old),('new_pair',new)][::1 if i%2 else -1]:
            start=perf_counter_ns()
            fn(i)
            if i>=10:
                times[name].append((perf_counter_ns()-start)/1e6)
    print(json.dumps({k:dict(p50_ms=np.median(v),p95_ms=np.percentile(v,95),n=len(v)) for k,v in times.items()}))


if __name__=='__main__':
    benchmark()
