"""Compare 16 Lab scores on identical synthetic inputs, excluding capture."""
import json
from pathlib import Path
from time import perf_counter_ns
import cv2
import numpy as np
from algorithms import Matcher
from compare_mode import load_reference, seat_mask
from project_mode import SeatMonitor
from synth_input import composite


def run():
    cv2.setNumThreads(1)
    preset=Path(__file__).resolve().parents[1]/'presets/c920_1920x1080'
    cases=[]
    for i,seat in SeatMonitor(preset,(1920,1080)).seats.items():
        ref=load_reference(preset/'compare',seat)
        cases.append((Matcher('lab',ref,seat_mask(seat),'128'),
                      composite(ref,['empty','bag','seated','lean'][i%4],7400+i,3)))
    times={'compare':[],'score':[]}
    for r in range(110):
        for key in list(times)[::1 if r%2 else -1]:
            start=perf_counter_ns()
            if key=='compare':
                values=[m.compare(im,.05,.2)['score'] for m,im in cases]
            else:
                values=[m.score(im,.05,.2) for m,im in cases]
            elapsed=(perf_counter_ns()-start)/1e6
            if r>=10:
                times[key].append(elapsed)
            if r==0 and key=='score':
                expected=values
            assert values==expected
    print(json.dumps({k:dict(p50_ms=np.median(v),p95_ms=np.percentile(v,95),n=len(v))
                      for k,v in times.items()}))


if __name__=='__main__':
    run()
