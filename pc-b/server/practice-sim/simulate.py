"""Offline seat state simulator. No camera, database or ROS access."""
import csv, json, random
from pathlib import Path
from collections import Counter
import numpy as np
root = Path(__file__).resolve().parent
preset = root.parents[2]/'tools/occupancy_lab/presets/c920_1920x1080'
cases = dict(empty=5, seated=5, lean=5, bag=3, passer=3, lighting=3, shifted=3, transition=3)
fps, duration = 10, 20
def state(case, frame, switch, arrival):
    if case == 'transition':
        seated = (frame >= switch) == arrival
        return 'seated' if seated else 'empty'
    if case == 'passer' and not switch-10 <= frame < switch+10:
        return 'empty'
    return case

def generate():
    seats = {}
    for i in range(1,17):
        with np.load(preset/f'{i}.npz') as p:
            name = 'T'+str(p['name']).split()[-1]
            seats[name] = dict(id=i,rect=p['rect'].tolist(),polygon=p['polygon'].tolist())
    assert len(seats)==16
    (root/'rois.json').write_text(json.dumps(seats,indent=2))
    rng=random.Random(74)
    with (root/'expected.csv').open('w',newline='') as f, (root/'clips.csv').open('w',newline='') as g:
        out,clips=csv.writer(f),csv.writer(g)
        out.writerow('source split clip frame ms seat case actor expected'.split())
        clips.writerow('source split clip seat case switch_frame arrival seed'.split())
        schedules={}
        for seat in seats:
            # Reserve one example per common class, balance rare cases across seats.
            rare=list(cases)[3:]
            idx=seats[seat]['id']%5
            val=list(cases)[:3]+[rare[(idx+j)%5] for j in range(3)]
            test=list(cases)[:3]+[rare[(idx+j)%5] for j in range(2,5)]
            train=list((Counter(cases)-Counter(val+test)).elements())
            for s in (train,val,test):rng.shuffle(s)
            schedules[seat]=train+val+test
        transitions=Counter()
        for c in range(30):
            split='train' if c<18 else 'val' if c<24 else 'test'
            clip=f'SIM_{c+1:03}'
            params={}
            for seat in seats:
                case=schedules[seat][c]
                switch=rng.randint(40,65)
                arrival=transitions[seat]%2==0
                if case=='transition':transitions[seat]+=1
                params[seat]=(case,switch,arrival)
                clips.writerow(['SIM',split,clip,seat,case,switch if case in ('transition','passer') else '',int(arrival) if case=='transition' else '',7400+c])
            for frame in range(fps*duration):
                for seat,args in params.items():
                    actor=state(args[0],frame,*args[1:])
                    label='OCCUPIED' if actor in ('seated','lean') else 'AVAILABLE'
                    out.writerow(['SIM',split,clip,frame,frame*100,seat,args[0],actor,label])
if __name__=='__main__':generate()
