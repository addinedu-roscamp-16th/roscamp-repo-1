from pathlib import Path
import sys,tempfile,time
base=Path.home()/'FryBot/roscamp-repo-1'
sys.path[:0]=[str(base/'tools/occupancy_lab/scripts'),str(base/'frybot/frybot_ai')]
import numpy as np
from project_mode import SeatMonitor,create_app,SeatThresholds
from frybot_ai.occupancy_lab_sender import frames_from_monitor
with tempfile.TemporaryDirectory() as tmp:
    m=SeatMonitor(Path(tmp)/'project/C920/1280x720',(1280,720))
    app=create_app(m,None)
    empty=np.full((720,1280,3),205,np.uint8)
    occupied=empty.copy()
    occupied[50:150,50:150]=[180,30,15]
    clock=[time.monotonic()]
    def tick(frame):m.update(frame,clock[0])
    def report():
        now=time.time()
        return frames_from_monitor(dict(generated_at=now,cameras=[m.status()]),now)[0]
    tick(empty)
    assert report()==[]
    for t,count in enumerate((2,2,4,4,2,2),1):
        for k in range(1,count+1):
            x,y=50+(t-1)*190,50+(k-1)*150
            i=m.add((x,y,x+100,y+100))
            m.rename(i,f'좌석 {t}-{k}')
    tick(empty)
    assert m.live_lab.session.capture_reference()==16
    tick(empty)
    print('Lab only:',set(s['status'] for s in m.status()['seats']),report())
    assert report()==[]
    for i in range(1,17):
        tick(empty)
        m.set_thresholds(i,SeatThresholds(method='empty_change'))
        m.capture(i,'empty')
    def cycle(frame,elapsed):
        for step in range(elapsed*2+1):
            clock[0]+=.5
            tick(frame)
        return report()
    results=cycle(empty,13)
    print('Empty:', [(t['table_id'],t['occupied_seats'],t['seats']) for t in results])
    assert len(results)==6 and sum(f['occupied_seats'] for f in results)==0
    assert {s['live_method'] for s in m.status()['seats']}=={'lab'}
    tick(occupied)
    assert len(report())==5
    results=cycle(occupied,5)
    print('Occupied:', [(t['table_id'],t['occupied_seats']) for t in results])
    assert len(results)==6 and results[0]['occupied_seats']==1
    assert cycle(empty,13)[0]['occupied_seats']==0
    tick(None)
    assert report()==[]
    print('PASS: loss of video suppresses occupancy')
