import numpy as np
import pytest
from relocated_seats import RelocatedSeats
from table_pose import Pose
from camera_alignment import FILE
from seat_objects import ObjectMonitor

refs=RelocatedSeats(FILE.with_name('relocated.npz'))


@pytest.mark.parametrize('key',list(refs.refs))
def test_relative_reference_needs_visible_seat(key):
    ref,(dx,dy),state=refs.refs[key]
    h,w=ref.shape[:2]
    poses=[Pose(300,160,42,42,0)]*6
    frame=np.full((360,640,3),122,np.uint8)
    x,y=303+dx,158+dy
    frame[y:y+h,x:x+w]=ref
    side=np.zeros_like(frame)
    if key in refs.side:
        other,(sx,sy)=refs.side[key]
        assert key not in refs.inspect(frame,poses,set(),side)
        side[sy:sy+len(other),sx:sx+other.shape[1]]=other
    assert refs.inspect(frame,poses,set(),side)[key]==state
    assert key not in refs.inspect(frame,poses,{key})
    assert key not in refs.inspect(frame,[None]*6,set())
    frame[y+h//2-4:y+h//2+4,x+w//2-4:x+w//2+4]=25
    assert key not in refs.inspect(frame,poses,set(),side)


def test_no_override_of_arm_or_robot():
    o=ObjectMonitor()
    o.measure=lambda f,t:{'2-2':('AVAILABLE',None)}
    for i in range(14):
        for reason in ('blocked','top_intrusions'):
            assert o.update(None,i,relocated={'2-2':'OCCUPIED'},**{reason:{'2-2'}})['2-2']=='UNKNOWN'


@pytest.mark.parametrize('key',['2-2','3-1','4-2'])
def test_robot_needs_visible_item_and_clear_arm(key):
    o=ObjectMonitor()
    ref,(x,y)=o.item_refs[key]
    h,w=ref.shape[:2]
    frame=np.full((360,640,3),160,np.uint8)
    def measure(f,t):
        o.aligned=f
        return {key:('UNKNOWN','OBJECT_UNCERTAIN')}
    o.measure=measure
    assert o.update(frame,0,{key})[key]=='UNKNOWN'
    frame[y:y+h,x:x+w]=ref
    for t in range(1,6):
        result=o.update(frame,t,{key})[key]
    assert result=='OCCUPIED'
    assert o.update(frame,6,{key},top_intrusions={key})[key]=='UNKNOWN'
    frame[y:y+h,x:x+w//2]=25
    assert o.update(frame,7,{key})[key]=='UNKNOWN'


def test_lost_table_requires_visible_unblocked_chair():
    key='4-3'
    ref,_,state=refs.refs[key]
    x,y=refs.anchors[key]
    frame=np.full((360,640,3),122,np.uint8)
    assert key not in refs.inspect(frame,[None]*6,set())
    frame[y:y+len(ref),x:x+ref.shape[1]]=ref
    assert refs.inspect(frame,[None]*6,set())[key]==state
    assert key not in refs.inspect(frame,[None]*6,{key})


def test_paired_vacancy_needs_side_and_half_of_top():
    k='3-2'
    top=np.zeros((360,640,3),np.uint8)
    side=np.zeros_like(top)
    ref=refs.refs[k][0]
    x,y=refs.anchors[k]
    other,(u,v)=refs.side[k]
    side[v:v+len(other),u:u+other.shape[1]]=other
    assert not refs.paired_vacancies(top,side,{k},set())
    top[y:y+len(ref)//2,x:x+ref.shape[1]]=ref[:len(ref)//2]
    assert refs.paired_vacancies(top,side,{k},set())=={k}
    assert not refs.paired_vacancies(top,side,{k},{k})
    side[v:v+25,u:u+25]=0
    assert not refs.paired_vacancies(top,side,{k},set())
