"""Run real fusion and timers with paired, registered crops. Do not use past labels."""
import cv2
import numpy as np
import pytest
from robot_overlap import OcclusionCheck,CENTRES,chair_tile,overhead_evidence
from seat_objects import ObjectMonitor,REGIONS,PROFILE,side_evidence
from table_pose import Pose

KEY='3-2'
POSES=[None,None,Pose(220,153,44,40,32),None,None,None]


def replay(hidden,occupied,colour,seed,*,trace=None):
    rng=np.random.default_rng(seed)
    with np.load(PROFILE.parent/'lkzc/chairs.npz') as refs:
        ref=refs[KEY]
    o=ObjectMonitor()
    gate=OcclusionCheck({KEY:ref})
    # Inputs already registered. Do not bypass the detector, gate or confirmation delay.
    o.alignment.correct=lambda frame,force:frame
    o.alignment.offset=0
    top=np.full((360,640,3),150,np.uint8)
    chair_tile(top,CENTRES[KEY])[:]=ref
    side=np.zeros_like(top)
    x,y,r,b=[round(v*640/1024) for v in REGIONS[KEY]]
    side[y:b,x:r]=cv2.resize(o.objects.poses[KEY][0],(r-x,b-y))
    if occupied:
        chair_tile(top,CENTRES[KEY])[3:11,3:11]=colour
        side[y+7:b-6,x+5:r-5]=colour
    if hidden in ('top','both'):
        top[179:215,168:209]=(32,32,32)
    if hidden in ('side','both'):
        side[y:b,x:x+18]=(32,32,32)
    for frame in (top,side):
        cv2.add(frame,rng.integers(-4,5,frame.shape,dtype=np.int16),dst=frame,dtype=cv2.CV_8U)
    for now in range(14):
        near,blocked,empty=gate.check(top,POSES,now)
        def check(key):
            return None if key in near else overhead_evidence(top,POSES,gate.empty_tiles,key)
        status=o.update(side,now,blocked,empty,gate.fully_hidden,check)
        gate.remember(top,near,status,now)
        if trace is not None:
            trace.append(status[KEY])
            continue
        if hidden=='both':
            assert status[KEY]=='UNKNOWN'
        elif now<(4 if occupied else 12):
            assert status[KEY]=='PENDING'
    return status[KEY],KEY in o.side_verified,KEY in o.top_verified


@pytest.mark.parametrize('hidden',['side','top','both'])
@pytest.mark.parametrize('occupied',[False,True])
@pytest.mark.parametrize('colour',[(190,50,40),(55,155,40),(30,30,30),(50,50,200)])
def test_one_view(hidden,occupied,colour):
    state,side,top=replay(hidden,occupied,colour,sum(colour))
    if hidden=='both':
        assert state=='UNKNOWN' and not (side or top)
    else:
        assert state==('OCCUPIED' if occupied else 'AVAILABLE')
        assert side==(hidden=='top') and top==(hidden=='side')


def test_cable_reaches_border():
    ref=np.full((40,40,3),190,np.uint8)
    item=ref.copy()
    item[10:30,10:30]=20
    item[:20,16]=20
    assert side_evidence(item,ref[None]) is None


def test_reference_change_invalidates_direct_confirmation():
    o=ObjectMonitor()
    for key,(label,image) in o.calibration.items():
        assert o.direct_match(key,image)==label
        altered=image.copy()
        altered[16:24,16:24]=255-altered[16:24,16:24]
        assert o.direct_match(key,altered) is None


def test_fully_masked_pair_never_verifies():
    o=ObjectMonitor()
    mask=np.zeros((360,640,3),np.uint8)
    for tick in (0,1,2,3,4,5,6,7,8,9,10,11,12,13):
        assert set(o.update(mask,tick,set(REGIONS),(),set(REGIONS)).values())=={'UNKNOWN'}
    assert not o.side_verified


def test_shifted_empty_rejects_changed_surface():
    o=ObjectMonitor()
    ref=o.shifted['1-1']
    frame=o.aligned=np.full((360,640,3),140,np.uint8)
    assert not o.shifted_empty('1-1')
    frame[205:205+len(ref),525:525+ref.shape[1]]=ref
    assert o.shifted_empty('1-1')
    frame[220:235,535:551]=45
    assert not o.shifted_empty('1-1')


@pytest.mark.parametrize('gap',['registration','long','arm','robot','object'])
def test_brief_dropout_requires_fresh_vacancy_and_no_interference(gap):
    o=ObjectMonitor()
    evidence={KEY:('AVAILABLE',None)}
    o.measure=lambda frame,now:evidence
    for i in range(13):
        result=o.update(None,i)
    assert result[KEY]=='AVAILABLE'
    if gap in ('registration','long'):
        evidence[KEY]=('UNKNOWN','CAMERA_ALIGNMENT')
    elif gap=='object':
        evidence[KEY]=('OCCUPIED',None)
    assert o.update(None,13,blocked={KEY} if gap=='robot' else (),
                    top_intrusions={KEY} if gap=='arm' else ())[KEY]!='AVAILABLE'
    if gap=='long':
        for i in range(14,18):
            assert o.update(None,i)[KEY]=='UNKNOWN'
    t=18 if gap=='long' else 14
    evidence[KEY]=('AVAILABLE',None)
    assert o.update(None,t)[KEY]=='PENDING'
    assert o.update(None,t+.5)[KEY]==('AVAILABLE' if gap=='registration' else 'PENDING')


def test_overhead_object_cancels_fast_vacancy():
    o=ObjectMonitor()
    evidence={KEY:('AVAILABLE',None)}
    o.measure=lambda frame,now:evidence
    for i in range(13):
        o.update(None,i)
    evidence[KEY]=('UNKNOWN','CAMERA_ALIGNMENT')
    assert o.update(None,13,top_check=lambda k:'OCCUPIED')[KEY]=='PENDING'
    evidence[KEY]=('AVAILABLE',None)
    assert o.update(None,14)[KEY]=='PENDING'
    assert o.update(None,15)[KEY]=='PENDING'
