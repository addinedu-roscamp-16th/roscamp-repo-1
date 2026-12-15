import cv2
import numpy as np
import pytest
from arm_guard import edge_intrusions,shadow_only
from seat_objects import ObjectMonitor,evidence

KEY='3-2'


@pytest.mark.parametrize('colour',[(28,28,28),(70,103,180)])
@pytest.mark.parametrize('angle',[0,1,2,3])
def test_arm_enters_from_border(colour,angle):
    frame=np.full((360,640,3),170,np.uint8)
    tip=[(0,150),(639,150),(260,0),(260,359)][angle]
    cv2.line(frame,tip,(260,150),colour,40)
    assert edge_intrusions(frame,{KEY:(260,150)})=={KEY}


def test_held_arm_never_counts_then_restarts():
    obj=ObjectMonitor()
    obj.measure=lambda f,t:{KEY:('OCCUPIED',None)}
    for t in range(18):
        assert obj.update(None,t,top_intrusions={KEY})[KEY]=='UNKNOWN'
    for t in range(18,23):
        assert obj.update(None,t)[KEY]==('OCCUPIED' if t==22 else 'PENDING')


@pytest.mark.parametrize('gain',[.55,.68,.78])
def test_smooth_shadow_and_object(gain):
    base=np.full((40,40,3),190,np.uint8)
    base[:,12:28]=(230,200,175)
    shaded=(base*np.linspace(gain-.05,gain+.05,40)[None,:,None]).astype(np.uint8)
    assert shadow_only(shaded,[base])
    assert evidence(shaded,np.stack([base]))[0]=='AVAILABLE'
    shaded[8:30,9:31]=[65,40,145]
    assert not shadow_only(shaded,[base])
    assert evidence(shaded,np.stack([base]))[0]=='OCCUPIED'


def test_isolated_black_item_is_not_an_arm():
    frame=np.full((360,640,3),170,np.uint8)
    cv2.rectangle(frame,(240,130),(280,170),(20,20,20),-1)
    assert not edge_intrusions(frame,{KEY:(260,150)})
