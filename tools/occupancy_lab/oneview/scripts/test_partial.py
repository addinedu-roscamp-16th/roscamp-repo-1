import cv2
import numpy as np
import pytest
from robot_overlap import OcclusionCheck,chair_tile,CENTRES
from table_pose import Pose

KEY='3-2'
POSES=[None,None,Pose(220,153,44,40,32),None,None,None]


def scene(occupied):
    image=np.full((360,640,3),155,np.uint8)
    tile=chair_tile(image,CENTRES[KEY])
    tile[:]=(217,202,182)
    if occupied:
        tile[2:12,2:12]=(70,130,205)
    return image


def cover(image,turns,start):
    cx,cy=CENTRES[KEY]
    area=image[cy-50:cy+50,cx-50:cx+50]
    np.rot90(area,turns)[start:start+32,30:70]=(28,28,28)


@pytest.mark.parametrize('turns',range(4))
@pytest.mark.parametrize('occupied',[True,False])
@pytest.mark.parametrize('start',[49,50,51,52,53])
def test_visible_sides(turns,occupied,start):
    base=scene(False)
    state=scene(occupied)
    gate=OcclusionCheck({KEY:chair_tile(base,CENTRES[KEY])})
    gate.check(state,POSES,0)
    gate.remember(state,set(),{KEY:'OCCUPIED' if occupied else 'AVAILABLE'},0)
    cover(state,turns,start)
    noise=np.random.default_rng(23).integers(-5,6,state.shape,dtype=np.int16)
    nearby,hidden,empty=gate.check((state+noise).astype(np.uint8),POSES,1)
    assert KEY in nearby and KEY not in hidden
    assert (KEY in empty)==(not occupied)


def test_contradiction_lost_reference_and_full_mask():
    ref=chair_tile(scene(False),CENTRES[KEY])
    gate=OcclusionCheck({KEY:ref})
    gate.check(scene(True),POSES,0)
    gate.remember(scene(True),set(),{KEY:'OCCUPIED'},0)
    changed=scene(True)
    chair_tile(changed,CENTRES[KEY])[2:12,2:12]=(165,70,155)
    cover(changed,0,50)
    assert KEY in gate.check(changed,POSES,1)[1]
    partial=scene(True)
    cover(partial,0,50)
    assert KEY in gate.check(partial,POSES,5)[1]
    for occupied in (False,True):
        full=scene(occupied)
        cover(full,0,34)
        assert KEY in gate.check(full,POSES,6)[1]


def test_visible_object_removed():
    gate=OcclusionCheck({KEY:chair_tile(scene(False),CENTRES[KEY])})
    gate.check(scene(True),POSES,0)
    gate.remember(scene(True),set(),{KEY:'OCCUPIED'},0)
    removed=scene(False)
    cover(removed,1,50)
    assert KEY in gate.check(removed,POSES,1)[2]


def test_estimate_separate_expiry_and_loss():
    from occlusion_estimate import Continuity
    t=Continuity()
    absent={KEY:'UNKNOWN'}
    assert not t.update(0,absent,{KEY})
    for i in (1,2):
        assert not t.update(i,{KEY:'AVAILABLE'},set())
    for i in range(3,15):
        assert t.update(i,absent,{KEY})[KEY]['state']=='AVAILABLE'
        assert absent[KEY]=='UNKNOWN'
    assert not t.update(15,absent,{KEY})
    for i in (16,17):
        t.update(i,{KEY:'OCCUPIED'},set())
    assert not t.update(21,absent,{KEY})


def test_no_estimate_for_partial_or_missing_view():
    gate=OcclusionCheck({KEY:chair_tile(scene(False),CENTRES[KEY])})
    blocked=scene(False)
    cover(blocked,0,34)
    gate.check(blocked,POSES,1)
    assert KEY in gate.fully_hidden
    gate.check(None,POSES,2)
    assert not gate.fully_hidden
    partial=scene(False)
    cover(partial,0,50)
    gate.check(partial,POSES,3)
    assert not gate.fully_hidden
