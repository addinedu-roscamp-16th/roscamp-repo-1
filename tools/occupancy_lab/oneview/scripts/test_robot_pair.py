"""Robot covers the overhead seat and enters a registered 40x40 side crop."""
import cv2
import numpy as np
import pytest
from seat_objects import ObjectMonitor, nearest_delta, evidence
from test_partial import KEY, scene, cover, POSES
from robot_overlap import OcclusionCheck, chair_tile, CENTRES


def run_pair(occupied, turn, width, change=False, arm=False, age=1, robot=None):
    o=ObjectMonitor()
    refs=o.objects.poses[KEY]
    clean=refs[0]
    base=scene(False)
    gate=OcclusionCheck({KEY:chair_tile(base,CENTRES[KEY])})
    rng=np.random.default_rng(203+turn+width)
    def measure(tile,now):
        o.aligned=base
        o.tiles[KEY]=tile
        delta=o.deltas[KEY]=nearest_delta(tile,refs)
        return {KEY:evidence(tile,refs,delta)}
    o.measure=measure
    for tick in range(14+age):
        hidden=tick>=14
        truth=occupied ^ (hidden and change)
        top=scene(truth)
        tile=clean.copy()
        if truth:
            tile[10:31,11:30]=(58,45,180)
        if hidden:
            cover(top,turn,34)
            np.rot90(tile,turn)[:width]=robot[:width] if robot is not None else 30
            cv2.add(tile,rng.integers(-5,6,tile.shape,dtype=np.int16),dst=tile,dtype=cv2.CV_8U)
        near,blocked,empty=gate.check(top,POSES,tick)
        if hidden:
            assert KEY in gate.fully_hidden
        result=o.update(tile,tick,blocked,empty,gate.fully_hidden,
                        top_intrusions={KEY} if hidden and arm else ())[KEY]
        gate.remember(top,near,{KEY:result},tick)
    return result


@pytest.mark.parametrize('turn',range(4))
@pytest.mark.parametrize('occupied',[False,True])
@pytest.mark.parametrize('width',[9,14,20,40])
def test_both_views(occupied,turn,width):
    expected='OCCUPIED' if occupied else 'AVAILABLE'
    assert run_pair(occupied,turn,width)==('UNKNOWN' if width==40 else expected)


@pytest.mark.parametrize('occupied',[False,True])
def test_stop_on_conflict_or_timeout(occupied):
    assert run_pair(occupied,1,20,change=True)=='UNKNOWN'
    assert run_pair(occupied,2,20,arm=True)=='UNKNOWN'
    assert run_pair(occupied,3,20,age=13)=='UNKNOWN'


if __name__=='__main__':
    import json,sys
    cv2.setNumThreads(1)
    with np.load(sys.argv[1],allow_pickle=False) as inputs:
        robot=inputs['side_robot']
    rows=[]
    for width in (9,14,20,25,30,40):
        for turn in range(4):
            for occupied in (False,True):
                expected='OCCUPIED' if occupied else 'AVAILABLE'
                status=run_pair(occupied,turn,width,robot=robot)
                rows.append(dict(width=width,turn=turn,expected=expected,status=status))
    print(json.dumps(rows,indent=2))


@pytest.mark.parametrize('turn',range(4))
@pytest.mark.parametrize('occupied',[False,True])
def test_deep_overlap_checks_visible_object(turn,occupied):
    expected='OCCUPIED' if occupied else 'AVAILABLE'
    assert run_pair(occupied,turn,25)==expected
    assert run_pair(occupied,turn,25,change=True)=='UNKNOWN'
    assert run_pair(occupied,turn,25,arm=True)=='UNKNOWN'
    assert run_pair(occupied,turn,30)=='UNKNOWN'


def test_deep_overlap_rejects_broken_edge_and_new_foreground():
    from seat_objects import visible_side_match
    ref=np.full((40,40,3),165,np.uint8)
    tile=ref.copy()
    tile[:25]=25
    tile[24,10:35]=165
    assert visible_side_match(tile,ref,'AVAILABLE',None) is None
    tile[:25]=25
    tile[26:30,12:18]=215
    assert visible_side_match(tile,ref,'AVAILABLE',None) is None
