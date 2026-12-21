import cv2
import numpy as np
import pytest
from table_pose_server import SceneCheck
from seat_objects import REGIONS
from robot_overlap import CENTRES, ChairFinder
from table_pose import Tracker, Pose


def scene():
    f=np.full((360,640,3),165,np.uint8)
    p=dict(objects={k:'AVAILABLE' for k in REGIONS},tables=[True]*6,
           camera_offset=0,side_aligned=True,blocked=[])
    cache=SceneCheck()
    cache.save(1,f,f,p)
    return cache,f,p


@pytest.mark.parametrize('key',list(REGIONS))
def test_either_camera_triggers_reanalysis(key):
    cache,f,_=scene()
    assert cache.unchanged(1.1,f,f)
    assert not cache.unchanged(3,f,f)
    changed=f.copy()
    x,y=CENTRES[key]
    changed[y-4:y+4,x-4:x+4]=(180,30,180)
    assert not cache.unchanged(1.1,changed,f)
    changed=f.copy()
    x,y,r,b=REGIONS[key]
    x,y=round((x+r)*.3125),round((y+b)*.3125)
    changed[y-4:y+4,x-4:x+4]=(190,20,130)
    assert not cache.unchanged(1.1,f,changed)


@pytest.mark.parametrize('status',['UNKNOWN','PENDING'])
def test_no_snapshot_while_waiting(status):
    cache,f,p=scene()
    p['objects']['3-2']=status
    cache.save(1,f,f,p)
    assert not cache.unchanged(1.1,f,f)


def test_exclude_table_surface():
    frame=np.full((360,640,3),120,np.uint8)
    x,y=CENTRES['3-2']
    frame[y-22:y+22,x-22:x+22]=(225,210,185)
    finder=ChairFinder(frame,[Pose(x,y,44,44,0)])
    assert not finder.exposed('3-2')


def test_table_with_attached_chair():
    from test_table_pose import scene as tables
    frame=tables()
    cv2.rectangle(frame,(428,179),(445,196),(220,220,220),-1)
    poses,_=Tracker().update(frame)
    assert len(poses)==6 and all(poses)
    assert abs(poses[3].x-409)<3


def test_recheck_requires_all_top_seats_when_side_missing():
    cache,f,p=scene()
    p.update(side_aligned=False,top_verified={})
    cache.save(1,f,f,p)
    assert not cache.unchanged(1.2,f,f)
    p['top_verified']=p['objects'].copy()
    cache.save(1,f,f,p)
    assert cache.unchanged(1.2,f,f)
    assert not cache.unchanged(1.2,f,255-f)


def test_flat_lens_invalidates_alignment(monkeypatch):
    from camera_alignment import Alignment
    a=Alignment()
    a.matrix=np.eye(3)
    a.offset=0
    calls=[]
    monkeypatch.setattr(a,'estimate',lambda gray: calls.append(True) or np.eye(3))
    f=np.full((360,640,3),143,np.uint8)
    assert a.correct(f,force=True) is None
    assert not calls and a.offset is None
    f[:180]=40
    assert a.correct(f) is f and calls


def test_side_only_recheck_tracks_aisle_and_top_recovery():
    cache,f,p=scene()
    p.update(camera_offset=None,tables=[None]*6,side_verified={})
    cache.save(1,f,f,p)
    assert not cache.unchanged(1.2,f,f)
    p['side_verified']=p['objects'].copy()
    cache.save(1,f,f,p)
    assert cache.unchanged(1.2,f,f)
    changed=f.copy()
    changed[209:219,521:531]=90
    assert not cache.unchanged(1.2,f,changed)
    assert not cache.unchanged(1.2,255-f,f)
