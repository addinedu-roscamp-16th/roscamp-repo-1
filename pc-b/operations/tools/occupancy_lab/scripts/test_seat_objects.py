from pathlib import Path
import cv2
import numpy as np
from camera_alignment import Alignment,commission
from seat_objects import evidence, ObjectMonitor, REGIONS, LiveObjects
from project_mode import SeatMonitor


def test_any_color_and_noise():
    poses=np.full((2,40,40,3),180,np.uint8)
    poses[1,:20]=40
    for empty in poses:
        assert evidence(empty,poses)==('AVAILABLE',None)
    for color in [(225,40,20),(0,0,0),(245,245,245),(20,225,50)]:
        current=poses[0].copy()
        current[9:31,10:29]=color
        assert evidence(current,poses)==('OCCUPIED',None)
    current=poses[0].copy()
    current[::5,::5]=0
    assert evidence(current,poses)==('AVAILABLE',None)


def test_missing_camera_and_ids():
    monitor=SeatMonitor(Path(__file__).resolve().parents[1]/'presets/c920_1920x1080',(1920,1080))
    obj=LiveObjects()
    assert set(obj.objects.poses)==set(REGIONS)=={s.display_name.removeprefix('좌석 ') for s in monitor.seats.values()}
    frame=np.zeros((360,640,3),np.uint8)
    obj.prepare(frame,0)
    assert all(obj.judge(s,frame)['match']=='UNKNOWN' for s in monitor.seats.values())


def test_gap_resets_confirmation():
    obj=ObjectMonitor()
    obj.measure=lambda f,t:{'1-1':('OCCUPIED',None),'2-2':('AVAILABLE',None)}
    for i in range(13):
        result=obj.update(None,i)
        assert result['1-1']==('PENDING' if i<4 else 'OCCUPIED')
        assert result['2-2']==('PENDING' if i<12 else 'AVAILABLE')
    assert set(obj.update(None,16).values())=={'PENDING'}


def test_camera_rotation(tmp_path):
    rng=np.random.default_rng(7)
    f=rng.integers(0,256,(360,640,3),np.uint8)
    f=cv2.GaussianBlur(f,(5,5),1)
    path=tmp_path/'features.npz'
    commission(f,path)
    a=Alignment(path)
    matrix=cv2.getRotationMatrix2D((320,180),8,.8)
    changed=cv2.warpAffine(f,matrix,(640,360))
    assert a.correct(changed) is not None
    corners=np.float32([[[120,80],[500,240]]])
    projected=cv2.perspectiveTransform(cv2.transform(corners,matrix),a.matrix)
    assert np.max(abs(projected-corners))<2
    assert a.correct(np.zeros_like(f)) is None


def test_occlusion_recovery_and_stale_history():
    obj=ObjectMonitor()
    obj.measure=lambda f,t:{'3-2':('OCCUPIED',None)}
    for i in range(6):
        assert obj.update(None,i)['3-2']==('PENDING' if i<4 else 'OCCUPIED')
    assert obj.update(None,6,{'3-2'})['3-2']=='UNKNOWN'
    assert obj.last_known(6,{'3-2'})=={'3-2':'OCCUPIED'}
    assert not obj.last_known(36,{'3-2'})
    assert obj.update(None,7)['3-2']=='PENDING'


def test_registration_failure_blocks_all_chairs():
    from robot_overlap import OcclusionCheck
    gate=OcclusionCheck({})
    _,blocked,empty=gate.check(None,[None]*6,1)
    assert blocked==set(REGIONS)
    assert not empty
