import unittest

import cv2
import numpy as np

from table_pose import SEEDS, Tracker, angle_delta


def scene(moves=None, hidden=()):
    im = np.full((360,640,3), 120, np.uint8)
    for i,(x,y,w,h,a) in enumerate(SEEDS):
        if i in hidden:
            continue
        dx,dy,da = (moves or {}).get(i,(0,0,0))
        points = cv2.boxPoints(((x+dx,y+dy),(w,h),a+da))
        cv2.fillConvexPoly(im, np.rint(points).astype(np.int32), (230,230,230))
    return im


class TestPose(unittest.TestCase):
    def test_motion(self):
        for i in range(6):
            tracker = Tracker()
            before,_ = tracker.update(scene())
            dx,dy,da = (-10,8,17) if i in (1,5) else (10,-8,-17)
            frames = scene({i:(dx,dy,da)})
            after,mode = tracker.update(frames)
            self.assertEqual(mode,'local')
            for j,(a,b) in enumerate(zip(before,after)):
                if j!=i:
                    self.assertEqual(a,b)
                    continue
                self.assertAlmostEqual(b.x-a.x,dx,delta=1)
                self.assertAlmostEqual(b.y-a.y,dy,delta=1)
                self.assertAlmostEqual(angle_delta(b.angle,a.angle),da,delta=2)
            self.assertEqual(tracker.update(frames)[1],'static')

    def test_wide_motion_and_recovery(self):
        tracker = Tracker()
        tracker.update(scene())
        after,mode = tracker.update(scene({2:(58,8,15)}))
        self.assertEqual(mode,'full')
        self.assertAlmostEqual(after[2].x,278,delta=1)
        lost,_ = tracker.update(scene(hidden=[2]))
        self.assertIsNone(lost[2])
        self.assertTrue(all(tracker.update(scene())[0]))

    def test_wrap_and_invalid_frame(self):
        self.assertEqual(angle_delta(-43,44),3)
        self.assertEqual(angle_delta(44,-43),-3)
        self.assertRaises(ValueError,Tracker().update,np.zeros((100,100,3)))

    def test_ambiguous_and_missing(self):
        t=Tracker()
        self.assertEqual(t.update(scene(hidden=range(6)))[0],[None]*6)
        a,_=t.update(scene({2:(-14,-58,0)},hidden=[1]))
        self.assertIsNone(a[1])
        self.assertIsNone(a[2])

    def test_rotation_only_and_multi_move(self):
        t=Tracker()
        before,_=t.update(scene())
        after,_=t.update(scene({2:(0,0,22),4:(16,-6,0)}))
        self.assertAlmostEqual(angle_delta(after[2].angle,before[2].angle),22,delta=2)
        self.assertLess(after[2].dist(before[2]),1)
        self.assertAlmostEqual(after[4].x-before[4].x,16,delta=1)
        self.assertAlmostEqual(angle_delta(after[4].angle,before[4].angle),0,delta=2)

    def test_small_steps(self):
        t=Tracker()
        t.update(scene())
        for i in range(1,14):
            poses,_=t.update(scene({3:(i,0,0)}))
        self.assertAlmostEqual(poses[3].x,422,delta=2)
