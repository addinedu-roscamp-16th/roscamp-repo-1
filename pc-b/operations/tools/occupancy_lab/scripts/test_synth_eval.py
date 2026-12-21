import unittest
from pathlib import Path

import cv2
import numpy as np

from algorithms import Matcher
from compare_mode import load_reference, seat_mask
from project_mode import SeatMonitor
from synth_input import composite
from synth_scene import geometry
from synth_eval import replay


class TestSynthetic(unittest.TestCase):
    def test_score_matches_lab(self):
        preset = Path(__file__).resolve().parents[1]/'presets/c920_1920x1080'
        monitor = SeatMonitor(preset,(1920,1080))
        for i,seat in monitor.seats.items():
            ref = load_reference(preset/'compare',seat)
            for res in ('64','128','original'):
                matcher = Matcher('lab',ref,seat_mask(seat),res)
                for actor in ['empty','seated','lean','passer','lighting','shifted','bag']:
                    crop = composite(ref,actor,720+i,6)
                    for t,weight in ((.05,.2),(.1,.0),(1.,1.)):
                        self.assertEqual(matcher.compare(crop,t,weight)['score'],
                                         matcher.score(crop,t,weight))

    def test_no_valid_pixels(self):
        ref = np.zeros((64,64,3),np.uint8)
        matcher = Matcher('lab',ref,ref[:,:,0],'64')
        self.assertIsNone(matcher.score(ref,.05))

    def test_hold_and_confirmation(self):
        rows=[dict(expected='OCCUPIED',ms=i*100) for i in range(42)]
        features=[([80.,80.],True,[])]*41+[([80.,80.],False,[])]
        result=replay([('T3-2',rows,features)],('128',20,25,4,12,False),{})
        self.assertEqual((result['tp'],result['hold'],result['pending']),(1,1,40))

    def test_schema(self):
        self.assertRaises(ValueError,geometry,'unknown',0)
        ref=np.full((120,70,3),180,np.uint8)
        self.assertTrue(np.array_equal(composite(ref,'seated',84,2),composite(ref,'seated',84,2)))
