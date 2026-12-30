import unittest
import numpy as np
from typhon_perception.tracks import Tracks, project


class Tracking(unittest.TestCase):
    def test_six_people_revisited(self):
        t = Tracks()
        for i in [0,1,2,3,4,5,0,3]:
            for _ in range(4):
                t.update([(np.array([2.*i,2.]),.86)]*2)
        self.assertEqual(t.confirmed,6)
        self.assertEqual(len(t.report()),6)

    def test_localize_and_reject(self):
        box = [260,100,380,440,.8,0]
        self.assertIsNone(project(box,np.zeros((0,2)),(0,0,0)))
        xy = project(box,np.array([[1.,0],[1.,.02]]),(0,0,np.pi/2))
        np.testing.assert_allclose(xy,[0,1.22],atol=.001)
        t = Tracks()
        t.update([(xy,.8)])
        for _ in range(5):
            t.update([])
        t.update([(xy,.9)])
        self.assertEqual(t.confirmed,0)

    def test_reject_clipped_shadow(self):
        scan = np.array([[1.,0],[1.,.02]])
        self.assertIsNone(project([535,305,640,480,.53,0],scan,(0,0,0)))
        self.assertIsNone(project([260,305,360,480,.9,0],scan,(0,0,0)))
