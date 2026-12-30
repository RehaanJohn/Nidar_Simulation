import unittest
import numpy as np
from typhon_mission.fence import allowed, guard


class Fence(unittest.TestCase):
    def test_transit_and_search(self):
        self.assertFalse(allowed(0, 0))
        self.assertTrue(allowed(0, 0, True))
        self.assertFalse(allowed(.2, .2, True))
        self.assertFalse(allowed(0, -.2, True))
        self.assertTrue(allowed(0, .8))
        self.assertFalse(allowed(14.3, 1))

    def test_swept_path(self):
        def speed(y, wall, request, transit=False):
            return guard(np.array([0., y]), np.array([0., request]), np.zeros(2),
                         np.array([[0., wall]]), transit)[1]
        self.assertEqual(speed(.735, 2., -.3), 0.)
        self.assertGreater(speed(0., 2., .2, True), 0.)
        self.assertEqual(speed(1., 1.41, .35), 0.)
        self.assertGreater(speed(1., .6, .12), 0.)
