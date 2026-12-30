import unittest
import numpy as np
from typhon_localization.registration import Tracker, rotation


class Registration(unittest.TestCase):
    def test_translation_rotation_dropout(self):
        t = Tracker()
        a = np.linspace(-1, 1, 80)
        p = np.vstack([np.column_stack((a, a*0+1)), np.column_stack((a*0+1, a))])
        t.match(p, 0, .1)
        xy, yaw = t.match((p-[.025, -.03])@rotation(-.06), .059, .1)
        np.testing.assert_allclose(xy, [.025, -.03], atol=.004)
        self.assertAlmostEqual(yaw, .06, places=2)
        self.assertIsNone(t.match(p[:10], 0., .1))
