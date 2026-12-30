import unittest
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
from typhon_mission.sar import Rescue, reserve


class Decision(unittest.TestCase):
    def test_return_cases(self):
        for reason, people, remaining, last in [
            ('six confirmed', [{'id':str(i)} for i in range(6)], .9, 20.),
            ('reserve or camera unavailable', [], .22, 20.),
            ('reserve or camera unavailable', [], .9, 1.)]:
            case = SimpleNamespace(now=lambda:20., trail=[np.array([1.,1.])], xy=np.array([1.,1.]),
                last_observation=20., phase='SEARCH', return_home=Mock(), distance=4.,
                people=people, remaining=remaining,last_image=last)
            Rescue.mission(case)
            case.return_home.assert_called_once_with(reason)

    def test_reserve_includes_landing(self):
        self.assertGreater(reserve(0.),20.)
        self.assertGreater(reserve(20.),20./.14+reserve(0.))
