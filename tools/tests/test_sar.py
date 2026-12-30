import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
from typhon_mission.sar import Rescue, reserve


class Decision(unittest.TestCase):
    def test_return_cases(self):
        for reason, people, remaining, last in [
            ('six confirmed', [{'id':str(i)} for i in range(6)], .9, 20.),
            ('battery reserve', [], .22, 20.),
            ('camera unavailable', [], .9, 1.)]:
            case = SimpleNamespace(dest=Path('/nonexistent'), camera_wait=5., v=np.zeros(2), now=lambda:20., trail=[np.array([1.,1.])], xy=np.array([1.,1.]),
                last_observation=20., phase='SEARCH', return_home=Mock(), distance=4.,
                people=people, remaining=remaining,last_image=last)
            Rescue.mission(case)
            case.return_home.assert_called_once_with(reason)

    def test_reserve_includes_landing(self):
        self.assertGreater(reserve(0.),20.)
        self.assertGreater(reserve(20.),20./.14+reserve(0.))

    def test_floor_jump(self):
        from typhon_localization.node import Localization
        case = SimpleNamespace(up=1., z=None, reference=None, baro=1.2, baro_at=0,
                               get_clock=lambda: SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=case.baro_at)))
        Localization.range(case,SimpleNamespace(ranges=[1.42]))
        case.baro_at = 100000000
        case.baro = 1.21
        Localization.range(case,SimpleNamespace(ranges=[.29]))
        self.assertAlmostEqual(case.z,1.51)
        case.baro_at = 3000000000
        Localization.range(case,SimpleNamespace(ranges=[.29]))
        self.assertEqual(case.height_at,100000000)

    def test_people_standoff(self):
        from typhon_mission.search import Search
        s = Search()
        s.seen[:240,:240] = 1
        s.people['H01'] = np.array([1.,2.])
        route = s.plan(np.array([1.,1.]),0.,np.array([1.,3.]))
        self.assertTrue(route)
        self.assertGreater(min(np.linalg.norm(p-s.people['H01']) for p in route),.59)

    def test_retrace_progress(self):
        from typhon_mission.sar import retrace, ENTRY
        outbound = [ENTRY+[0.,i*.08] for i in range(20)]
        route = retrace(outbound,outbound[8])
        np.testing.assert_allclose(route[-1],ENTRY)
        self.assertTrue(all(p[1]<=outbound[8][1] for p in route))
        self.assertFalse(retrace(outbound,np.array([1.,1.])))

    def test_saved_grid(self):
        import tempfile
        import cv2
        import yaml
        from typhon_mission.search import Search
        s = Search()
        s.seen[0,0] = 1
        s.hits[1,0] = 5
        with tempfile.TemporaryDirectory() as d:
            s.save(Path(d))
            cfg = yaml.safe_load((Path(d)/'search.yaml').read_text())
            grid = cv2.imread(str(Path(d)/cfg['image']),0)
            self.assertEqual(list(grid[::-1][:3,0]),[254,0,205])

    def test_scan_matches_its_own_pose(self):
        from collections import deque
        from typhon_mission.flight import Flight
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        case = SimpleNamespace(scans=deque(),poses=deque(),received={},now=lambda:2.)
        scan = LaserScan(ranges=[1.],range_min=.39)
        scan.header.stamp.sec = 2
        pose = Odometry()
        pose.pose.pose.position.x = 2.
        Flight.observe(case,pose)
        Flight.observe(case,scan)
        self.assertFalse(case.received)
        pose.header.stamp.sec = 2
        Flight.observe(case,pose)
        np.testing.assert_allclose(case.points,[[3.,0.]])
