import unittest
import numpy as np
from typhon_mission.search import Search, cell
from typhon_mission.fence import allowed


class Route(unittest.TestCase):
    def test_connected_return_avoids_exterior(self):
        s = Search()
        origin = np.array([0.,1.1])
        t = np.linspace(0., 2*np.pi,360)
        s.observe(origin,origin+np.column_stack([np.cos(t),np.sin(t)])*2.)
        route = s.plan(origin,0.)
        self.assertTrue(route)
        self.assertTrue(all(allowed(*p) for p in route))
        back = s.plan(route[-1],0.,origin)
        np.testing.assert_allclose(back[-1], origin, atol=.03)
        self.assertFalse(s.plan(origin,0.,np.array([0.,-.1])))

    def test_closed_door(self):
        s = Search()
        s.seen[:170,:100] = 1
        s.hits[120,:100] = 10
        self.assertFalse(s.plan(np.array([0.,1.1]),0.,np.array([0.,2.9])))

    def test_diagonal_passage_by_person(self):
        s = Search()
        s.seen[80:200,60:160] = 1
        s.hits[80:141,100] = 10
        y,x = np.ogrid[:680,:680]
        s.hits[(x-141)**2+(y-160)**2<=9.6**2] = 10
        s.hits[181,:] = 10
        s.people['H01'] = np.array([2.52,2.98])
        route = s.plan(np.array([1.,2.95]),0.,np.array([2.,2.]))
        self.assertTrue(route)
        self.assertGreater(min(np.linalg.norm(p-[2.525,3.]) for p in route),.62)

    def test_small_viewpoint_change_at_corner(self):
        s = Search()
        origin = np.array([1.,1.5])
        s.seen[99:102,80:93] = 1
        route = s.plan(origin,0.)
        self.assertTrue(route)
        self.assertLess(np.linalg.norm(route[-1]-origin),.4)
