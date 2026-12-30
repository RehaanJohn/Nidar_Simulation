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
