"""Cross-package checks for the one metre AirMouse corridors."""
from pathlib import Path
import math
import re
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[2] / 'src'


class AirMouseClearance(unittest.TestCase):
    def test_scan_includes_stop_band(self):
        nav = yaml.safe_load((ROOT/'typhon_navigation/config/nav2_uav.yaml').read_text())
        monitor = nav['collision_monitor']['ros__parameters']
        self.assertIn('RotorStop', monitor['polygons'])
        stop = monitor['RotorStop']
        self.assertEqual(stop['action_type'], 'stop')
        perception = (ROOT/'typhon_sim/launch/perception_3d.launch.py').read_text()
        cutoff = float(re.search(r"'range_min': ([.0-9]+)", perception)[1])
        sweep = math.hypot(.174, .174) + .27923 / 2
        self.assertLess(sweep, cutoff)
        for name in ('local_costmap', 'global_costmap'):
            layer = nav[name][name]['ros__parameters']
            self.assertLess(cutoff, layer['robot_radius'])
            self.assertLess(layer['robot_radius'], stop['radius'])
            self.assertLess(layer['robot_radius'] + layer.get('footprint_padding', .01), .5)
        self.assertLess(stop['radius'], .5)

    def test_costmap_resize(self):
        from nav_msgs.msg import MapMetaData
        from typhon_explore.smart_explorer import SmartExplorer
        node = SmartExplorer.__new__(SmartExplorer)
        node.costmap_info = None
        self.assertFalse(node.in_costmap((1., 1.)))
        info = MapMetaData(width=363, height=431, resolution=0.05)
        node.costmap_info = info
        self.assertFalse(node.in_costmap((12., 22.7)))
        self.assertFalse(node.in_costmap((12., 21.5)))
        info.height = 500
        self.assertTrue(node.in_costmap((12., 22.7)))

    def test_one_metre_opening(self):
        import numpy as np
        from typhon_explore.smart_explorer import SmartExplorer
        node = SmartExplorer.__new__(SmartExplorer)
        node.clear, node.minc, node.R = .45, 1, 8.
        grid = np.zeros((60, 21), dtype=np.int8)
        grid[40:] = -1
        grid[:, [0, 20]] = 100
        node.snap = lambda: (grid, .05, -0.525, -1.)
        goals, _ = node.frontiers()
        self.assertEqual(len(goals), 1)
        self.assertLessEqual(abs(goals[0]['p'][0]), .051)
        self.assertAlmostEqual(goals[0]['p'][1], .975)
        self.assertEqual(node.gain_at((1., -30.)), 0)
