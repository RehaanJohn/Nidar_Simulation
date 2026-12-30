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
