"""Protect the facility configuration used in the original Humble benchmark."""
from pathlib import Path
import unittest
import yaml


class Baseline(unittest.TestCase):
    def test_facility(self):
        root = Path(__file__).resolve().parents[2] / 'src'
        def config(package):
            return yaml.safe_load((root / package / 'config/facility.yaml').read_text())
        nav = config('typhon_navigation')
        self.assertEqual(nav['controller_server']['ros__parameters']['FollowPath']['vx_max'], 1.3)
        self.assertEqual(nav['local_costmap']['local_costmap']['ros__parameters']['robot_radius'], .38)
        self.assertEqual(config('typhon_bridge')['typhon_cmd_vel_bridge']['ros__parameters']['max_xy_velocity'], 1.5)
