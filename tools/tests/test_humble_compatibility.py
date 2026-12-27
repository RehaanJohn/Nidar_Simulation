"""Compatibility checks against actual Humble interfaces and plugin exports."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[2]


class Compatibility(unittest.TestCase):
    def test_configured_plugins_are_exported(self):
        from ament_index_python.packages import get_package_share_directory
        cfg = yaml.safe_load((ROOT/'src/garudanex_navigation/config/nav2_uav.yaml').read_text())
        exported = set()
        for package in ['nav2_mppi_controller', 'nav2_navfn_planner', 'nav2_behaviors',
                        'nav2_controller', 'nav2_smoother', 'nav2_waypoint_follower', 'nav2_costmap_2d']:
            for path in Path(get_package_share_directory(package)).glob('*.xml'):
                for cls in ET.parse(path).getroot().iter('class'):
                    exported.add(cls.get('name', cls.get('type')))
        def check(value):
            if isinstance(value, dict):
                if 'plugin' in value:
                    self.assertIn(value['plugin'], exported)
                for child in value.values():check(child)
            elif isinstance(value, list):
                for child in value:check(child)
        check(cfg)

    def test_waypoint_result_without_error_code(self):
        from action_msgs.msg import GoalStatus
        from nav2_msgs.action import NavigateToPose
        self.assertFalse(hasattr(NavigateToPose.Result(), 'error_code'))
        path = ROOT/'src/garudanex_mission/garudanex_mission/mission_executor.py'
        spec = importlib.util.spec_from_file_location('mission_executor', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        for status, expected in [(GoalStatus.STATUS_SUCCEEDED, True),
                                 (GoalStatus.STATUS_ABORTED, False),
                                 (GoalStatus.STATUS_CANCELED, False)]:
            node = Mock()
            node.timeout = 10
            result = SimpleNamespace(status=status, result=NavigateToPose.Result())
            future = Mock();future.done.return_value = True;future.result.return_value = result
            handle = Mock();handle.accepted = True;handle.get_result_async.return_value = future
            sent = Mock();sent.done.return_value = True;sent.result.return_value = handle
            node.nav.send_goal_async.return_value = sent
            ok, detail = module.MissionExecutor.goto(node, {'x': 1, 'y': 2})
            self.assertEqual(ok, expected)
            self.assertEqual(detail, f'status={status}')

    def test_sensor_geometry_and_fortress_systems(self):
        model = ET.parse(ROOT/'src/garudanex_sim/models/lidar_2d_v2/model.sdf')
        sensor = model.find('.//sensor')
        self.assertEqual(sensor.findtext('ray/scan/vertical/samples'), '16')
        self.assertEqual(sensor.findtext('pose'), '0 0 0.055 0 0 0')
        for world in (ROOT/'src/garudanex_sim/worlds').glob('*.sdf'):
            doc = ET.parse(world)
            names = {p.get('name') for p in doc.findall('world/plugin')}
            for system in ['Physics', 'UserCommands', 'Imu', 'Sensors']:
                self.assertIn('ignition::gazebo::systems::'+system, names)


if __name__ == '__main__':
    unittest.main()
