import unittest
from unittest.mock import Mock

from px4_msgs.msg import VehicleStatus
from typhon_explore.smart_explorer import SmartExplorer, FlightStopped


class FlightStopTest(unittest.TestCase):
    def setUp(self):
        self.node = SmartExplorer.__new__(SmartExplorer)
        self.node.monitoring = True
        self.node.abort_reason = None
        self.node.cmd = Mock()
        self.node.active_goal = Mock()
        self.good = VehicleStatus(arming_state=2, nav_state=14)
        self.node.on_status(self.good)

    def test_failure_latches_even_after_status_recovers(self):
        for key, value in [('arming_state', 1), ('nav_state', 4),
                           ('failsafe', True), ('failure_detector_status', 1)]:
            with self.subTest(key=key):
                self.node.abort_reason = None
                bad = VehicleStatus(arming_state=2, nav_state=14)
                setattr(bad, key, value)
                self.node.on_status(bad)
                self.node.on_status(self.good)
                with self.assertRaises(FlightStopped):
                    self.node.escape()
                with self.assertRaises(FlightStopped):
                    self.node.drive({})
                self.node.cmd.publish.assert_not_called()

    def test_stale_status_and_cancel(self):
        self.node.check_flight()
        self.node.status_at -= 3
        with self.assertRaises(FlightStopped):
            self.node.pause(0)
        goal = self.node.active_goal
        self.node.stop_motion()
        goal.cancel_goal_async.assert_called_once()
        self.assertEqual(self.node.cmd.publish.call_args.args[0].linear.x, 0)

    def test_inverted_before_px4_failsafe(self):
        from nav_msgs.msg import Odometry
        msg = Odometry()
        msg.pose.pose.orientation.x = 1.0
        self.node.on_odom(msg)
        with self.assertRaises(FlightStopped):
            self.node.check_flight()
