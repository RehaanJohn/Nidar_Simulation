"""A repeatable GNSS-free pad, threshold, exit and landing test."""
import os
import math
import rclpy
from sar_check import check
from typhon_mission.flight import Flight


class Entry(Flight):
    def mission(self):
        if self.phase == 'HOVER':
            self.phase_to('ENTER')
        if self.phase == 'ENTER':
            if self.move([0., 1.10], .14, True, math.pi/2) < .045:
                self.phase_to('EXIT')
        elif self.phase == 'EXIT':
            if self.move([0., 0.], .14, True, math.pi/2) < .045:
                self.phase_to('LAND')
        if self.now()-self.since > 24:
            self.phase_to('ABORT')
            self.done = True


if __name__ == '__main__':
    if os.environ.get('SAR_MODE') != 'test' or os.environ.get('SAR_INSTANCE') != '8':
        raise SystemExit('Test instance required')
    check()
    rclpy.init()
    node = Entry()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=.2)
    if node.phase != 'LANDED':
        raise SystemExit('Entry test failed')
