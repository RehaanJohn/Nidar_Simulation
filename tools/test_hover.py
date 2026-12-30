"""Run exclusively in the headless isolated test world."""
import os
import rclpy
from sar_check import check
from typhon_mission.flight import Flight

if __name__ == '__main__':
    if os.environ.get('SAR_MODE') != 'test' or os.environ.get('SAR_INSTANCE') != '8':
        raise SystemExit('Test instance required')
    check()
    rclpy.init()
    node = Flight()
    start = node.now()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=.2)
        if not start:
            start = node.now()
        if node.now()-start > 60:
            raise SystemExit('Flight timeout')
    if node.phase != 'LANDED':
        raise SystemExit('Hover test failed')
