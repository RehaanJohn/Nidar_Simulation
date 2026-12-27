#!/usr/bin/env python3
"""Bounded readiness gates: clock-gz, sensors, flight, navigation."""
import argparse
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('gate', choices=['clock-gz', 'sensors', 'flight', 'navigation'])
    parser.add_argument('--timeout', type=float, default=60)
    args = parser.parse_args()
    deadline = time.monotonic() + args.timeout
    if args.gate == 'clock-gz':
        while time.monotonic() < deadline:
            try:
                result = subprocess.run(['ign', 'topic', '-l'], capture_output=True, text=True, timeout=5)
            except subprocess.TimeoutExpired:
                continue
            if '/clock' in result.stdout.splitlines():
                return
            time.sleep(0.5)
        raise SystemExit('Fortress /clock missing; inspect the PX4 pane')

    import rclpy
    import tf2_ros
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan, PointCloud2
    from rosgraph_msgs.msg import Clock
    from px4_msgs.msg import VehicleStatus
    from rclpy.qos import qos_profile_sensor_data
    from lifecycle_msgs.srv import GetState

    rclpy.init()
    node = rclpy.create_node('garudanex_readiness')
    buf = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buf, node)
    seen = {}
    def receive(key):
        def callback(message):
            if key == '/clock' and key in seen and seen[key][1].clock == message.clock:
                return
            seen[key] = (time.monotonic(), message)
        return callback
    for topic, cls in [('/clock', Clock), ('/scan', LaserScan),
                       ('/points_raw', PointCloud2), ('/odom', Odometry),
                       ('/fmu/out/vehicle_status', VehicleStatus)]:
        node.create_subscription(cls, topic, receive(topic), qos_profile_sensor_data)
    required = ['/clock', '/scan', '/points_raw', '/odom']
    lifecycle = []
    if args.gate == 'navigation':
        lifecycle += ['controller_server', 'planner_server', 'bt_navigator',
                      'smoother_server', 'behavior_server', 'waypoint_follower',
                      'velocity_smoother', 'collision_monitor']
    clients = {name: node.create_client(GetState, f'/{name}/get_state') for name in lifecycle}
    active, pending = set(), {}
    problem = 'waiting for sensor data'
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            missing = [key for key in required if key not in seen or now-seen[key][0] > 3]
            if missing:
                problem = 'missing/stale data: ' + ', '.join(missing)
                continue
            if node.count_publishers('/scan') != 1:
                problem = '/scan must have exactly one publisher'
                continue
            try:
                transform = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
                clock = seen['/clock'][1].clock
                age = clock.sec + clock.nanosec / 1e9 - (transform.header.stamp.sec + transform.header.stamp.nanosec / 1e9)
                if abs(age) > 3:
                    raise ValueError('stale TF')
            except Exception:
                problem = 'missing map -> base_footprint TF'
                continue
            for name, client in clients.items():
                if name in active:
                    continue
                if name in pending and pending[name].done():
                    result = pending.pop(name).result()
                    if result and result.current_state.id == 3:
                        active.add(name)
                if name not in pending and client.service_is_ready() and name not in active:
                    pending[name] = client.call_async(GetState.Request())
            if len(active) != len(clients):
                problem = 'inactive lifecycle nodes: ' + ', '.join(set(clients)-active)
                continue
            if args.gate == 'flight':
                status = seen.get('/fmu/out/vehicle_status')
                if not status or now-status[0] > 3 or status[1].arming_state != 2 or status[1].nav_state != 14:
                    problem = 'PX4 must be armed and offboard'
                    continue
                altitude = seen['/odom'][1].pose.pose.position.z
                if abs(altitude-1.5) > .25:
                    problem = f'altitude {altitude:.2f} m; expected 1.5 m'
                    continue
            print(f'{args.gate}: ready')
            return
        raise SystemExit(f'{args.gate}: timed out: {problem}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
