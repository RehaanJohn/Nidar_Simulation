"""AirMouse local ENU frame, origin on pad, +Y points through entrance."""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as sensor
from px4_msgs.msg import SensorCombined, VehicleOdometry, VehicleAttitude, VehicleLocalPosition
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from .registration import Tracker, rays


class Localization(Node):
    def __init__(self):
        super().__init__('sar_localization')
        self.tracker = Tracker()
        self.gyro = self.last_gyro = 0.
        self.stamp = self.last = self.height_at = 0
        self.z = self.alignment = None
        self.baro = self.reference = None
        self.baro_at = self.floor_at = 0
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.altitude, sensor)
        self.up = 1.
        self.create_subscription(SensorCombined, '/fmu/out/sensor_combined', self.imu, sensor)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self.attitude, sensor)
        self.create_subscription(LaserScan, '/sar/height', self.range, sensor)
        self.create_subscription(LaserScan, '/scan', self.scan, sensor)
        self.ev = self.create_publisher(VehicleOdometry, '/fmu/in/vehicle_visual_odometry', 10)
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        self.tf = TransformBroadcaster(self)

    def imu(self, m):
        self.stamp = m.timestamp
        self.gyro -= float(m.gyro_rad[2])*m.gyro_integral_dt/1e6

    def attitude(self, m):
        w, x, y, z = m.q
        self.up = 1.-2.*float(x*x+y*y)
        if self.alignment is None and self.stamp:
            self.alignment = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))

    def altitude(self, m):
        if m.z_valid and math.isfinite(m.z):
            self.baro = -m.z
            self.baro_at = self.get_clock().now().nanoseconds

    def range(self, m):
        h = float(np.median(m.ranges))
        now = self.get_clock().now().nanoseconds
        if self.up <= .8:
            return
        measured = h*self.up+.08
        # A short beam on a raised object is not an instantaneous descent.
        # Coast on relative barometric height for at most two seconds.
        fresh = self.baro is not None and now-self.baro_at < 200000000
        expected = self.z
        if fresh and self.reference is not None:
            expected = self.baro+self.reference
        if .04 < h < 3 and (expected is None or abs(measured-expected)<.18):
            self.z = measured
            self.floor_at = self.height_at = now
            self.reference = measured-self.baro if fresh else None
        elif fresh and self.reference is not None and now-self.floor_at < 2000000000:
            self.z = expected
            self.height_at = now

    def scan(self, m):
        now = self.get_clock().now().nanoseconds
        if self.alignment is None or self.z is None or now-self.height_at > 300000000:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
        if t <= self.last or abs(now/1e9-t) > .4:
            return
        yaw = (self.tracker.heading if self.last else math.pi/2) + self.gyro-self.last_gyro
        result = self.tracker.match(rays(m), yaw, t-self.last)
        if result is None:
            return
        self.last, self.last_gyro = t, self.gyro
        (x, y), yaw = result
        # Only XY is fused into PX4. Barometric height and attitude stay independent.
        ev = VehicleOdometry()
        ev.timestamp = ev.timestamp_sample = self.stamp
        ev.pose_frame = ev.POSE_FRAME_NED
        c, s = math.cos(self.alignment), math.sin(self.alignment)
        ev.position = [float(c*y-s*x), float(s*y+c*x), -self.z]
        ev.position_variance = [.0025, .0025, .01]
        ev.velocity = ev.angular_velocity = [math.nan]*3
        ev.q = [math.nan]*4
        ev.quality = 100
        self.ev.publish(ev)
        msg = Odometry()
        msg.header.stamp = m.header.stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        pose = msg.pose.pose
        pose.position.x, pose.position.y, pose.position.z = float(x), float(y), self.z
        pose.orientation.w, pose.orientation.z = math.cos(yaw/2), math.sin(yaw/2)
        vx, vy = self.tracker.velocity
        msg.twist.twist.linear.x = float(vx*math.cos(yaw)+vy*math.sin(yaw))
        msg.twist.twist.linear.y = float(-vx*math.sin(yaw)+vy*math.cos(yaw))
        self.odom.publish(msg)
        for frame, z in [('base_footprint', 0.), ('base_link', self.z)]:
            tf = TransformStamped()
            tf.header = msg.header
            tf.child_frame_id = frame
            tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
            tf.transform.translation.z = z
            tf.transform.rotation = pose.orientation
            self.tf.sendTransform(tf)


def main():
    rclpy.init()
    rclpy.spin(Localization())


if __name__ == '__main__':
    main()
