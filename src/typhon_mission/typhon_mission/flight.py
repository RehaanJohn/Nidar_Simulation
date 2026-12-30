"""Velocity controller exclusively for the private PX4 SITL instances."""
from collections import deque
import math
import os
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as sensor
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from px4_msgs.msg import (VehicleStatus, VehicleAttitude, VehicleLocalPosition,
                          OffboardControlMode, TrajectorySetpoint, VehicleCommand)
from typhon_localization.registration import rays, rotation
from .fence import guard


def wrap(v):
    return math.atan2(math.sin(v), math.cos(v))


class Flight(Node):
    def __init__(self):
        super().__init__('airmouse_flight')
        self.instance = int(os.environ['SAR_INSTANCE'])
        if (self.instance, os.environ['ROS_DOMAIN_ID']) not in {(8, '104'), (9, '105')}:
            raise RuntimeError('Require a private AirMouse simulation')
        self.xy = self.status = self.local = self.att = self.points = None
        self.received = {}
        self.scans = deque(maxlen=5)
        self.poses = deque(maxlen=5)
        self.phase = 'WAIT'
        self.since = self.start = self.last_cmd = 0.
        self.v = np.zeros(2)
        self.yaw_rate = 0.
        self.done = False
        for name, cls in [('vehicle_status', VehicleStatus), ('vehicle_attitude', VehicleAttitude),
                          ('vehicle_local_position', VehicleLocalPosition)]:
            self.create_subscription(cls, '/fmu/out/'+name, self.observe, sensor)
        self.create_subscription(Odometry, '/odom', self.observe, sensor)
        self.create_subscription(LaserScan, '/scan', self.observe, sensor)
        self.mode = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.sp = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.commands = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
        self.create_timer(.05, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def observe(self, m):
        # /odom is produced from this exact scan. Using the previous pose
        # while yawing smears wall tips and can close narrow passages.
        if isinstance(m, LaserScan):
            self.scans.append(m)
        elif isinstance(m, Odometry):
            self.poses.append(m)
        if isinstance(m,(LaserScan,Odometry)):
            for scan in reversed(self.scans):
                pose = next((p for p in reversed(self.poses)
                             if p.header.stamp == scan.header.stamp),None)
                if pose is not None:
                    self.scans.clear()
                    self.poses.clear()
                    self.received[LaserScan] = self.now()
                    m = pose
                    break
            else:
                return
        self.received[type(m)] = self.now()
        if isinstance(m, VehicleStatus):
            self.status = m
        elif isinstance(m, VehicleLocalPosition):
            self.local = m
        elif isinstance(m, VehicleAttitude):
            self.att = m
        elif isinstance(m, Odometry):
            p = m.pose.pose
            self.xy = np.array([p.position.x, p.position.y])
            self.z = p.position.z
            self.yaw = 2*math.atan2(p.orientation.z,p.orientation.w)
            vel = m.twist.twist.linear
            self.velocity = np.array([vel.x, vel.y]) @ rotation(self.yaw)
            self.points = rays(scan) @ rotation(self.yaw)+self.xy

    def phase_to(self, phase):
        self.phase = phase
        self.since = self.now()
        self.v[:] = 0.
        self.yaw_rate = 0.
        self.get_logger().info(f'{phase} at {self.xy}, z={self.z:.2f}')

    def command(self, code, p1=0., p2=0.):
        if self.now()-self.last_cmd < 1.:
            return
        self.last_cmd = self.now()
        self.commands.publish(VehicleCommand(timestamp=self.local.timestamp, command=code,
            param1=float(p1), param2=float(p2), target_system=self.instance+1,
            target_component=1, source_system=245, source_component=191, from_external=True))

    def move(self, goal, speed, transit=False, heading=None):
        delta = np.asarray(goal)-self.xy
        dist = np.linalg.norm(delta)
        request = delta*min(1.1, speed/max(dist,.001))-.25*self.velocity
        self.v = guard(self.xy, request, self.velocity, self.points, transit)
        self.yaw_rate = 0. if heading is None else float(np.clip(wrap(heading-self.yaw),-.45,.45))
        return dist

    def mission(self):
        if self.phase == 'HOVER' and self.now()-self.since > 4:
            self.phase_to('LAND')

    def tick(self):
        t = self.now()
        s = self.status
        if self.done or s is None or s.system_id != self.instance+1:
            return
        fresh = (self.points is not None and len(self.points)>20 and self.att is not None
                 and self.local is not None and self.local.xy_valid and self.local.z_valid
                 and len(self.received)==5 and all(t-v < (1.5 if k is VehicleStatus else .45)
                                                  for k,v in self.received.items()))
        armed = s.arming_state == s.ARMING_STATE_ARMED
        if self.phase == 'WAIT':
            if not fresh or t<2 or armed or np.linalg.norm(self.xy)>.1 or self.z>.35:
                return
            self.phase_to('PRESTREAM')
            self.start = t
        age = t-self.since
        if self.phase == 'LAND':
            if not armed:
                self.phase_to('LANDED' if self.z < .35 and np.linalg.norm(self.xy)<.25 else 'ABORT')
                self.done = True
            elif s.nav_state != s.NAVIGATION_STATE_AUTO_LAND:
                self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            return
        if (not fresh or s.failsafe or s.failure_detector_status or
                sum(float(a)**2 for a in self.att.q[1:3]) > .25 or
                (self.phase != 'PRESTREAM' and (not armed or s.nav_state != 14))):
            self.phase_to('ABORT')
            self.done = True
            return
        if self.phase == 'PRESTREAM':
            if age > 20:
                self.phase_to('ABORT')
                self.done = True
                return
            if age > 2 and s.nav_state != 14:
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,1,6)
            elif s.nav_state == 14 and not armed and s.pre_flight_checks_pass:
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,1)
            if armed and s.nav_state == 14:
                self.phase_to('CLIMB')
        elif self.phase == 'CLIMB':
            self.move([0.,0.],.10,True,math.pi/2)
            if abs(self.z-1.5)<.07:
                self.phase_to('HOVER')
        else:
            self.mission()
        # ENU -> body FLU -> PX4 NED using its current magnetic heading.
        body = self.v @ rotation(-self.yaw)
        ned = np.array([body[0],-body[1]]) @ rotation(self.local.heading)
        vz = np.clip((self.z-1.5)*1.2,-.55,.45) if armed else 0.
        stamp = self.local.timestamp
        self.mode.publish(OffboardControlMode(timestamp=stamp, velocity=True))
        self.sp.publish(TrajectorySetpoint(timestamp=stamp, position=[math.nan]*3,
            velocity=[float(ned[0]),float(ned[1]),float(vz)], acceleration=[math.nan]*3,
            jerk=[math.nan]*3, yaw=math.nan, yawspeed=-self.yaw_rate))
