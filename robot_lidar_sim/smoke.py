"""Verify the live Gazebo → ROS contract using wall-clock timeouts."""

import argparse
import math
import time
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from .ros_scan import MAP_QOS


class Smoke(Node):
    def __init__(self):
        super().__init__('lidar_sim_smoke')
        self.samples = {}
        self.scan_stamps = deque(maxlen=10)
        self.tf = Buffer()
        self._tf_listener = TransformListener(self.tf, self)
        for topic, cls, qos in (
            ('clock', Clock, qos_profile_sensor_data), ('scan', LaserScan, qos_profile_sensor_data),
            ('odom', Odometry, 10), ('map', OccupancyGrid, MAP_QOS),
            ('localization_pose', PoseStamped, 10),
        ):
            self.create_subscription(cls, topic, lambda msg, key=topic: self._record(key, msg), qos)
        self.commands = self.create_publisher(Twist, 'cmd_vel', 10)
        self.seed = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)

    def _record(self, key, msg):
        self.samples[key] = msg
        if key == 'scan':
            self.scan_stamps.append(Time.from_msg(msg.header.stamp))

    def wait(self, name, test, timeout, tick=lambda: None):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            tick()
            rclpy.spin_once(self, timeout_sec=0.1)
            if test():
                return
        raise RuntimeError(f'Timed out waiting for {name}; received {sorted(self.samples)}')

    def check_inputs(self, timeout):
        self.wait('/clock, /scan and /odom', lambda: {'clock', 'scan', 'odom'} <= self.samples.keys(),
                  timeout)
        start = Time.from_msg(self.samples['clock'].clock)
        self.wait('advancing simulation time',
                  lambda: Time.from_msg(self.samples['clock'].clock) > start, timeout)
        scan, odom = self.samples['scan'], self.samples['odom']
        if (scan.header.frame_id != 'laser' or len(scan.ranges) != 360
                or sum(math.isfinite(r) for r in scan.ranges) < 100
                or (odom.header.frame_id, odom.child_frame_id) != ('odom', 'base_link')):
            raise RuntimeError('Unexpected scan or odometry contract')
        print('PASS: advancing /clock, 360-beam /scan in laser, wheel /odom')

    def check_tf(self, target, timeout):
        self.wait(f'{target} ← laser TF at scan time',
                  lambda: any(self.tf.can_transform(target, 'laser', stamp)
                              for stamp in reversed(self.scan_stamps)), timeout)
        print(f'PASS: {target} ← laser TF at scan time')

    def check_map(self, timeout):
        self.wait('occupancy map', lambda: 'map' in self.samples, timeout)
        msg = self.samples['map']
        if (msg.header.frame_id != 'map' or len(msg.data) != msg.info.height * msg.info.width
                or not {-1, 0, 100}.issubset(msg.data)):
            raise RuntimeError('Expected an occupancy map with free, occupied and unknown cells')
        print(f'PASS: {msg.info.width} × {msg.info.height} occupancy map with free, occupied '
              'and unknown cells')

    def check_localization(self, timeout):
        self.wait('initial pose subscriber', lambda: self.seed.get_subscription_count(), timeout)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.orientation.w = 1.0
        self.wait('localized pose after a map-origin seed', lambda: 'localization_pose' in self.samples,
                  timeout, lambda: self.seed.publish(msg))
        pose = self.samples['localization_pose']
        if pose.header.frame_id != 'map' or math.hypot(pose.pose.position.x, pose.pose.position.y) > 0.4:
            raise RuntimeError('Expected localization near map origin when seeded at the demo spawn')
        print('PASS: /initialpose seed produced /localization_pose in map')

    def check_drive(self, mode, timeout):
        before = self.samples['odom'].pose.pose.position
        before_scan = tuple(self.samples['scan'].ranges)
        before_map = self.samples.get('map')
        before_pose = self.samples.get('localization_pose')
        cmd = Twist()
        cmd.linear.x = 0.22

        def moved():
            after = self.samples['odom'].pose.pose.position
            scan = self.samples['scan'].ranges
            localized = self.samples.get('localization_pose')
            map_update = self.samples.get('map')
            return (
                math.hypot(after.x - before.x, after.y - before.y) >= 0.28
                and sum(math.isfinite(a) and math.isfinite(b) and abs(a - b) > 0.12
                        for a, b in zip(before_scan, scan)) >= 15
                and (mode != 'slam' or map_update.header.stamp != before_map.header.stamp)
                and (mode != 'localization' or math.hypot(
                    localized.pose.position.x - before_pose.pose.position.x,
                    localized.pose.position.y - before_pose.pose.position.y) >= 0.16)
            )

        try:
            self.wait('drive response in odom, scans and estimator', moved, timeout,
                      lambda: self.commands.publish(cmd))
        finally:
            for _ in range(5):
                if rclpy.ok():
                    self.commands.publish(Twist())
                    rclpy.spin_once(self, timeout_sec=0.1)
        print(f'PASS: /cmd_vel changed wheel odometry and LiDAR returns ({mode})')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['slam', 'localization', 'sim'], default='slam')
    parser.add_argument('--drive', action='store_true', help='Move the robot; use at the stock spawn only')
    parser.add_argument('--timeout', type=float, default=30, help='Wall seconds per check')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Smoke()
    try:
        node.check_inputs(args.timeout)
        node.check_tf('odom', args.timeout)
        if args.mode != 'sim':
            node.check_map(args.timeout)
        if args.mode == 'localization':
            node.check_localization(args.timeout)
        if args.mode != 'sim':
            node.check_tf('map', args.timeout)
        if args.drive:
            node.check_drive(args.mode, args.timeout)
    except RuntimeError as err:
        print(f'FAIL: {err}')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
