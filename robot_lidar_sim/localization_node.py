"""ROS 2 interface for a replaceable fixed-map localization implementation."""

import math

import numpy as np
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.time import Time
from tf2_ros import TransformException

from .grid import Grid
from .localization_algorithm import LocalizationAlgorithm
from .ros_scan import MAP_QOS, ScanNode, pose2, set_pose2, spin


class LocalizationNode(ScanNode):
    def __init__(self):
        super().__init__('lidar_localization')
        self._algorithm = LocalizationAlgorithm()
        self._has_map = False
        self._initial_pose = None
        self.create_subscription(OccupancyGrid, 'map', self._set_map, MAP_QOS)
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self._seed, 10)
        self._pose_pub = self.create_publisher(PoseStamped, 'localization_pose', 10)

    def _set_map(self, msg):
        w, h = msg.info.width, msg.info.height
        if (msg.header.frame_id != self.map_frame or not w or not h
                or not math.isfinite(msg.info.resolution) or msg.info.resolution <= 0
                or len(msg.data) != w * h):
            self.get_logger().warning('Ignoring invalid map or unexpected map frame')
            return
        origin = pose2(msg.info.origin.position, msg.info.origin.orientation)
        cells = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        self._algorithm.set_map(Grid(msg.info.resolution, origin, cells))
        self._has_map = True
        self.get_logger().info('Map loaded; publish /initialpose to start localization')

    def _seed(self, msg):
        if msg.header.frame_id != self.map_frame:
            self.get_logger().warning(f'Initial pose must be in {self.map_frame!r}')
            return
        pose = pose2(msg.pose.pose.position, msg.pose.pose.orientation)
        if not all(map(math.isfinite, (pose.x, pose.y, pose.yaw))):
            self.get_logger().warning('Ignoring a non-finite initial pose')
            return
        self._initial_pose = (pose, Time.from_msg(msg.header.stamp))

    def process_scan(self, frame, stamp):
        if not self._has_map:
            return
        if self._initial_pose is not None:
            pose, seed_stamp = self._initial_pose
            try:
                seed_odom = (self.lookup(self.odom_frame, self.base_frame, seed_stamp)
                             if seed_stamp.nanoseconds else frame.odom_from_base)
            except TransformException:
                if Time.from_msg(stamp).nanoseconds - seed_stamp.nanoseconds > 2_000_000_000:
                    self._initial_pose = None
                    self.get_logger().warning('Initial pose stamp unavailable in TF; reseed')
            else:
                self._algorithm.reset(pose, seed_odom)
                self._initial_pose = None

        estimate = self._algorithm.update(frame)
        if estimate is None:
            return
        self.publish_map_tf(estimate, frame.odom_from_base, stamp)
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        set_pose2(msg.pose, estimate)
        self._pose_pub.publish(msg)


def main():
    spin(LocalizationNode)
