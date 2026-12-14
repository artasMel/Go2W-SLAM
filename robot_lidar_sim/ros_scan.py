"""ROS adapters: synchronize scans with TF and publish planar estimates."""

import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from .geometry import Pose2, ScanFrame


MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def pose2(position, orientation):
    q = orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return Pose2(position.x, position.y, yaw)


def set_pose2(pose, estimate):
    pose.position.x, pose.position.y = estimate.x, estimate.y
    pose.orientation.z = math.sin(estimate.yaw / 2)
    pose.orientation.w = math.cos(estimate.yaw / 2)


class ScanNode(Node):
    """Wait briefly for stamped TF without blocking the ROS executor."""

    def __init__(self, name):
        super().__init__(name)
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.tf = Buffer(node=self)
        self._tf_listener = TransformListener(self.tf, self)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._scans = deque(maxlen=10)
        self.create_subscription(LaserScan, 'scan', self._queue_scan, qos_profile_sensor_data)
        self.create_timer(0.025, self._consume)

    def _queue_scan(self, msg):
        self._scans.append(msg)

    def lookup(self, parent, child, stamp):
        transform = self.tf.lookup_transform(parent, child, stamp).transform
        return pose2(transform.translation, transform.rotation)

    def _consume(self):
        while self._scans:
            msg = self._scans[0]
            stamp = Time.from_msg(msg.header.stamp)
            if not msg.header.frame_id or not (0 <= msg.range_min < msg.range_max):
                self._scans.popleft()
                continue
            try:
                odom_from_base = self.lookup(self.odom_frame, self.base_frame, stamp)
                base_from_laser = self.lookup(self.base_frame, msg.header.frame_id, stamp)
            except TransformException:
                if self.get_clock().now().nanoseconds - stamp.nanoseconds < 500_000_000:
                    return
                self.get_logger().warning('Dropping scan: missing TF at scan stamp',
                                          throttle_duration_sec=5.0)
                self._scans.popleft()
                continue

            self._scans.popleft()
            frame = ScanFrame(odom_from_base, base_from_laser, msg.angle_min,
                              msg.angle_increment, msg.range_min, msg.range_max,
                              np.asarray(msg.ranges))
            self.process_scan(frame, msg.header.stamp)

    def publish_map_tf(self, estimate, odom_from_base, stamp):
        transform = estimate @ odom_from_base.inverse()
        msg = TransformStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.odom_frame
        msg.transform.translation.x = transform.x
        msg.transform.translation.y = transform.y
        msg.transform.rotation.z = math.sin(transform.yaw / 2)
        msg.transform.rotation.w = math.cos(transform.yaw / 2)
        self._tf_broadcaster.sendTransform(msg)

    def process_scan(self, frame, stamp):
        raise NotImplementedError


def spin(node_type):
    rclpy.init()
    node = node_type()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
