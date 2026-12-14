"""Drive the stock indoor sim around an odometry waypoint loop."""

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

from .ros_scan import pose2, spin


WAYPOINTS = ((1.4, 0), (1.4, 1.4), (-1.4, 1.4), (-1.4, -1.4),
             (1.4, -1.4), (1.4, 0), (0, 0))


class DriveDemo(Node):
    def __init__(self):
        super().__init__('indoor_drive_demo')
        self._odom = self._scan = None
        self._goal = 0
        self._commands = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self._receive_odom, 10)
        self.create_subscription(LaserScan, 'scan', self._receive_scan, qos_profile_sensor_data)
        self._timer = self.create_timer(0.1, self._step)

    def _receive_odom(self, msg):
        self._odom = msg

    def _receive_scan(self, msg):
        self._scan = msg

    def _step(self):
        command = Twist()
        now = self.get_clock().now().nanoseconds
        for msg in (self._odom, self._scan):
            if msg is None or not 0 <= now - Time.from_msg(msg.header.stamp).nanoseconds < 500_000_000:
                self._commands.publish(command)
                return

        pose = pose2(self._odom.pose.pose.position, self._odom.pose.pose.orientation)
        x, y = WAYPOINTS[self._goal]
        dx, dy = x - pose.x, y - pose.y
        distance = math.hypot(dx, dy)
        if distance < 0.15:
            self._goal += 1
            self._commands.publish(command)
            self.get_logger().info(f'Waypoint {self._goal}/{len(WAYPOINTS)} reached')
            if self._goal == len(WAYPOINTS):
                self._timer.cancel()
            return

        error = math.atan2(dy, dx) - pose.yaw
        error = math.atan2(math.sin(error), math.cos(error))
        command.angular.z = max(-0.9, min(0.9, 2 * error))
        if abs(error) < 0.35:
            scan = self._scan
            front = [r for i, r in enumerate(scan.ranges)
                     if abs(scan.angle_min + i * scan.angle_increment) < 0.45
                     and (math.isfinite(r) and r >= scan.range_min or r == math.inf)]
            if front and min(front) > 0.45:
                command.linear.x = min(0.55, distance)
            else:
                self.get_logger().warning('Demo paused: front of robot is blocked or unobserved',
                                          throttle_duration_sec=5.0)
        self._commands.publish(command)


def main():
    spin(DriveDemo)
