"""Drive the selected simulation route using wheel odometry and a LiDAR guard."""

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt32

from .corridor_route import CORRIDOR_WAYPOINTS, CorridorRoute
from .ros_scan import MAP_QOS, pose2, spin


WAYPOINTS = ((1.4, 0), (1.4, 1.4), (-1.4, 1.4), (-1.4, -1.4),
             (1.4, -1.4), (1.4, 0), (0, 0))


class DriveDemo(Node):
    def __init__(self):
        super().__init__('indoor_drive_demo')
        route = self.declare_parameter('route', 'indoor').value
        if route not in ('indoor', 'corridor'):
            raise ValueError(f'Unknown demo route: {route}')
        self._corridor = CorridorRoute() if route == 'corridor' else None
        self._waypoints = CORRIDOR_WAYPOINTS if self._corridor is not None else WAYPOINTS
        self._odom = self._scan = None
        self._goal = 0
        self._commands = self.create_publisher(Twist, 'cmd_vel', 10)
        self._progress = self.create_publisher(UInt32, 'demo_waypoint', MAP_QOS)
        self.create_subscription(Odometry, 'odom', self._receive_odom, 10)
        self.create_subscription(LaserScan, 'scan', self._receive_scan, qos_profile_sensor_data)
        self._timer = self.create_timer(0.1, self._step)

    def _receive_odom(self, msg):
        self._odom = msg

    def _receive_scan(self, msg):
        self._scan = msg

    def _front_clear(self):
        scan = self._scan
        front = [r for i, r in enumerate(scan.ranges)
                 if abs(scan.angle_min + i * scan.angle_increment) < 0.45
                 and (math.isfinite(r) and r >= scan.range_min or r == math.inf)]
        if front and min(front) > 0.45:
            return True
        self.get_logger().warning('Demo paused: front of robot is blocked or unobserved',
                                  throttle_duration_sec=5.0)
        return False

    def _waypoint_reached(self):
        self._goal += 1
        self._progress.publish(UInt32(data=self._goal))
        self.get_logger().info(f'Waypoint {self._goal}/{len(self._waypoints)} reached')
        if self._goal == len(self._waypoints):
            self._timer.cancel()

    def _step(self):
        command = Twist()
        now = self.get_clock().now().nanoseconds
        for msg in (self._odom, self._scan):
            if msg is None or not 0 <= now - Time.from_msg(msg.header.stamp).nanoseconds < 500_000_000:
                self._commands.publish(command)
                return

        pose = pose2(self._odom.pose.pose.position, self._odom.pose.pose.orientation)
        if self._corridor is not None:
            command.linear.x, command.angular.z = self._corridor.step(
                pose, self._scan, self._front_clear())
            self._commands.publish(command)
            if self._corridor.leg > self._goal:
                self._waypoint_reached()
            return

        x, y = self._waypoints[self._goal]
        dx, dy = x - pose.x, y - pose.y
        distance = math.hypot(dx, dy)
        if distance < 0.15:
            self._commands.publish(command)
            self._waypoint_reached()
            return

        error = math.atan2(dy, dx) - pose.yaw
        error = math.atan2(math.sin(error), math.cos(error))
        command.angular.z = max(-0.9, min(0.9, 2 * error))
        if abs(error) < 0.35 and self._front_clear():
            command.linear.x = min(0.55, distance)
        self._commands.publish(command)


def main():
    spin(DriveDemo)
