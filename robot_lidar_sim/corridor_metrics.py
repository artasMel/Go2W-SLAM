"""Compare scan-time SLAM and wheel odometry to independent Gazebo ground truth."""

import argparse
import math
import time
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import UInt32
from tf2_ros import Buffer, TransformException, TransformListener

from .corridor_route import CORRIDOR_WAYPOINTS
from .ros_scan import MAP_QOS, pose2


def distance(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)


class CorridorMetrics(Node):
    def __init__(self):
        super().__init__('corridor_metrics')
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._pending = deque(maxlen=20)
        self._last_stamp = None
        self._previous = None
        self._samples = 0
        self._sum_squares = [0.0, 0.0]
        self._max_error = [0.0, 0.0]
        self._start = self._entry = self._final = None
        self._east_turn = self._west_turn = self._reentered = False
        self.path_m = 0.0
        self.max_x = 0.0
        self.waypoint = self._reported = 0
        self._next_report = 20.0
        self.create_subscription(Odometry, 'evaluation/ground_truth', self._truth, 10)
        self.create_subscription(UInt32, 'demo_waypoint', self._progress, MAP_QOS)

    def _truth(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        if self._last_stamp is not None and (stamp - self._last_stamp).nanoseconds < 200_000_000:
            return
        self._last_stamp = stamp
        pose = pose2(msg.pose.pose.position, msg.pose.pose.orientation)
        self._start = self._start or pose
        if self._previous is not None:
            self.path_m += distance(pose, self._previous)
        self._previous = pose
        self.max_x = max(self.max_x, pose.x)
        if pose.x >= 97 and pose.y >= 9.2:
            self._east_turn = True
        if self._east_turn and pose.x <= 73 and pose.y >= 9.2:
            self._west_turn = True
        if self._west_turn and 67 < pose.x < 73 and abs(pose.y) < 2.4:
            self._reentered = True
        self._pending.append((stamp, pose, self.waypoint, self.path_m))

    def _progress(self, msg):
        self.waypoint = msg.data

    def collect(self):
        while self._pending:
            stamp, truth, waypoint, path_m = self._pending[0]
            try:
                estimates = []
                for frame in ('odom', 'map'):
                    tf = self._tf.lookup_transform(frame, 'base_link', stamp).transform
                    estimates.append(pose2(tf.translation, tf.rotation))
            except TransformException:
                if (self._last_stamp - stamp).nanoseconds < 1_000_000_000:
                    return
                self._pending.popleft()
                continue
            self._pending.popleft()
            self._samples += 1
            errors = [distance(pose, truth) for pose in estimates]
            for i, err in enumerate(errors):
                self._sum_squares[i] += err ** 2
                self._max_error[i] = max(self._max_error[i], err)

            if waypoint > self._reported:
                self._reported = waypoint
                if waypoint == 1:
                    self._entry = (truth, *estimates)
                if waypoint == len(CORRIDOR_WAYPOINTS):
                    self._final = (truth, *estimates)
                self._log(f'waypoint={waypoint}', truth, errors, path_m)
            elif path_m >= self._next_report:
                self._next_report += 20
                self._log('progress', truth, errors, path_m)

    def _log(self, label, truth, errors, path_m):
        print(f'{label}: distance={path_m:.2f} m, truth=({truth.x:.2f}, {truth.y:.2f}) m, '
              f'wheel error={errors[0]:.2f} m, SLAM error={errors[1]:.2f} m', flush=True)

    def summary(self):
        finished = self._final is not None and self._reentered and self._entry is not None
        started_at_spawn = self._start is not None and math.hypot(self._start.x, self._start.y) < 0.5
        print(f'Route: {"loop traversed" if finished else "partial/unverified loop"}; '
              f'started at spawn={started_at_spawn}; waypoints={self.waypoint}/{len(CORRIDOR_WAYPOINTS)}; '
              f'ground-truth distance={self.path_m:.2f} m; farthest x={self.max_x:.2f} m')
        if self._samples:
            for i, name in enumerate(('Wheel odometry', 'SLAM')):
                rmse = math.sqrt(self._sum_squares[i] / self._samples)
                print(f'{name}: XY RMSE={rmse:.2f} m, max={self._max_error[i]:.2f} m '
                      f'({self._samples} stamp-matched samples)')
        if self._entry and self._final:
            for name, a, b in zip(('ground truth', 'wheel odometry', 'SLAM'), self._entry, self._final):
                print(f'Loop entry-to-return separation ({name}): {distance(a, b):.2f} m')
        return finished and started_at_spawn

    @property
    def done(self):
        return self._final is not None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=300.0, help='Wall timeout in seconds')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = CorridorMetrics()
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and not node.done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            node.collect()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        success = node.summary()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if success else 1
