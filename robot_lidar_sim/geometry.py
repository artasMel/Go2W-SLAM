"""ROS-independent pose and observation types shared by the baselines."""

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Pose2:
    """Rigid planar transform: x, y (metres), yaw (radians)."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def apply(self, points):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return points @ np.array([[c, s], [-s, c]]) + [self.x, self.y]

    def __matmul__(self, other):
        x, y = self.apply(np.array([other.x, other.y]))
        yaw = self.yaw + other.yaw
        return Pose2(float(x), float(y), math.atan2(math.sin(yaw), math.cos(yaw)))

    def inverse(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose2(-c * self.x - s * self.y, s * self.x - c * self.y, -self.yaw)


@dataclass(frozen=True)
class ScanFrame:
    """One LaserScan and both TF transforms evaluated at its ROS timestamp."""

    odom_from_base: Pose2
    base_from_laser: Pose2
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: np.ndarray

    def rays(self, stride=1):
        """Return endpoints in laser frame, and whether each ray hit an obstacle."""
        values = self.ranges[::stride]
        angles = self.angle_min + np.arange(values.size) * stride * self.angle_increment
        hits = np.isfinite(values) & (values >= self.range_min) & (values < self.range_max)
        misses = np.isposinf(values) | (np.isfinite(values) & (values == self.range_max))
        keep = hits | misses
        distances = np.where(hits[keep], values[keep], self.range_max)
        return np.column_stack((distances * np.cos(angles[keep]),
                                distances * np.sin(angles[keep]))), hits[keep]
