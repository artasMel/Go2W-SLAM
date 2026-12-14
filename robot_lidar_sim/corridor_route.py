"""Repeatable corridor route using only the stock scan and wheel odometry."""

import math
from statistics import median

from .geometry import Pose2


CORRIDOR_WAYPOINTS = ((70, 0), (100, 0), (100, 12), (70, 12), (70, 0))
_LEGS = tuple(math.dist(start, end)
              for start, end in zip(((0, 0), *CORRIDOR_WAYPOINTS), CORRIDOR_WAYPOINTS))


def _angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def wall_heading(scan):
    """Estimate the forward wall tangent in the robot frame, modulo pi."""
    points = []
    for i, r in enumerate(scan.ranges):
        angle = scan.angle_min + i * scan.angle_increment
        point = None
        if 0.65 < abs(angle) < 2.49 and scan.range_min <= r < scan.range_max:
            point = (r * math.cos(angle), r * math.sin(angle))
        points.append(point)

    headings = []
    for a, b in zip(points, points[6:]):
        if a is None or b is None:
            continue
        dx, dy = b[0] - a[0], b[1] - a[1]
        if 0.18 < math.hypot(dx, dy) < 1.8:
            angle = (math.atan2(dy, dx) + math.pi / 2) % math.pi - math.pi / 2
            if abs(angle) < 0.60:
                headings.append(angle)
    return median(headings) if len(headings) >= 8 else None


class CorridorRoute:
    """Count wheel distance per leg, making quarter turns and aligning to walls."""

    def __init__(self):
        self.leg = 0
        self._previous = None
        self._length = 0.0
        self._turn_to = None
        self._reference = None

    def step(self, pose: Pose2, scan, clear):
        if self._previous is None:
            self._reference = pose.yaw
        else:
            dx, dy = pose.x - self._previous.x, pose.y - self._previous.y
            self._length += math.hypot(dx, dy)
        self._previous = pose

        if self._turn_to is not None:
            error = _angle(self._turn_to - pose.yaw)
            if abs(error) > 0.10:
                self._length = 0.0
                return 0.0, max(-0.65, min(0.65, 2 * error))
            self._reference = pose.yaw
            self._turn_to = None
            self._length = 0.0

        remaining = _LEGS[self.leg] - self._length
        if remaining < 0.18:
            self.leg += 1
            self._length = 0.0
            if 2 <= self.leg < len(_LEGS):
                self._turn_to = pose.yaw + math.pi / 2
            return 0.0, 0.0

        error = wall_heading(scan)
        if error is None:
            error = _angle(self._reference - pose.yaw)
        else:
            self._reference = pose.yaw + error
        speed = min(1.0, remaining) if clear and abs(error) < 0.18 else 0.0
        return speed, max(-0.65, min(0.65, 2 * error))
