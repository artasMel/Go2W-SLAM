import math
from types import SimpleNamespace

import numpy as np
import pytest

from robot_lidar_sim.corridor_route import CorridorRoute, wall_heading
from robot_lidar_sim.geometry import Pose2


def wall_scan(yaw):
    angles = np.linspace(-math.pi, math.pi, 360)
    ranges = 2.4 / np.maximum(np.abs(np.sin(angles + yaw)), 1.0e-9)
    ranges[ranges >= 8.0] = np.inf
    return SimpleNamespace(
        angle_min=angles[0], angle_increment=angles[1] - angles[0],
        ranges=ranges, range_min=0.08, range_max=8.0,
    )


def test_wall_alignment_recovers_heading_without_world_pose():
    assert wall_heading(wall_scan(0.23)) == pytest.approx(-0.23)
    assert wall_heading(wall_scan(-0.18)) == pytest.approx(0.18)


def test_corridor_controller_uses_distance_and_honors_front_guard():
    route = CorridorRoute()
    scan = wall_scan(0)
    speed, _ = route.step(Pose2(), scan, clear=False)
    assert speed == 0.0
    speed, angle = route.step(Pose2(), scan, clear=True)
    assert speed > 0.0 and abs(angle) < 0.01
    assert route.step(Pose2(70.0), scan, clear=True) == (0.0, 0.0)
    assert route.leg == 1
    assert route.step(Pose2(100.0), scan, clear=True) == (0.0, 0.0)
    linear, angular = route.step(Pose2(100.0), scan, clear=True)
    assert linear == 0.0 and angular > 0.0
