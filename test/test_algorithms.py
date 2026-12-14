import math

import numpy as np
import pytest

from robot_lidar_sim.geometry import Pose2, ScanFrame
from robot_lidar_sim.grid import Grid, OccupancyMapper
from robot_lidar_sim.localization_algorithm import LocalizationAlgorithm
from robot_lidar_sim.slam_algorithm import SlamAlgorithm


def frame(ranges, odom=Pose2(), mount=Pose2(), angle_min=0.0, increment=0.0):
    return ScanFrame(odom, mount, angle_min, increment, 0.1, 8.0, np.asarray(ranges))


def test_pose_transform_composition():
    a = Pose2(2, 0, math.pi / 2)
    b = Pose2(1, 0, -math.pi / 4)
    combined = a @ b
    assert (combined.x, combined.y, combined.yaw) == pytest.approx((2, 1, math.pi / 4))
    assert (combined.inverse() @ combined).apply(np.array([[1, 2]])) == pytest.approx(
        np.array([[1, 2]])
    )


def test_invalid_ranges_are_not_carved_and_no_returns_are_free():
    rays, hits = frame([float('nan'), 0.01, float('-inf'), 1.0, 8.0, float('inf'), 9]).rays()
    assert rays[:, 0].tolist() == [1, 8, 8]
    assert hits.tolist() == [True, False, False]


def test_map_integration_clips_free_rays_and_prefers_hit():
    mapper = OccupancyMapper(resolution=1.0, size=6)
    mapper.integrate(Pose2(), np.array([[1.1, 0.0], [9.0, 0.0]]), np.array([True, False]))
    assert mapper.grid.cells[3].tolist() == [-1, -1, -1, 0, 100, 0]
    assert (mapper.grid.cells[2] == -1).all()


def test_slam_maps_in_the_laser_mount_frame_and_updates_on_motion():
    slam = SlamAlgorithm()
    observation = frame([1.0], mount=Pose2(0.25, 0.5, math.pi / 2))
    first = slam.update(observation)
    x, y = first.updated_map.indices(np.array([0.25, 1.5]))
    assert first.updated_map.cells[y, x] == 100
    assert slam.update(observation).updated_map is None
    assert slam.update(frame([1.0], odom=Pose2(0.2))).updated_map is not None


def test_localization_corrects_seed_against_fixed_map():
    loc = LocalizationAlgorithm()
    # A corner observed by a wide fan of beams provides translation constraints.
    angles = np.linspace(0.02, math.pi / 2 - 0.02, 181)
    ranges = np.minimum(2.0 / np.cos(angles), 1.5 / np.sin(angles))
    observation = frame(ranges, angle_min=angles[0], increment=angles[1] - angles[0])
    cells = np.zeros((120, 120), dtype=np.int8)
    grid = Grid(0.05, Pose2(-3, -3), cells)
    endpoints, _ = observation.rays()
    x, y = grid.indices(endpoints).T
    cells[y, x] = 100
    assert loc.update(observation) is None
    loc.set_map(grid)
    assert loc.update(observation) is None
    loc.reset(Pose2(-0.15, 0.15), Pose2())
    estimate = loc.update(observation)
    assert math.hypot(estimate.x, estimate.y) < 0.08
    assert np.array_equal(cells, grid.cells)
    loc.set_map(grid)
    assert loc.update(observation) is None
