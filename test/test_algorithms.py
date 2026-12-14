import math

import numpy as np
import pytest

from robot_lidar_sim.geometry import Pose2, ScanFrame
from robot_lidar_sim.grid import Grid, OccupancyMapper, ScanMatcher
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
    mapper = OccupancyMapper(resolution=1.0, width=6, height=6, origin=Pose2(-3, -3))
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


def test_corridor_grid_covers_far_endpoint_and_preserves_window_alignment():
    slam = SlamAlgorithm(resolution=0.08, width=1600, height=400, origin=Pose2(-14, -14))
    observation = frame([2.0], odom=Pose2(100.0, 12.0), angle_min=math.pi / 2)
    grid = slam.update(observation).updated_map
    assert grid.cells.shape == (400, 1600)
    endpoint = np.array([100.0, 14.0])
    near_x, near_y = grid.indices(endpoint)
    assert grid.cells[near_y, near_x] == 100
    window = grid.window(100.0, 12.0, 9.0)
    # Test with a point strictly inside the same occupied cell, not a boundary.
    point = grid.origin.apply((np.array([near_x, near_y]) + 0.5) * grid.resolution)
    crop_x, crop_y = window.indices(point)
    assert window.cells[crop_y, crop_x] == 100
    assert window.cells.size < grid.cells.size


def test_local_match_window_keeps_full_grid_result():
    cells = np.zeros((400, 1600), dtype=np.int8)
    grid = Grid(0.08, Pose2(-14, -14), cells)
    hits = np.column_stack((np.linspace(-2, 2, 50), np.full(50, 2.4)))
    truth = Pose2(90.0, 0)
    x, y = grid.indices(truth.apply(hits)).T
    cells[y, x] = 100
    prediction = Pose2(90.1, 0.09)
    full = ScanMatcher(grid).match(prediction, hits, 0.12, 0.10)
    local = ScanMatcher(grid.window(90.1, 0.09, 9)).match(prediction, hits, 0.12, 0.10)
    assert (local.x, local.y, local.yaw) == pytest.approx((full.x, full.y, full.yaw))
    assert abs(local.y) < abs(prediction.y)


def test_invalid_map_bounds_fail_early():
    with pytest.raises(ValueError):
        OccupancyMapper(width=10_000, height=10_000)
    with pytest.raises(ValueError):
        OccupancyMapper(resolution=0.0)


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
