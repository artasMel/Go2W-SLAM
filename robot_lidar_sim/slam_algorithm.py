"""Incremental planar scan-matching SLAM baseline (no loop closure)."""

import math
from dataclasses import dataclass

from .geometry import Pose2
from .grid import Grid, OccupancyMapper, ScanMatcher


@dataclass(frozen=True)
class SlamEstimate:
    map_from_base: Pose2
    updated_map: Grid | None = None


class SlamAlgorithm:
    def __init__(self, *, resolution=0.05, width=400, height=400, origin=Pose2(-10, -10)):
        self._mapper = OccupancyMapper(resolution, width, height, origin)
        self._last_keyframe = None
        self._map_from_odom = Pose2()

    def update(self, frame) -> SlamEstimate:
        prediction = self._map_from_odom @ frame.odom_from_base
        if self._last_keyframe is not None:
            motion = self._last_keyframe.inverse() @ frame.odom_from_base
            if math.hypot(motion.x, motion.y) < 0.12 and abs(motion.yaw) < 0.12:
                return SlamEstimate(prediction)

        rays, hits = frame.rays(stride=2)
        if not hits.any():
            return SlamEstimate(prediction)
        pose = prediction
        if self._last_keyframe is not None:
            grid = self._mapper.grid
            if grid.cells.size > 160_000:
                # Include every candidate beam endpoint plus a distance-field halo.
                radius = frame.range_max + math.hypot(frame.base_from_laser.x,
                                                      frame.base_from_laser.y) + 1.0
                grid = grid.window(prediction.x, prediction.y, radius)
            pose = ScanMatcher(grid).match(prediction, frame.base_from_laser.apply(rays[hits]),
                                           0.12, 0.10)
        self._mapper.integrate(pose @ frame.base_from_laser, rays, hits)
        self._map_from_odom = pose @ frame.odom_from_base.inverse()
        self._last_keyframe = frame.odom_from_base
        return SlamEstimate(pose, self._mapper.grid)
