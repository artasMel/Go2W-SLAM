"""Grid representation, ray integration and bounded local scan matching."""

import itertools
import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt

from .geometry import Pose2


@dataclass(frozen=True)
class Grid:
    resolution: float
    origin: Pose2
    cells: np.ndarray  # [row/y, column/x]: -1 unknown, 0 free, 100 occupied

    def indices(self, points):
        return np.floor(self.origin.inverse().apply(points) / self.resolution).astype(int)

    def inside(self, indices):
        h, w = self.cells.shape
        x, y = indices.T
        return (0 <= x) & (x < w) & (0 <= y) & (y < h)

    def window(self, x, y, radius):
        """Return a cell-aligned view containing the requested neighborhood."""
        column, row = self.indices(np.array([x, y]))
        span = math.ceil(radius / self.resolution) + 1
        h, w = self.cells.shape
        left, right = np.clip((column - span, column + span + 1), 0, w)
        bottom, top = np.clip((row - span, row + span + 1), 0, h)
        origin = self.origin @ Pose2(left * self.resolution, bottom * self.resolution)
        return Grid(self.resolution, origin, self.cells[bottom:top, left:right])


def _line(start, end):
    """Yield the integer cells of a ray (Bresenham), including its endpoints."""
    x, y = map(int, start)
    end_x, end_y = map(int, end)
    dx, dy = abs(end_x - x), -abs(end_y - y)
    sx, sy = (1 if x < end_x else -1), (1 if y < end_y else -1)
    error = dx + dy
    while True:
        yield x, y
        if x == end_x and y == end_y:
            return
        twice = 2 * error
        if twice >= dy:
            error += dy
            x += sx
        if twice <= dx:
            error += dx
            y += sy


class OccupancyMapper:
    def __init__(self, resolution=0.05, width=400, height=400, origin=Pose2(-10, -10)):
        if not math.isfinite(resolution) or resolution <= 0 or width <= 0 or height <= 0:
            raise ValueError('Grid dimensions and resolution must be positive')
        if width * height > 4_000_000 or not all(map(math.isfinite, (origin.x, origin.y, origin.yaw))):
            raise ValueError('Grid needs a finite origin and at most 4,000,000 cells')
        self.grid = Grid(resolution, origin, np.full((height, width), -1, np.int8))
        self._evidence = np.zeros_like(self.grid.cells)

    def integrate(self, map_from_laser, points, hits):
        """Integrate each cell once per scan, preferring hit evidence over frees."""
        origin = self.grid.indices(np.array([map_from_laser.x, map_from_laser.y]))
        if not self.grid.inside(origin):
            return
        ends = self.grid.indices(map_from_laser.apply(points))
        terminal_hits = hits & self.grid.inside(ends)
        occupied = set(map(tuple, ends[terminal_hits]))
        free = set()
        h, w = self.grid.cells.shape
        for end in ends:
            for x, y in _line(origin, end):
                if not (0 <= x < w and 0 <= y < h):
                    break
                free.add((x, y))
        for indices, increment in ((free - occupied, -2), (occupied, 5)):
            if indices:
                x, y = np.array(list(indices)).T
                self._evidence[y, x] = evidence = np.clip(
                    self._evidence[y, x] + increment, -20, 20
                )
                self.grid.cells[y, x] = np.where(evidence >= 2, 100,
                                                np.where(evidence <= -2, 0, -1))


class ScanMatcher:
    """Local correlative search around an odometric prediction, using scan hits."""

    def __init__(self, grid):
        self.grid = grid
        self.distances = (distance_transform_edt(grid.cells < 65) * grid.resolution
                          if np.count_nonzero(grid.cells >= 65) >= 20 else None)

    def match(self, prediction, points_in_base, linear_window, angular_window):
        if self.distances is None or len(points_in_base) < 12:
            return prediction

        def score(candidate):
            indices = self.grid.indices(candidate.apply(points_in_base))
            x, y = indices[self.grid.inside(indices)].T
            distances = self.distances[y, x]
            # Missing/off-map beams score zero. Avoid corrections on near ties.
            alignment = np.exp(-0.5 * (distances / 0.10) ** 2).sum() / len(indices)
            delta = prediction.inverse() @ candidate
            return alignment - 0.05 * (np.hypot(delta.x, delta.y) + abs(delta.yaw))

        best, best_score = prediction, score(prediction)
        for scale, steps in ((1.0, range(-2, 3)), (0.25, range(-1, 2))):
            center = best
            for x, y, yaw in itertools.product(steps, repeat=3):
                candidate = Pose2(center.x + x * linear_window * scale / 2,
                                  center.y + y * linear_window * scale / 2,
                                  center.yaw + yaw * angular_window * scale / 2)
                value = score(candidate)
                if value > best_score + 0.003:
                    best, best_score = candidate, value
        return best
