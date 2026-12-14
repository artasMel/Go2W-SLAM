"""Seeded scan-to-map localization baseline; no global relocalization."""

from .grid import Grid, ScanMatcher


class LocalizationAlgorithm:
    def __init__(self):
        self._matcher = None
        self._map_from_odom = None

    def set_map(self, grid: Grid):
        self._matcher = ScanMatcher(grid)
        self._map_from_odom = None

    def reset(self, map_from_base, odom_from_base):
        self._map_from_odom = map_from_base @ odom_from_base.inverse()

    def update(self, frame):
        """Return map_from_base, or None until a map and initial pose are set."""
        if self._matcher is None or self._map_from_odom is None:
            return None
        prediction = self._map_from_odom @ frame.odom_from_base
        rays, hits = frame.rays(stride=3)
        pose = self._matcher.match(
            prediction, frame.base_from_laser.apply(rays[hits]), 0.30, 0.25
        )
        self._map_from_odom = pose @ frame.odom_from_base.inverse()
        return pose
