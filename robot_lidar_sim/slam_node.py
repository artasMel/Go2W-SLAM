"""ROS 2 interface for a replaceable SLAM implementation."""

from nav_msgs.msg import OccupancyGrid

from .ros_scan import MAP_QOS, ScanNode, set_pose2, spin
from .slam_algorithm import SlamAlgorithm


class SlamNode(ScanNode):
    def __init__(self):
        super().__init__('lidar_slam')
        self._algorithm = SlamAlgorithm()
        self._map_publisher = self.create_publisher(OccupancyGrid, 'map', MAP_QOS)

    def process_scan(self, frame, stamp):
        estimate = self._algorithm.update(frame)
        self.publish_map_tf(estimate.map_from_base, frame.odom_from_base, stamp)
        grid = estimate.updated_map
        if grid is None:
            return
        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        msg.info.resolution = grid.resolution
        msg.info.height, msg.info.width = grid.cells.shape
        set_pose2(msg.info.origin, grid.origin)
        msg.data = grid.cells.ravel().tolist()
        self._map_publisher.publish(msg)


def main():
    spin(SlamNode)
