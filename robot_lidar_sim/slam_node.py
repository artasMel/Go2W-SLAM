"""ROS 2 interface for a replaceable SLAM implementation."""

from array import array

from nav_msgs.msg import OccupancyGrid

from .geometry import Pose2
from .ros_scan import MAP_QOS, ScanNode, set_pose2, spin
from .slam_algorithm import SlamAlgorithm


class SlamNode(ScanNode):
    def __init__(self):
        super().__init__('lidar_slam')
        self._algorithm = SlamAlgorithm(
            resolution=self.declare_parameter('map_resolution', 0.05).value,
            width=self.declare_parameter('map_width', 400).value,
            height=self.declare_parameter('map_height', 400).value,
            origin=Pose2(self.declare_parameter('map_origin_x', -10.0).value,
                         self.declare_parameter('map_origin_y', -10.0).value),
        )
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
        msg.data = array('b', grid.cells.tobytes())
        self._map_publisher.publish(msg)


def main():
    spin(SlamNode)
