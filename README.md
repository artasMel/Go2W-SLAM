# Go2W-SLAM
Автономное перемещение робота unitree go2W на Hesai 16XT лидаре

## Planar LiDAR simulator

This prototype uses an asset-free differential-drive robot in a small indoor Gazebo
world. It is a stand-in for the Go2W, not a model of the Go2W or the Hesai 16XT.
It publishes a real simulated 2D `LaserScan`, wheel odometry, and simulation time.

### Build and run

Use Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
and Gazebo Harmonic (`gz sim`). After installing ROS and enabling its apt repository,
install any dependencies that are missing:

```bash
sudo apt install ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-rviz2 \
  ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager \
  python3-colcon-common-extensions python3-numpy python3-scipy python3-pytest

# From this repository:
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/local_setup.bash
ros2 launch robot_lidar_sim sim.launch.py drive_demo:=true
```

Gazebo shows the robot in the arena; RViz shows the live scans and occupancy grid.
The optional demo drives a short waypoint loop, then stops. Leave `drive_demo`
off (the default) to send your own `geometry_msgs/msg/Twist` to `/cmd_vel`. Use
one velocity publisher at a time; the demo is a fixed route for this simulated
arena, not a navigation stack. Restart the launch for a clean simulation reset.
For headless use, add `gui:=false rviz:=false`; the LiDAR still needs Ogre 2
rendering (the headless launch uses EGL, including with Mesa software rendering).

### Save a map and localize

After the demo has explored the arena, save its map from another terminal
with the same ROS underlay and overlay sourced:

```bash
ros2 run nav2_map_server map_saver_cli -f /tmp/lidar-indoor
```

Stop the mapping launch before starting localization. Gazebo restarts at the
same spawn. The localization baseline tracks against the saved map and waits
for an initial pose. Use RViz **2D Pose Estimate** or seed the stock spawn at
the map origin from a second terminal:

```bash
ros2 launch robot_lidar_sim sim.launch.py mode:=localization map:=/tmp/lidar-indoor.yaml
# In a second sourced terminal:
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}"
```

### Replace an algorithm

`slam_algorithm.py` and `localization_algorithm.py` are separate, ROS-independent
implementations in [`robot_lidar_sim/`](robot_lidar_sim/). Swap the corresponding
class in `slam_node.py` or `localization_node.py` to keep these ROS interfaces:

| Interface | Type / frame | Ownership |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan`, `laser`, sensor-data QoS | Gazebo bridge |
| `/odom` | `nav_msgs/msg/Odometry`, `odom` → `base_link` | Gazebo differential drive via bridge |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo bridge; launched ROS nodes use simulation time |
| `/tf` and `/tf_static` | `map` → `odom` → `base_link` → `laser` | Selected estimator owns only `map` → `odom`; Gazebo owns `odom` → `base_link`; URDF/robot state publisher owns `base_link` → `laser` |
| `/map` | `nav_msgs/msg/OccupancyGrid`, `map`, reliable/transient-local | SLAM publishes it; Nav2 map server owns it in localization mode |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped`, `map` | Localization input; zero stamp seeds at next synchronized scan |
| `/localization_pose` | `geometry_msgs/msg/PoseStamped`, `map` | Localization output after map and seed |

Both `update(frame)` methods receive a `ScanFrame`: scan angles/ranges,
`odom_from_base`, and `base_from_laser` at the scan stamp. A pose is a planar
`Pose2` (`x`, `y`, `yaw` in metres/radians); `a @ b` composes transforms.
SLAM returns `SlamEstimate(map_from_base, updated_map)`; `updated_map` is a
row-major grid (`-1` unknown, `0` free, `100` occupied) or `None` if unchanged.
Localization also implements `set_map(grid)` and `reset(map_from_base,
odom_from_base)` for a seed. Its `update` returns `map_from_base` or `None`
until initialized. The ROS adapter derives `map` → `odom` from that estimate
and stamped odometry; the algorithms never broadcast TF themselves.
To run an external ROS estimator instead, launch `mode:=sim` and let the
external node own `map` → `odom`. Do not run mapping and localization
publishers at the same time.

Both baselines use wheel odometry and local correlative scan matching. SLAM
builds a fixed-size 20 × 20 m occupancy grid; it has no loop closure. Localization
needs a nearby initial guess and has no global recovery or covariance estimate.
Neither estimator consumes Gazebo ground truth.

### Repeatable checks

```bash
colcon test --packages-select robot_lidar_sim
colcon test-result --verbose
gz sdf -k worlds/indoor.sdf
gz sdf -k models/lidar_bot.urdf

# With a freshly launched SLAM simulation and drive_demo off:
ros2 run robot_lidar_sim smoke --mode slam --drive
# With a freshly launched localization simulation and saved map:
ros2 run robot_lidar_sim smoke --mode localization --drive
```

The live checks require advancing time, 360 LiDAR returns, correct frames,
scan-time TF, occupancy data, and a response to a short drive command. The
localization check seeds the stock spawn and checks a map-frame pose that
changes as the robot moves. Omit `--drive` to check the stationary pipeline.
