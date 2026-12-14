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

### Long-corridor SLAM stress test

The original room is still the default (`world:=indoor`). Select the stress world
for a 110 m straight hall (about 4.8 m of clear width), stretches with parallel
featureless walls, four near-identical T-junctions and dead ends spaced 20 m apart,
and a rectangular side loop that re-enters the main hall. The LiDAR range is still
8 m. The nominal drive goes 100 m down the hall, then turns left around the loop
and re-enters at the 70 m mark (154 m nominal total).

```bash
# GUI stress demo, including the route:
ros2 launch robot_lidar_sim sim.launch.py world:=corridor drive_demo:=true
```

For quantitative checks, start a fresh run and start the observer before the
driver, in three sourced terminals sharing the same ROS domain:

```bash
ros2 launch robot_lidar_sim sim.launch.py world:=corridor evaluation:=true gui:=false rviz:=false
ros2 run robot_lidar_sim corridor_metrics
ros2 run robot_lidar_sim drive_demo --ros-args -p use_sim_time:=true -p route:=corridor
```

The route counts wheel distance and aligns its heading to LiDAR side walls after
turns. It does not use SLAM or ground truth. The front guard suppresses forward
motion when the path is blocked or unobserved. The observer uses the opt-in Gazebo
ground-truth topic only for evaluation. It reports measured path length, matched
XY errors for wheel odometry and SLAM, and the distance between loop entry and
return. It checks that the robot actually traversed both sides of the loop and
re-entered the main hall; a waypoint count alone does not establish that.
Interrupt the observer or let its wall timeout expire to report a partial run.

The corridor preset uses a 1,600 × 400 grid at 0.08 m/cell, with origin
`(-14, -14)` and coverage through `(114, 18)` in `map`. The original room
retains 400 × 400 at 0.05 m/cell, origin `(-10, -10)`. The SLAM adapter accepts
`map_resolution`, `map_width`, `map_height`, `map_origin_x`, and `map_origin_y`
as ROS parameters when running the node standalone. The broad map costs 640 kB
per occupancy message; large maps compute the scan-matching distance field
around the predicted scan footprint instead of over the entire grid each update.

In one Harmonic run the robot traveled **153.45 m**, reached x = **99.77 m**,
and completed **5/5** checkpoints. At the end of the outbound straight, SLAM
was **7.04 m** off in XY while wheel odometry was within **0.01 m** of Gazebo.
Over **524** time-matched samples, XY RMSE was **5.78 m** for SLAM and **6.23 m**
for odometry. The entry and return were **0.07 m** apart in Gazebo versus
**1.47 m** in SLAM and **14.88 m** in wheel odometry. This is a physical loop
traversal, not SLAM loop closure. Similar scans along the straight make
longitudinal position weakly constrained, and the baseline does not globally
correct drift when it revisits the junction. RViz also reported scan-visualization
queue drops at the accelerated simulation rate while the map continued to update.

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
builds a fixed-size occupancy grid; it has no loop closure. Localization
needs a nearby initial guess and has no global recovery or covariance estimate.
Neither estimator consumes Gazebo ground truth.

### Repeatable checks

```bash
colcon test --packages-select robot_lidar_sim
colcon test-result --verbose
gz sdf -k worlds/indoor.sdf
gz sdf -k worlds/corridor.sdf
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
