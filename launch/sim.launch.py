from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = Path(get_package_share_directory('robot_lidar_sim'))
    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    mode = LaunchConfiguration('mode').perform(context)
    map_path = LaunchConfiguration('map').perform(context)
    if mode == 'localization':
        path = Path(map_path).expanduser().resolve()
        if not map_path or not path.is_file():
            raise RuntimeError('mode:=localization requires map:=/path/to/saved-map.yaml')
        map_path = str(path)

    def enabled(argument):
        return LaunchConfiguration(argument).perform(context) == 'true'

    sim_time = {'use_sim_time': True}
    urdf = share / 'models/lidar_bot.urdf'
    world = share / 'worlds/indoor.sdf'
    server_only = '' if enabled('gui') else '-s --headless-rendering '
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_share / 'launch/gz_sim.launch.py')),
            launch_arguments={'gz_args': f'-r -v 3 {server_only}"{world}"'}.items(),
        ),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'indoor', '-file', str(urdf), '-name', 'lidar_bot',
                        '-z', '0.14']),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[sim_time, {'robot_description': urdf.read_text()}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(share / 'config/bridge.yaml')}]),
    ]
    if mode == 'slam':
        actions.append(Node(package='robot_lidar_sim', executable='slam', parameters=[sim_time]))
    elif mode == 'localization':
        actions.extend([
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[sim_time, {'yaml_filename': map_path}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='map_lifecycle_manager',
                 parameters=[sim_time, {'autostart': True, 'node_names': ['map_server']}]),
            Node(package='robot_lidar_sim', executable='localization', parameters=[sim_time]),
        ])
    if enabled('rviz'):
        frame = 'odom' if mode == 'sim' else 'map'
        actions.append(Node(package='rviz2', executable='rviz2', parameters=[sim_time],
                            arguments=['-d', str(share / 'rviz/indoor.rviz'), '-f', frame]))
    if enabled('drive_demo'):
        actions.append(Node(package='robot_lidar_sim', executable='drive_demo',
                            parameters=[sim_time], output='screen'))
    return actions


def generate_launch_description():
    boolean = ['true', 'false']
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='slam',
                              choices=['slam', 'localization', 'sim']),
        DeclareLaunchArgument('map', default_value='', description='Saved map YAML for localization'),
        DeclareLaunchArgument('gui', default_value='true', choices=boolean),
        DeclareLaunchArgument('rviz', default_value='true', choices=boolean),
        DeclareLaunchArgument('drive_demo', default_value='false', choices=boolean),
        OpaqueFunction(function=_nodes),
    ])
