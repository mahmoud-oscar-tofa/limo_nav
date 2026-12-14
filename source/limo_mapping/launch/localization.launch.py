"""Localize in a saved map with slam_toolbox (localization mode). slam_toolbox then publishes
map -> odom, which Nav2 and mission control use.

  ros2 launch limo_mapping localization.launch.py map:=/path/to/test_area x:=0 y:=0 yaw:=0

map: the serialized pose graph saved by save_map, without extension (.posegraph / .data)
x, y, yaw: only slam_toolbox's first guess. relocalize (limo_mapping/relocalize.py) then works out
where the robot really is from the scan and the map, and corrects it whenever the surroundings say
it is wrong; /localization/status says "localized" once it is sure.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def activator(use_sim_time):
    """Brings slam_toolbox to active and retries until it is (limo_mapping/activate.py). Its own
    launch and nav2's lifecycle_manager each ask once, and on a busy machine the answer can get
    lost: slam_toolbox then stays unconfigured, with no map and no map -> odom."""
    return Node(package='limo_mapping', executable='activate', output='screen',
                parameters=[{'node_names': ['slam_toolbox'], 'use_sim_time': use_sim_time}])


def gyro_odom(use_sim_time, imu_topic):
    """odom_fused -> odom: heading from the gyro, distance from the wheels (limo_mapping/gyro_odom.py).
    slam_toolbox uses odom_fused, because the wheels overstate every turn."""
    return Node(package='limo_mapping', executable='gyro_odom', output='screen',
                parameters=[{'use_sim_time': use_sim_time, 'imu_topic': imu_topic}])


def _slam(context):
    share = get_package_share_directory('limo_mapping')
    with open(os.path.join(share, 'config', 'localization.yaml'), encoding='utf-8') as f:
        params = yaml.safe_load(f)
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    p = params['slam_toolbox']['ros__parameters']
    p['map_file_name'] = os.path.expanduser(arg('map'))
    # never localize on a map that is not there: slam_toolbox would start an empty one from the first
    # scan, and relocalize would then "find" the robot on it
    if not os.path.isfile(p['map_file_name'] + '.posegraph'):
        maps = os.path.dirname(p['map_file_name']) or '.'
        saved = sorted(f[:-len('.posegraph')] for f in os.listdir(maps) if f.endswith('.posegraph')) \
            if os.path.isdir(maps) else []
        raise RuntimeError(f'FAIL: no saved map {p["map_file_name"]} (.posegraph). Make one first '
                           f'(mapping, then save_map map=<name>); saved maps: {", ".join(saved) or "none"}')
    p['map_start_pose'] = [float(arg('x')), float(arg('y')), float(arg('yaw'))]
    path = os.path.join(tempfile.gettempdir(), 'limo_localization_params.yaml')
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(params, f)
    slam = os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'localization_launch.py')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam),
        launch_arguments={'slam_params_file': path, 'use_lifecycle_manager': 'true',
                          'use_sim_time': arg('use_sim_time')}.items()),
            activator(arg('use_sim_time') == 'true'),
            Node(package='limo_mapping', executable='relocalize', output='screen',
                 parameters=[{'use_sim_time': arg('use_sim_time') == 'true'}]),
            gyro_odom(arg('use_sim_time') == 'true', arg('imu_topic'))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Serialized map without extension'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        OpaqueFunction(function=_slam),
    ])
