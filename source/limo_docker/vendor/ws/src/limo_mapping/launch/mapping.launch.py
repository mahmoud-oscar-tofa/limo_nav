"""Build a map with slam_toolbox (online_async). Drive the area slowly (<= 0.3 m/s), then save it
with: ros2 run limo_mapping save_map <name>

sessions (limo_mapping/sessions.py) keeps it one map when the robot is carried around meanwhile, and
publishes /map. base_map:=/path/to/test_area goes on from a saved map instead of an empty one.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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


def generate_launch_description():
    params = os.path.join(get_package_share_directory('limo_mapping'), 'config', 'mapping.yaml')
    slam = os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        DeclareLaunchArgument('base_map', default_value='', description='Saved map to go on from (no extension)'),
        Node(package='limo_mapping', executable='sessions', name='sessions', output='screen',
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                          'base_map': ParameterValue(LaunchConfiguration('base_map'), value_type=str)}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam),
            launch_arguments={'slam_params_file': params, 'use_lifecycle_manager': 'true',
                              'use_sim_time': LaunchConfiguration('use_sim_time')}.items()),
        activator(ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)),
        gyro_odom(ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                  LaunchConfiguration('imu_topic')),
    ])
