"""Starts the whole navigation side of the system:

safety (twist_mux + collision monitor), teleop, slam_toolbox (localization on a saved map, or
mapping when no map is given), Nav2, the LightNav-0 adapter and mission control.

  ros2 launch mission_control limo_mission.launch.py map:=/path/to/test_area          # robot
  ros2 launch mission_control limo_mission.launch.py use_sim_time:=true joy:=false \\
      search_points:=$(ros2 pkg prefix target_search)/share/target_search/config/search_points_small_house.yaml

Oscar's nodes (speech_command, object_detection, object_localization, user_tracking, vln_client,
vln_mpc) are started by their own launch files; add them here once they exist.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(pkg, name, **args):
    path = os.path.join(get_package_share_directory(pkg), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    sim = arg('use_sim_time')
    if arg('map'):
        slam = include('limo_mapping', 'localization.launch.py', map=arg('map'), x=arg('x'), y=arg('y'),
                       yaw=arg('yaw'), use_sim_time=sim)
    else:
        slam = include('limo_mapping', 'mapping.launch.py', use_sim_time=sim)
    params = {'use_sim_time': sim == 'true'}
    if arg('search_points'):
        params['search_points'] = arg('search_points')
    return [
        include('limo_safety', 'safety.launch.py', use_sim_time=sim),
        include('limo_teleop', 'teleop.launch.py', joy=arg('joy'), use_sim_time=sim),
        slam,
        include('limo_nav2', 'nav2.launch.py', use_sim_time=sim),
        include('limo_vln_adapter', 'adapter.launch.py', use_sim_time=sim),
        Node(package='mission_control', executable='mission_control', name='mission_control', output='screen',
             parameters=[os.path.join(get_package_share_directory('mission_control'), 'config', 'mission.yaml'),
                         params]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', description='true in the simulation'),
        DeclareLaunchArgument('map', default_value='', description='Serialized slam_toolbox map without extension; empty = map while running'),
        DeclareLaunchArgument('x', default_value='0.0', description='Start pose in the map (localization only)'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('joy', default_value='true', description='false: no joystick driver (/joy comes from elsewhere)'),
        DeclareLaunchArgument('search_points', default_value='', description='Search points yaml; empty = test area'),
        OpaqueFunction(function=setup),
    ])
