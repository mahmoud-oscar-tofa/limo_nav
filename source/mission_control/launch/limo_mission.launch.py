"""Starts the whole navigation side of the system:

safety (twist_mux + collision monitor + stall guard), teleop, slam_toolbox (localization on a saved
map, with relocalize checking the pose against it; or mapping when no map is given), Nav2 with the
live map, LightNav-0's robot side (vln_client + vln_mpc + the LIMO adapter; lightnav_server_url, env
LIGHTNAV_URL), user tracking (O5), speech commands (Moonshine, speech:=true) and mission control.
A package that is not installed is left out (the mission then uses its fallbacks: the Nav2 approach
without LightNav-0, typed commands without speech).

  ros2 launch mission_control limo_mission.launch.py map:=/path/to/test_area          # robot
  ros2 launch mission_control limo_mission.launch.py use_sim_time:=true joy:=false \\
      search_points:=$(ros2 pkg prefix target_search)/share/target_search/config/search_points_small_house.yaml

Object detection / localization run as their own job (they also run while mapping).
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def installed(pkg):
    try:
        get_package_share_directory(pkg)
        return True
    except PackageNotFoundError:
        return False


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
    optional = []
    if arg('lightnav') == 'true' and installed('lightnav_robot'):
        optional.append(include('lightnav_robot', 'lightnav_robot.launch.py', use_sim_time=sim,
                                server_url=arg('lightnav_server_url')))
    else:
        optional.append(include('limo_vln_adapter', 'adapter.launch.py', use_sim_time=sim))
    if arg('user_tracking') == 'true' and installed('user_tracking'):
        optional.append(include('user_tracking', 'user_tracking.launch.py', use_sim_time=sim))
    if arg('speech') == 'true' and installed('speech_command'):
        optional.append(include('speech_command', 'speech.launch.py'))
    return [
        include('limo_safety', 'safety.launch.py', use_sim_time=sim),
        include('limo_teleop', 'teleop.launch.py', joy=arg('joy'), use_sim_time=sim),
        slam,
        # map edits (freed / added cells of the live map) are kept next to the map across restarts
        include('limo_nav2', 'nav2.launch.py', use_sim_time=sim,
                map_edits=arg('map') + '.edits.json' if arg('map') else ''),
        *optional,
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
        DeclareLaunchArgument('lightnav_server_url', default_value=os.environ.get('LIGHTNAV_URL', ''),
                              description='lightnav-serve WebSocket (ws://gpu-host:8051); empty = Nav2 approach'),
        DeclareLaunchArgument('speech', default_value='false', description='true: listen on the microphone (Moonshine)'),
        DeclareLaunchArgument('lightnav', default_value='true', description='false: only the VLN adapter (the sim\'s fake_vln)'),
        DeclareLaunchArgument('user_tracking', default_value='true', description='false: /user/distance comes from elsewhere (the sim\'s fake_user)'),
        OpaqueFunction(function=setup),
    ])
