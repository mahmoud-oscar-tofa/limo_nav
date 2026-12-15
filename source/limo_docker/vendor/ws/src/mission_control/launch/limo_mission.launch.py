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

map: the path of a saved map without extension. Three cases:
- with a pose graph (made in one go): localize on it (localization.launch.py);
- without one (joined from several, .raw.npz or .pgm/.yaml only): mapping.launch.py goes on from it;
- empty, or called "new": map from nothing. Missions work all the same, they explore on their own.

stack:=false starts only what missions need on top of a running `mapping` or `localization` job
(LightNav-0, user tracking, speech, mission control), so find also works in the middle of mapping.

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


def search_points(path, saved_map):
    """The fixed search points: given, saved with the map, the test area's own, or 'none' (explore)."""
    if path:
        return path
    if saved_map and os.path.isfile(saved_map + '.search_points.yaml'):
        return saved_map + '.search_points.yaml'
    if os.path.basename(saved_map) == 'test_area':
        return os.path.join(get_package_share_directory('target_search'), 'config', 'search_points_test_area.yaml')
    return 'none'


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    sim = arg('use_sim_time')
    saved_map = '' if os.path.basename(arg('map')) == 'new' else arg('map')
    if saved_map and not any(os.path.isfile(saved_map + e) for e in ('.posegraph', '.raw.npz', '.yaml')):
        raise RuntimeError(f'no map {saved_map} (.posegraph, .raw.npz or .yaml); map:=new starts an empty one')
    if os.path.isfile(saved_map + '.posegraph'):
        slam = include('limo_mapping', 'localization.launch.py', map=saved_map, x=arg('x'), y=arg('y'),
                       yaw=arg('yaw'), use_sim_time=sim)
    else:
        slam = include('limo_mapping', 'mapping.launch.py', base_map=saved_map, use_sim_time=sim)
    params = {'use_sim_time': sim == 'true', 'search_points': search_points(arg('search_points'), saved_map)}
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
    stack = [
        include('limo_safety', 'safety.launch.py', use_sim_time=sim),
        include('limo_teleop', 'teleop.launch.py', joy=arg('joy'), use_sim_time=sim),
        slam,
        # map edits (freed / added cells of the live map) are kept next to the map across restarts
        include('limo_nav2', 'nav2.launch.py', use_sim_time=sim,
                map_edits=saved_map + '.edits.json' if saved_map else ''),
    ] if arg('stack') == 'true' else []
    return [
        *stack,
        *optional,
        Node(package='mission_control', executable='mission_control', name='mission_control', output='screen',
             parameters=[os.path.join(get_package_share_directory('mission_control'), 'config', 'mission.yaml'),
                         params]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', description='true in the simulation'),
        DeclareLaunchArgument('stack', default_value='true', description='false: safety, teleop, SLAM and Nav2 already run'),
        DeclareLaunchArgument('map', default_value='', description='Saved map without extension; empty or .../new = map while running'),
        DeclareLaunchArgument('x', default_value='0.0', description='Start pose in the map (localization only)'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('joy', default_value='true', description='false: no joystick driver (/joy comes from elsewhere)'),
        DeclareLaunchArgument('search_points', default_value='', description='Search points yaml; none = explore; empty = <map>.search_points.yaml if there is one'),
        DeclareLaunchArgument('lightnav_server_url', default_value=os.environ.get('LIGHTNAV_URL', ''),
                              description='lightnav-serve WebSocket (ws://gpu-host:8051); empty = Nav2 approach'),
        DeclareLaunchArgument('speech', default_value='false', description='true: listen on the microphone (Moonshine)'),
        DeclareLaunchArgument('lightnav', default_value='true', description='false: only the VLN adapter (the sim\'s fake_vln)'),
        DeclareLaunchArgument('user_tracking', default_value='true', description='false: /user/distance comes from elsewhere (the sim\'s fake_user)'),
        OpaqueFunction(function=setup),
    ])
