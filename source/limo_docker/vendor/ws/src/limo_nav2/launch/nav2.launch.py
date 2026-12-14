"""Nav2 for the LIMO: planner, Regulated Pure Pursuit, behaviours (spin, wait) and velocity smoother.

Needs a map and map -> odom from slam_toolbox (limo_mapping mapping or localization launch).
Velocity goes controller/behaviours -> cmd_vel_nav -> velocity smoother -> /nav/nav2_cmd_vel,
which twist_mux (limo_safety) passes on with the lowest priority.

Also live_map (the map Nav2 plans on, kept up to date: moved and new objects, noise cleaned, virtual
walls, low obstacles), depth_obstacles (the depth camera: obstacles lower than the LiDAR) and
bump_guard (walls lower than the LiDAR that nothing saw: marks them and backs up on
/nav/recovery_cmd_vel).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Brought up in this order by limo_mapping's activator, which retries until each is active.
# nav2's lifecycle_manager asks each node once and waits for ever if an answer is lost, which
# happens on a busy machine (seen in the simulation: Nav2 never became active).
NODES = ['controller_server', 'planner_server', 'behavior_server', 'velocity_smoother', 'bt_navigator']


def generate_launch_description():
    share = get_package_share_directory('limo_nav2')
    params = LaunchConfiguration('params_file')
    common = [params, {'use_sim_time': LaunchConfiguration('use_sim_time')}]
    to_smoother = [('cmd_vel', 'cmd_vel_nav')]

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('cmd_vel', default_value='/nav/nav2_cmd_vel',
                              description='Final velocity output (/cmd_vel to drive without limo_safety)'),
        DeclareLaunchArgument('map_edits', default_value='',
                              description="JSON file for the map's corrections (live_map edits_file), '' = not kept"),

        Node(package='nav2_controller', executable='controller_server', parameters=common,
             remappings=to_smoother),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', parameters=common),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', parameters=common,
             remappings=to_smoother),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             parameters=common,
             remappings=to_smoother + [('cmd_vel_smoothed', LaunchConfiguration('cmd_vel'))]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             parameters=common + [{'default_nav_to_pose_bt_xml':
                                   os.path.join(share, 'behavior_trees', 'navigate_to_pose.xml')}]),
        Node(package='limo_nav2', executable='live_map.py', name='live_map',
             parameters=common + [{'edits_file': LaunchConfiguration('map_edits')}]),
        Node(package='limo_nav2', executable='bump_guard.py', name='bump_guard', parameters=common),
        Node(package='limo_nav2', executable='depth_obstacles.py', name='depth_obstacles', parameters=common),
        Node(package='limo_mapping', executable='activate', name='activate_navigation', output='screen',
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'), 'node_names': NODES,
                          'call_timeout': 10.0}]),
    ])
