"""Safety layer: twist_mux -> /cmd_vel_mux -> collision monitor -> /cmd_vel, plus the
intervention logger and the command watchdog.

Velocity sources publish on /nav/teleop_cmd_vel, /nav/recovery_cmd_vel, /nav/vla_cmd_vel or /nav/nav2_cmd_vel,
never on /cmd_vel directly. true on /safety/estop blocks all of them.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('limo_safety'), 'config')
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', description='true in the simulation'),

        Node(package='twist_mux', executable='twist_mux',
             parameters=[os.path.join(config, 'twist_mux.yaml'), sim_time],
             remappings=[('cmd_vel_out', '/cmd_vel_mux')]),

        Node(package='nav2_collision_monitor', executable='collision_monitor',
             parameters=[os.path.join(config, 'collision_monitor.yaml'), sim_time]),

        # The collision monitor is a lifecycle node: this configures and starts it, and retries until
        # it is active (nav2's lifecycle_manager tried once; when the answer got lost on the robot,
        # the monitor stayed inactive and the robot could not move)
        Node(package='limo_safety', executable='activate', name='activate_safety', output='screen',
             parameters=[sim_time, {'node_names': ['collision_monitor']}]),

        Node(package='limo_safety', executable='intervention_logger', parameters=[sim_time]),
        Node(package='limo_safety', executable='cmd_vel_watchdog', parameters=[sim_time]),
        Node(package='limo_safety', executable='stall_guard', output='screen', parameters=[sim_time]),
        Node(package='limo_safety', executable='scan_guard', output='screen', parameters=[sim_time]),
    ])
