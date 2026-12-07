"""Gamepad teleop: joy -> teleop_twist_joy (deadman) -> /nav/teleop_cmd_vel, plus the e-stop button.

Without the safety layer (T6) running, set cmd_vel:=/cmd_vel to drive the robot directly.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('limo_teleop'), 'config', 'joy.yaml')
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}

    return LaunchDescription([
        DeclareLaunchArgument('cmd_vel', default_value='/nav/teleop_cmd_vel', description='Output topic'),
        DeclareLaunchArgument('joy', default_value='true', description='false: /joy comes from elsewhere'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        Node(package='joy', executable='joy_node', parameters=[config, sim_time],
             condition=IfCondition(LaunchConfiguration('joy'))),
        Node(package='teleop_twist_joy', executable='teleop_node', name='teleop_twist_joy_node',
             parameters=[config, sim_time], remappings=[('cmd_vel', LaunchConfiguration('cmd_vel'))]),
        Node(package='limo_teleop', executable='estop_button', parameters=[config, sim_time]),
    ])
