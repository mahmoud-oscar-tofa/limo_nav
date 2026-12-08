"""Stand-ins for the perception (O3, O4), user tracking (O5) and LightNav-0 (O7) nodes."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    objects = os.path.join(get_package_share_directory('limo_sim_tools'), 'config', 'objects_small_house.yaml')
    objects_file = LaunchConfiguration('objects_file')
    common = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('objects_file', default_value=objects),
        DeclareLaunchArgument('perception', default_value='true', description='/detections and /mission/target_pose'),
        DeclareLaunchArgument('user', default_value='true', description='/user/distance'),
        DeclareLaunchArgument('vln', default_value='true', description='LightNav-0 stack interface'),
        DeclareLaunchArgument('auto_pauses', default_value='', description='User stops, e.g. "4,6;14,5"'),

        Node(package='limo_sim_tools', executable='fake_perception',
             parameters=[common, {'objects_file': objects_file}],
             condition=IfCondition(LaunchConfiguration('perception'))),
        Node(package='limo_sim_tools', executable='fake_user',
             parameters=[common, {'auto_pauses': LaunchConfiguration('auto_pauses')}],
             condition=IfCondition(LaunchConfiguration('user'))),
        Node(package='limo_sim_tools', executable='fake_vln',
             parameters=[common, {'objects_file': objects_file}],
             condition=IfCondition(LaunchConfiguration('vln'))),
    ])
