"""Objects on the map: ros2 launch object_localization localization.launch.py [use_sim_time:=true]
[objects_file:=<map>.objects.yaml]   (the objects saved with the map; missing file: start empty)"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('objects_file', default_value=''),
        Node(package='object_localization', executable='object_localization', output='screen',
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                          'objects_file': LaunchConfiguration('objects_file')}]),
    ])
