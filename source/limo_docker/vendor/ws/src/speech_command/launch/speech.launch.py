"""ros2 launch speech_command speech.launch.py [device:=plughw:1,0]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='', description='ALSA capture device, "" = default'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='speech_command', executable='speech_command', output='screen',
             prefix='nice -n 10',       # loading the model must not slow down SLAM and Nav2
             parameters=[{'device': LaunchConfiguration('device'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
