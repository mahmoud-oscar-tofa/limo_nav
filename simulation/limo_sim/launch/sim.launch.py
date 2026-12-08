import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('limo_sim')
    house = os.path.join(pkg, 'worlds', 'small_house')
    gz_sim_launch = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')

    variations = ['lateral_friction', 'body_mass', 'lidar_noise', 'odom', 'track_scale', 'radius_scale']
    xacro_args = [part for name in variations for part in (f' {name}:=', LaunchConfiguration(name))]
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg, 'urdf', 'limo.urdf.xacro')] + xacro_args), value_type=str)

    def gazebo(gz_args, condition):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_sim_launch),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
            condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(house, 'small_house.world'),
                              description='Gazebo world file'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='false runs Gazebo without its window'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz2'),
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn x (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='Spawn y (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn heading (rad)'),

        # Physics and sensor variations, to check the stack does not depend on one exact setup
        DeclareLaunchArgument('lateral_friction', default_value='0.2',
                              description='Sideways wheel grip; lower slides more in curves'),
        DeclareLaunchArgument('body_mass', default_value='4.0', description='Body mass (kg)'),
        DeclareLaunchArgument('lidar_noise', default_value='0.01', description='LiDAR range noise std dev (m)'),
        DeclareLaunchArgument('odom', default_value='exact',
                              description='exact: /odom is the true pose; wheels: /odom from wheel turns (drifts)'),
        DeclareLaunchArgument('track_scale', default_value='1.0',
                              description='Drive calibration error: > 1 turns more than commanded'),
        DeclareLaunchArgument('radius_scale', default_value='1.0',
                              description='Drive calibration error: > 1 drives slower than commanded'),

        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(house, 'models')),

        gazebo(['-r ', world], IfCondition(gui)),
        gazebo(['-r -s ', world], UnlessCondition(gui)),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        ),

        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', 'limo',
                '-topic', 'robot_description',
                '-x', LaunchConfiguration('x'),
                '-y', LaunchConfiguration('y'),
                '-z', '0.02',
                '-Y', LaunchConfiguration('yaw'),
            ],
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{
                'config_file': os.path.join(pkg, 'config', 'bridge.yaml'),
                'use_sim_time': True,
            }],
        ),

        # JPEG copy of the color image on /camera/color/image_raw/compressed, like the real camera driver
        Node(
            package='image_transport',
            executable='republish',
            name='color_compressed',
            parameters=[{'in_transport': 'raw', 'out_transport': 'compressed', 'use_sim_time': True}],
            remappings=[
                ('in', '/camera/color/image_raw'),
                ('out', '/camera/color/image_raw'),
                ('out/compressed', '/camera/color/image_raw/compressed'),
            ],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(pkg, 'config', 'limo.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
