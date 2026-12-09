import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('limo_sim')
    house = os.path.join(pkg, 'worlds', 'small_house')
    gz_sim_launch = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')

    variations = ['lateral_friction', 'body_mass', 'lidar_noise', 'gyro_bias', 'odom', 'track_scale',
                  'radius_scale']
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
        DeclareLaunchArgument('lidar_dropout', default_value='0.12',
                              description='Share of LiDAR returns read as 0.0 in a scan (real robot: 0.12)'),
        DeclareLaunchArgument('gyro_bias', default_value='0.0',
                              description='Gyro bias (rad/s); the heading drifts by this while driving'),
        DeclareLaunchArgument('odom', default_value='limo', choices=['limo', 'wheels', 'exact'],
                              description='limo: like the real base (gyro heading, wheel distance); '
                                          'wheels: from wheel turns only (drifts more); exact: the true pose'),
        DeclareLaunchArgument('track_scale', default_value='1.0',
                              description='Drive calibration error: > 1 turns more than commanded'),
        DeclareLaunchArgument('radius_scale', default_value='1.0',
                              description='Drive calibration error: > 1 drives slower than commanded'),

        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(house, 'models')),

        # WSL2: OpenGL runs on the CPU (llvmpipe) unless Mesa is told to use the GPU through d3d12.
        # Gazebo renders the LiDAR and the camera: on the CPU 600 % CPU and 0.36x real time, on the GPU
        # 75 % and 1.0x. A GALLIUM_DRIVER already set (or gpu:=false) is left alone.
        DeclareLaunchArgument('gpu', default_value='true',
                              description='WSL2: render the LiDAR and camera on the GPU (d3d12)'),
        *([SetEnvironmentVariable('GALLIUM_DRIVER', 'd3d12', condition=IfCondition(LaunchConfiguration('gpu'))),
           SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'NVIDIA',
                                  condition=IfCondition(LaunchConfiguration('gpu')))]
          if os.path.exists('/dev/dxg') and 'GALLIUM_DRIVER' not in os.environ else []),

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

        # The real drivers' output: /scan with 0.0 for no return, /imu and (odom:=limo) /odom
        Node(
            package='limo_sim',
            executable='lidar_sim.py',
            parameters=[{'dropout': ParameterValue(LaunchConfiguration('lidar_dropout'), value_type=float),
                         'use_sim_time': True}],
        ),
        Node(
            package='limo_sim',
            executable='limo_base_sim.py',
            parameters=[{'publish_odom': ParameterValue(
                PythonExpression(["'", LaunchConfiguration('odom'), "' == 'limo'"]), value_type=bool),
                'use_sim_time': True}],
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
