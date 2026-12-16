"""LightNav-0 on the LIMO: camera -> vln_client <-WebSocket-> lightnav-serve, vln_mpc -> limo_vln_adapter.

  ros2 launch lightnav_robot lightnav_robot.launch.py server_url:=ws://<gpu-host>:8051

server_url empty: vln_client waits for one on vln/server_url and the mission's approach falls back
to Nav2 (mission_control gets no vln/response). mission_control sends the instruction
("Go to the <object> in front and stop.") and mpc/enable; vln_mode says objnav, so the model's stop
flag stops the robot. limo_vln_adapter clamps to 0.3 m/s / 1.0 rad/s and feeds twist_mux (VLA).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = LaunchConfiguration('use_sim_time')
    share = get_package_share_directory('lightnav_robot')
    adapter = os.path.join(get_package_share_directory('limo_vln_adapter'), 'launch', 'adapter.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('server_url', default_value=os.environ.get('LIGHTNAV_URL', ''),
                              description='lightnav-serve WebSocket, e.g. ws://gpu-host:8051 (env LIGHTNAV_URL)'),
        DeclareLaunchArgument('image_topic', default_value='/camera/color/image_raw/compressed'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='vln_client', executable='vln_client', name='vln_client', output='screen',
             parameters=[{'server_url': LaunchConfiguration('server_url'),
                          'image_topic': LaunchConfiguration('image_topic'),
                          'image_transport': 'compressed', 'use_sim_time': sim,
                          # vln_mpc refused every answer in base_link ("expected 'base_footprint'")
                          'base_frame': 'base_footprint'}]),
        Node(package='vln_mpc', executable='vln_mpc', name='vln_mpc', output='screen',
             parameters=[os.path.join(share, 'config', 'vln_mpc_limo.yaml'), {'use_sim_time': sim}]),
        Node(package='lightnav_robot', executable='vln_mode', name='vln_mode', output='screen',
             parameters=[{'use_sim_time': sim}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(adapter), launch_arguments={'use_sim_time': sim}.items()),
    ])
