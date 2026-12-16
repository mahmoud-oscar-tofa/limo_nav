"""The robot's drivers, from the image ros2-jazzy-limo (service driver in compose.yaml), set up as in
ROS2_Code-main's my_limo_folder (live_slam_node launch): AgileX's limo_base for the motors, odometry and
IMU, the YDLidar, and the robot's frames as static transforms. The LiDAR's settings are the lab image's
(ydlidar.yaml here): limo_bringup's in this image are for another LiDAR and turn the scan by 180 degrees.

What our stack expects, the same as the lab image gave it: /odom with odom -> base_footprint, /imu,
/scan in laser_link, and the base taking /cmd_vel (the output of limo_safety's collision monitor). No
namespace, unlike limo_jazzy_bringup: every other container uses these plain names. The camera has a
container of its own (camera/), as before.

Frames (ROS2_Code-main): base_footprint -> base_link (0, the LIMO's base_link is on the floor there),
base_link -> laser_link (0.105, 0, 0.11) and base_link -> imu_link (0). LIMO_LASER_POSE overrides the
LiDAR's: "x y z yaw pitch roll" (m, rad).
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node

LASER_POSE = os.environ.get('LIMO_LASER_POSE', '0.105 0 0.11 0 0 0')



def frame(parent, child, pose='0 0 0 0 0 0'):
    x, y, z, yaw, pitch, roll = pose.split()
    return Node(package='tf2_ros', executable='static_transform_publisher', name=f'{child}_tf', output='log',
                arguments=['--x', x, '--y', y, '--z', z, '--yaw', yaw, '--pitch', pitch, '--roll', roll,
                           '--frame-id', parent, '--child-frame-id', child])


def generate_launch_description():
    lidar = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ydlidar.yaml')
    return LaunchDescription([
        # the node itself, not limo_base.launch.py: that file differs between images (the lab's renames /odom
        # to /wheel/odom), and every other container needs /odom
        Node(package='limo_base', executable='limo_base', name='limo_base_node', output='screen', emulate_tty=True,
             parameters=[{'port_name': os.environ.get('LIMO_BASE_PORT', 'ttyTHS0'), 'odom_frame': 'odom',
                          'base_frame': 'base_footprint', 'odom_topic_name': 'odom', 'pub_odom_tf': True,
                          'control_rate': 50, 'use_mcnamu': False}]),
        Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node', name='ydlidar_ros2_driver_node',
             output='screen', parameters=[lidar],
             respawn=True, respawn_delay=3.0),     # it exits when the LiDAR fails: try again
        frame('base_footprint', 'base_link'),
        frame('base_link', 'laser_link', LASER_POSE),
        frame('base_link', 'imu_link'),
    ])
