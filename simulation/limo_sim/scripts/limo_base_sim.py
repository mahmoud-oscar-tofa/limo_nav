#!/usr/bin/env python3
"""Stand-in for the real LIMO's base driver (limo_base): /imu and /odom made the way it makes them.

What the real driver does (limo_ros2 limo_driver.cpp, and the real topics checked 2026-12-08):
  - the gyro comes in 0.1 deg/s steps, so it reads exactly 0 while the robot stands still and the
    heading does not drift then;
  - /imu: that gyro, the accelerometer in 0.01 m/s^2 steps, and the heading as orientation (yaw only);
  - /odom: heading from the gyro, distance from the wheel speed (x += cos(yaw) * v * dt), starting
    at 0 when the driver starts. Wheels slipping in a turn do not spoil the heading, only the distance.

  /sim/imu_raw   (Gazebo IMU)               -> /imu
  /sim/wheel_odom (Gazebo DiffDrive, wheels) -> /odom, TF odom -> base_footprint  (publish_odom:=true)
"""
import math

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

GYRO_STEP = math.radians(0.1)   # rad/s, resolution of the real gyro
ACCEL_STEP = 0.01               # m/s^2, resolution of the real accelerometer
MAX_GAP = 0.5                   # s: a longer gap between messages is not integrated


def step(value, size):
    return round(value / size) * size


def seconds(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def yaw_quaternion(yaw):
    return Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def diagonal(a, b):
    """6x6 covariance with a on the first three and b on the last three diagonal entries."""
    return [(a if i < 3 else b) if i % 7 == 0 else 0.0 for i in range(36)]


class LimoBaseSim(Node):
    def __init__(self):
        super().__init__('limo_base_sim')
        self.publish_odom = self.declare_parameter('publish_odom', True).value
        self.yaw = 0.0           # heading the base integrates from the gyro (rad)
        self.gyro_z = 0.0
        self.x = self.y = 0.0
        self.last_imu = None
        self.last_wheels = None
        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        self.create_subscription(Imu, '/sim/imu_raw', self.on_imu, qos_profile_sensor_data)
        if self.publish_odom:
            self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
            self.tf = TransformBroadcaster(self)
            self.create_subscription(Odometry, '/sim/wheel_odom', self.on_wheels, qos_profile_sensor_data)

    def on_imu(self, msg):
        t = seconds(msg.header)
        self.gyro_z = step(msg.angular_velocity.z, GYRO_STEP)
        if self.last_imu is not None and 0.0 < t - self.last_imu < MAX_GAP:
            self.yaw = math.remainder(self.yaw + self.gyro_z * (t - self.last_imu), math.tau)
        self.last_imu = t

        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'imu_link'
        out.orientation = yaw_quaternion(self.yaw)
        out.orientation_covariance = [1e-6, 0.0, 0.0, 0.0, 1e-6, 0.0, 0.0, 0.0, 1e-6]
        out.angular_velocity.x = step(msg.angular_velocity.x, GYRO_STEP)
        out.angular_velocity.y = step(msg.angular_velocity.y, GYRO_STEP)
        out.angular_velocity.z = self.gyro_z
        out.angular_velocity_covariance = [1e-6, 0.0, 0.0, 0.0, 1e-6, 0.0, 0.0, 0.0, 1e-6]
        out.linear_acceleration.x = step(msg.linear_acceleration.x, ACCEL_STEP)
        out.linear_acceleration.y = step(msg.linear_acceleration.y, ACCEL_STEP)
        out.linear_acceleration.z = step(msg.linear_acceleration.z, ACCEL_STEP)
        out.linear_acceleration_covariance = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        self.imu_pub.publish(out)

    def on_wheels(self, msg):
        t = seconds(msg.header)
        v = msg.twist.twist.linear.x    # forward speed from the wheel turns
        if self.last_wheels is not None and 0.0 < t - self.last_wheels < MAX_GAP:
            dt = t - self.last_wheels
            self.x += math.cos(self.yaw) * v * dt
            self.y += math.sin(self.yaw) * v * dt
        self.last_wheels = t

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = yaw_quaternion(self.yaw)
        odom.pose.covariance = diagonal(0.1, 1.0)     # the real driver's fixed values
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = self.gyro_z
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = odom.child_frame_id
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = LimoBaseSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
