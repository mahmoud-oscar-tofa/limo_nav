"""Publish odom_fused -> odom so that odom_fused -> base_link has the wheel distance and the gyro heading.

The base (limo_base on the robot, Gazebo in the sim) keeps publishing odom -> base_footprint;
nothing there has to change. This node adds a frame above it:

    map -> odom_fused -> odom -> base_link
    (slam)  (this node)   (wheels)

slam_toolbox and the Nav2 costmaps and behaviours use odom_fused, so a turn on the spot is measured
by the gyro instead of the wheels, which slip. Without a gyro (no message for gyro_timeout s) it falls
back to the wheel heading, and odom_fused is then just odom. So it does when the gyro does not agree
with the wheels on turns (fusion.GyroCheck: another driver's IMU in degrees, or turned over): the map
then turned against the LiDAR whenever the robot turned.

  ros2 run limo_mapping gyro_odom --ros-args -p imu_topic:=/imu
"""
import math

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from limo_mapping.fusion import GyroCheck, GyroOdom, offset

STILL = 0.005   # m/s and rad/s: below this the wheels count as standing still


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion(yaw):
    return Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))


class GyroOdomNode(Node):
    def __init__(self):
        super().__init__('gyro_odom')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('fused_frame', 'odom_fused')
        self.declare_parameter('gyro_timeout', 0.5)
        p = lambda name: self.get_parameter(name).value
        self.odom_frame, self.fused_frame, self.gyro_timeout = p('odom_frame'), p('fused_frame'), p('gyro_timeout')
        self.est = GyroOdom()
        self.last_imu = None     # stamp (s) of the last gyro message
        self.rate = 0.0          # its turn rate (rad/s)
        self.gyro_ok = False
        self.check, self.believed = GyroCheck(), True
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, '/odom_fused', 10)
        self.create_subscription(Imu, p('imu_topic'), self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, p('odom_topic'), self.on_odom, qos_profile_sensor_data)

    def on_imu(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        # not believed: the wheels give the heading, the gyro must not turn it as well
        if self.believed and self.last_imu is not None and 0.0 < t - self.last_imu < self.gyro_timeout:
            self.est.gyro(msg.angular_velocity.z, t - self.last_imu)
        self.last_imu, self.rate = t, msg.angular_velocity.z

    def on_odom(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        fresh = self.last_imu is not None and abs(t - self.last_imu) < self.gyro_timeout
        if fresh:
            self.check.add(self.rate, msg.twist.twist.angular.z)
        if self.check.believable() != self.believed:
            self.believed = self.check.believable()
            if self.believed:
                self.get_logger().info('the gyro agrees with the wheels again')
            else:
                self.get_logger().error(f'the gyro measures {self.check.ratio():.2f} times the turn of the wheels '
                                        '(about 0.8 is right): wrong units or sign in the IMU driver, using the wheels')
        gyro_ok = fresh and self.believed
        if gyro_ok != self.gyro_ok:
            # two calls: rclpy refuses a second severity from the same line ("Logger severity cannot be
            # changed between calls"), and that error killed this node the first time the gyro went quiet
            if gyro_ok:
                self.get_logger().info('heading from the gyro')
            else:
                self.get_logger().warn('no gyro: heading from the wheels')
            self.gyro_ok = gyro_ok
        p, tw = msg.pose.pose, msg.twist.twist
        wheel = (p.position.x, p.position.y, yaw_of(p.orientation))
        still = abs(tw.linear.x) < STILL and abs(tw.angular.z) < STILL
        self.est.wheels(wheel, still, gyro_ok)

        x, y, yaw = offset(self.est.pose(), wheel)
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = self.fused_frame
        tf.child_frame_id = self.odom_frame
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation = quaternion(yaw)
        self.tf.sendTransform(tf)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.fused_frame
        out.child_frame_id = msg.child_frame_id
        fx, fy, fyaw = self.est.pose()
        out.pose.pose.position.x, out.pose.pose.position.y = fx, fy
        out.pose.pose.orientation = quaternion(fyaw)
        out.twist = msg.twist
        self.pub.publish(out)


def main():
    rclpy.init()
    node = GyroOdomNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
