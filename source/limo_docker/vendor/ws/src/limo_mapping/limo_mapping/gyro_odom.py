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

Walls (fusion.WallHeading): the room's walls as a landmark. Once a second the direction of the walls in the
scan, modulo 90 degrees, is compared with that of the room on the map, and a small part of the difference
is taken off the heading. The gyro drifts and slips a little; slam_toolbox does not always catch it in time.

Slip (fusion.Slip): how much the wheels overstate turns (learnt from the gyro) and distances (learnt from
SLAM: map -> base_footprint over straight stretches). Wheel distances are corrected by it, and so is the
wheel heading when there is no gyro. Kept in calibration_file, so a restart starts from what was learnt.

  ros2 run limo_mapping gyro_odom --ros-args -p imu_topic:=/imu
"""
import json
import math
import os

import numpy as np
import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from limo_mapping.fusion import GyroCheck, GyroOdom, Slip, WallHeading, offset, wall_direction, wrap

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
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('calibration_file', '/data/odom_slip.json')
        p = lambda name: self.get_parameter(name).value
        self.odom_frame, self.fused_frame, self.gyro_timeout = p('odom_frame'), p('fused_frame'), p('gyro_timeout')
        self.map_frame, self.base_frame, self.calibration_file = p('map_frame'), p('base_frame'), p('calibration_file')
        self.est = GyroOdom()
        self.est.slip = self.load_slip()
        self.saved = self.logged = (self.est.slip.turn, self.est.slip.distance)
        self.run = None          # (map pose, est.driven) where the straight stretch being measured began
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(1.0, self.measure_run)
        self.walls, self.scan, self.slam_yaw = WallHeading(), None, None
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        # the walls as a landmark (WallHeading) assume walls at right angles: in a room where they are not, it
        # pushed the heading off by a few degrees every second. sessions' fine_tune (/odom/correction) checks
        # against the real map instead, so this is off unless asked for
        if self.declare_parameter('wall_heading', False).value:
            self.create_timer(1.0, self.follow_walls)
        self.create_subscription(String, '/odom/correction', self.on_correction, 10)
        self.create_timer(30.0, self.save_slip)
        self.last_imu = None     # stamp (s) of the last gyro message
        self.rate = 0.0          # its turn rate (rad/s)
        self.gyro_ok = False
        self.check, self.believed = GyroCheck(), True
        self.odom_count = 0      # odometry messages: odom_fused -> odom goes out with every second one
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, '/odom_fused', 10)
        self.create_subscription(Imu, p('imu_topic'), self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, p('odom_topic'), self.on_odom, qos_profile_sensor_data)

    # -------------------------------------------------- slip

    def load_slip(self):
        try:
            with open(self.calibration_file, encoding='utf-8') as f:
                d = json.load(f)
            slip = Slip(turn=float(d['turn']), distance=float(d['distance']))
            self.get_logger().info(f'slip from {self.calibration_file}: turns x{slip.turn:.2f}, distances x{slip.distance:.2f}')
            return slip
        except (OSError, ValueError, KeyError, TypeError):
            return Slip()

    def save_slip(self):
        now = (round(self.est.slip.turn, 3), round(self.est.slip.distance, 3))
        if now == self.saved:
            return
        try:
            tmp = self.calibration_file + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump({'turn': now[0], 'distance': now[1]}, f)
            os.replace(tmp, self.calibration_file)
            self.saved = now
        except OSError:
            pass                 # no /data (the simulation): it learns anew every start

    def measure_run(self):
        """Once a second: how far SLAM says the robot got along a straight stretch, against the wheels."""
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            self.run = None
            return
        q = t.transform.rotation
        here = (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        if self.run is None or abs(wrap(here[2] - self.run[0][2])) > 0.15:     # not straight: start anew
            self.run = (here, self.est.driven)
            return
        start, driven = self.run
        wheel = self.est.driven - driven
        if wheel < self.est.slip.min_distance:
            return
        self.est.slip.add_run(math.dist(here[:2], start[:2]), wheel)
        self.run = (here, self.est.driven)
        slip = self.est.slip
        if max(abs(slip.turn - self.logged[0]), abs(slip.distance - self.logged[1])) > 0.02:
            self.logged = (slip.turn, slip.distance)
            self.get_logger().info(f'slip: turns x{slip.turn:.2f} ({slip.turns} turns), '
                                   f'distances x{slip.distance:.2f} ({slip.runs} stretches)')

    def lookup(self, target, source):
        try:
            t = self.tf_buffer.lookup_transform(target, source, Time())
        except TransformException:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_correction(self, msg):
        """sessions found the scan fits the map better a little away: take half of it (the next check
        sees the rest), so a wrong one can do little harm."""
        try:
            d = json.loads(msg.data)
            self.est.nudge(0.5 * float(d['dx']), 0.5 * float(d['dy']), 0.5 * float(d['dyaw']))
        except (ValueError, KeyError, TypeError):
            pass

    def follow_walls(self):
        """Once a second: the heading against the room's walls (WallHeading)."""
        msg, self.scan = self.scan, None
        if msg is None:
            return
        laser, robot = self.lookup(self.base_frame, msg.header.frame_id), self.lookup(self.map_frame, self.base_frame)
        if laser is None or robot is None:
            return
        # SLAM moved the map against the odometry (a loop closed, another map, carried): learn the room anew
        slam = wrap(robot[2] - self.est.yaw)
        if self.slam_yaw is not None and abs(wrap(slam - self.slam_yaw)) > 0.2:
            self.walls.reset()
        self.slam_yaw = slam
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, 6.0))
        c, s = math.cos(laser[2]), math.sin(laser[2])
        x, y = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        points = np.stack([laser[0] + c * x - s * y, laser[1] + s * x + c * y], axis=1)
        fix = self.walls.correct(robot[2], *wall_direction(points))
        if fix:
            self.est.turn(fix)

    # -------------------------------------------------- odometry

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

        # odom_fused -> odom changes only as fast as the heading drifts: 25 Hz is plenty, and every Python
        # node that follows TF reads each of these messages
        self.odom_count += 1
        if self.odom_count % 2:
            self.publish_odom(msg)
            return
        x, y, yaw = offset(self.est.pose(), wheel)
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = self.fused_frame
        tf.child_frame_id = self.odom_frame
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation = quaternion(yaw)
        self.tf.sendTransform(tf)
        self.publish_odom(msg)

    def publish_odom(self, msg):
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
