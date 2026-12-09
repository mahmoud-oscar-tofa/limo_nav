"""Shared bits of the navigation tests: pose sources and CSV output."""
import csv
import json
import math
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

FRONT_EDGE = 0.161   # base_link -> front of the robot (m)
LASER_X = 0.103      # base_link -> LiDAR (m)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Sensors:
    """Latest /odom, /scan, /sim/ground_truth and TF map -> base_link for a node."""

    def __init__(self, node):
        self.node = node
        self.odom = None
        self.scan = None
        self.truth = None
        node.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        node.create_subscription(Odometry, '/sim/ground_truth', lambda m: setattr(self, 'truth', m), 10)
        node.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, node)

    def speed(self):
        return 0.0 if self.odom is None else self.odom.twist.twist.linear.x

    def odom_xy(self):
        p = self.odom.pose.pose.position
        return p.x, p.y

    def truth_pose(self):
        """True (x, y, yaw) in the sim world, or None on the real robot / with odom:=exact."""
        if self.truth is None:
            return None
        p = self.truth.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def map_pose(self):
        # No timeout: waiting inside the lookup would block this single-threaded node, so it would
        # stop receiving /tf while it waits for /tf. Callers spin and ask again instead.
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def front_gap(self, half_angle=math.radians(5)):
        """Distance from the robot's front edge to the nearest LiDAR return straight ahead."""
        s = self.scan
        if s is None:
            return None
        ahead = [r for i, r in enumerate(s.ranges)
                 if abs(s.angle_min + i * s.angle_increment) <= half_angle and s.range_min < r < s.range_max]
        return min(ahead) - (FRONT_EDGE - LASER_X) if ahead else math.inf


class Pause:
    """/safety/pause (the test client's Pause, limo_server pause()): tests stop what they do and wait
    while it is on, and leave the pause out of their times."""

    def __init__(self, node):
        self.on = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Bool, '/safety/pause', lambda m: setattr(self, 'on', m.data), qos)

    def wait(self, node):
        """If paused: wait until resumed; returns the node-time seconds it waited (0 if not paused)."""
        if not self.on:
            return 0.0
        t = now(node)
        print('   paused: waiting', flush=True)
        while self.on:
            rclpy.spin_once(node, timeout_sec=0.1)
        print('   resumed', flush=True)
        return now(node) - t


def pause_of(node):
    """The node's Pause watcher (made once)."""
    if not hasattr(node, '_limo_pause'):
        node._limo_pause = Pause(node)
    return node._limo_pause


def now(node):
    """Node clock in s: sim time with use_sim_time:=true, so timeouts mean the same at any sim speed."""
    return node.get_clock().now().nanoseconds * 1e-9


def init(argv):
    """rclpy.init with the ROS args of argv; returns the remaining script args."""
    rclpy.init(args=argv)
    return rclpy.utilities.remove_ros_args(argv)[1:]


def wait_clock(node, timeout=30.0):
    """Until the node clock runs (sim time: the first /clock has arrived). False after timeout wall s."""
    return wait_for(node, lambda: now(node) > 0.0, timeout)


def spin_for(node, seconds, wall_limit=60.0):
    """Spin for seconds of node time; never longer than wall_limit wall s (if /clock stops coming)."""
    wait_clock(node)
    end = now(node) + seconds
    wall_end = time.monotonic() + wall_limit
    while now(node) < end and time.monotonic() < wall_end:
        rclpy.spin_once(node, timeout_sec=0.02)


def wait_for(node, check, timeout=10.0):
    """Wall-clock timeout: also works before /clock arrives."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if check():
            return True
    return False


def write_csv(name, header, rows):
    os.makedirs('results', exist_ok=True)
    path = os.path.join('results', name)
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    print(f'wrote {path}')
    return path


def result(test, **fields):
    """One measurement as a 'RESULT {json}' line: run_tests.py on the laptop reads these from the
    robot's log to draw its charts (the CSV files stay on the robot)."""
    print('RESULT ' + json.dumps({'test': test, **fields}), flush=True)


def summary(label, values):
    values = [v for v in values if v is not None and not math.isnan(v)]
    if not values:
        print(f'{label}: no data')
        return
    mean = sum(values) / len(values)
    print(f'{label}: n={len(values)} mean={mean:.3f} min={min(values):.3f} max={max(values):.3f}')
