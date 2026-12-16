"""Determine where the robot is on the map, and correct it when the surroundings say it is wrong.

slam_toolbox (localization mode) tracks the pose from a starting guess; it never checks that guess,
and a jump (wheels slipping, the robot carried, a bad match in a corridor) stays. This node:

- At start: matches the scan against the whole map (relocalize_core.global_search) and puts the
  robot there (/initialpose for slam_toolbox). Nothing is assumed: until a match is clear, the state
  is not "localized" and mission_control does not drive. When two places fit about equally (a
  symmetric room), the state is "ambiguous" until the robot is driven somewhere that tells the two
  apart (the gamepad, or a goal from the app); the search runs again every `check_period` s. With
  `turn_when_ambiguous` true it turns once on the spot instead (`turn_speed` on `turn_topic`,
  through twist_mux and the collision monitor) and matches the full turn's 360 deg of points; off
  by default: the LIMO's wheels scrub and it barely turns on the spot.
- While running: every `check_period` s the current pose is scored against the map. When the score
  stays below `lost` for `lost_time` s, a nearby search (+-0.5 m, +-20 deg) and then the whole map is
  searched; a pose that fits clearly better (Verdict.correct) replaces it. Otherwise the state is
  "lost" until one does.

Publishes /localization/status (std_msgs/String, JSON):
  {"state": "searching" | "turning" | "localized" | "lost" | "ambiguous", "score": 0..1,
   "pose": [x, y, yaw] | null, "corrections": n, "text": "..."}
  ros2 service call /relocalize/now std_srvs/srv/Trigger      search the whole map again now
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from limo_mapping.relocalize_core import (MapModel, Match, Verdict, global_search, local_search, scan_points,
                                          subsample, transform)

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Relocalize(Node):
    def __init__(self):
        super().__init__('relocalize')
        p = self.declare_parameter
        self.map_frame = p('map_frame', 'map').value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.check_period = p('check_period', 1.0).value
        self.lost_time = p('lost_time', 3.0).value
        self.turn_speed = p('turn_speed', 0.5).value
        self.turn_when_ambiguous = p('turn_when_ambiguous', False).value
        self.verdict = Verdict(good=p('good', 0.5).value, lost=p('lost', 0.3).value,
                               better=p('better', 0.15).value, margin=p('margin', 0.06).value)
        self.model = None
        self.scan = None                # (points in base frame, stamp)
        self.state, self.score, self.pose, self.corrections = 'searching', 0.0, None, 0
        self.text = 'waiting for the map and a scan'
        self.low_since = None
        self.turn = None                # turning: {'start': odom pose, 'points': [], 'until': t}
        self.search_now = True

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.status_pub = self.create_publisher(String, '/localization/status', LATCHED)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.turn_pub = self.create_publisher(Twist, p('turn_topic', '/nav/recovery_cmd_vel').value, 10)
        self.create_subscription(OccupancyGrid, p('map_topic', '/map').value, self.on_map, LATCHED)
        scans, checks = MutuallyExclusiveCallbackGroup(), MutuallyExclusiveCallbackGroup()
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data, callback_group=scans)
        self.create_service(Trigger, '~/now', self.on_now)
        self.create_timer(self.check_period, self.tick, callback_group=checks)
        self.create_timer(0.1, self.turn_tick, callback_group=scans)
        self.publish_status()

    # -------------------------------------------------- input

    def on_map(self, msg):
        i = msg.info
        grid = np.asarray(msg.data, dtype=np.int16).reshape(i.height, i.width)
        self.model = MapModel(grid, i.resolution, i.origin.position.x, i.origin.position.y)

    def lookup(self, target, source, stamp):
        try:
            t = self.tf.lookup_transform(target, source, stamp, timeout=Duration(seconds=0.1))
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def on_scan(self, msg):
        laser = self.lookup(self.base_frame, msg.header.frame_id, Time())
        if laser is None:
            return
        pts = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, laser)
        stamp = Time.from_msg(msg.header.stamp)
        self.scan = (pts, stamp)
        if self.turn is not None:
            odom = self.lookup(self.odom_frame, self.base_frame, stamp)
            if odom is not None:
                self.turn['points'].append(transform(subsample(pts, 120), *odom))

    def on_now(self, request, response):
        self.search_now = True
        response.success, response.message = True, 'searching the whole map'
        return response

    # -------------------------------------------------- the checks

    def tick(self):
        if self.model is None or self.scan is None or self.turn is not None:
            return
        pts, stamp = self.scan
        if len(pts) < 20:
            return
        if self.search_now or self.state in ('searching', 'ambiguous'):
            self.search_now = False
            self.global_fix(pts, stamp, first=self.state != 'localized')
            return
        current = self.lookup(self.map_frame, self.base_frame, stamp)
        if current is None:
            return
        self.pose = current
        self.score = self.model.score(pts, current)
        if self.score >= self.verdict.lost:
            self.low_since = None
            if self.state == 'lost':
                self.set_state('localized', 'the map fits again')
            self.publish_status()
            return
        now = time.monotonic()
        self.low_since = self.low_since or now
        if now - self.low_since < self.lost_time:
            self.publish_status()
            return
        near = local_search(self.model, pts, current, xy=0.5, xy_step=0.05, ang=math.radians(20),
                            ang_step=math.radians(2))
        near = local_search(self.model, pts, (near.x, near.y, near.yaw))
        if self.verdict.correct(self.score, near):
            self.apply(near, stamp, f'corrected nearby: was {self.score:.2f}, now {near.score:.2f}')
            return
        self.global_fix(pts, stamp, first=False)

    def global_fix(self, pts, stamp, first):
        best, other = global_search(self.model, pts)
        if self.verdict.accept_global(best, other) and (first or self.verdict.correct(self.score, best)):
            self.apply(best, stamp, 'found on the map' if first else
                       f'corrected: the map fits {best.score:.2f} there, {self.score:.2f} here')
            return
        if best is not None and best.score >= self.verdict.good and not self.turn_when_ambiguous:
            self.set_state('ambiguous', f'{best.score:.2f} at ({best.x:.1f}, {best.y:.1f}) and '
                           f'{other.score:.2f} at ({other.x:.1f}, {other.y:.1f}) fit about equally: '
                           'drive it a little to tell them apart')
        elif best is not None and best.score >= self.verdict.good:
            self.start_turn(f'{best.score:.2f} at ({best.x:.1f}, {best.y:.1f}) and '
                            f'{other.score:.2f} at ({other.x:.1f}, {other.y:.1f}) fit about equally')
        else:
            self.set_state('lost' if not first else 'searching',
                           f'nothing on the map fits this scan (best {best.score if best else 0:.2f})')

    def start_turn(self, why):
        start = self.lookup(self.odom_frame, self.base_frame, Time())
        if start is None:
            return
        period = 2 * math.pi / max(self.turn_speed, 0.1)
        self.turn = {'start': start, 'points': [], 'until': time.monotonic() + period * 1.05}
        self.set_state('turning', f'{why}: turning once to see all around')

    def turn_tick(self):
        if self.turn is None:
            return
        if time.monotonic() < self.turn['until']:
            t = Twist()
            t.angular.z = float(self.turn_speed)
            self.turn_pub.publish(t)
            return
        self.turn_pub.publish(Twist())
        turn, self.turn = self.turn, None
        if not turn['points'] or self.scan is None:
            self.set_state('ambiguous', 'no scans while turning')
            return
        # all points in the frame of the robot now (its last odom pose)
        now_odom = self.lookup(self.odom_frame, self.base_frame, Time())
        if now_odom is None:
            return
        cloud = np.concatenate(turn['points'])
        x, y, a = now_odom
        c, s = math.cos(-a), math.sin(-a)
        rel = np.stack([c * (cloud[:, 0] - x) - s * (cloud[:, 1] - y), s * (cloud[:, 0] - x) + c * (cloud[:, 1] - y)], 1)
        best, other = global_search(self.model, subsample(rel, 900))
        if self.verdict.accept_global(best, other):
            self.apply(best, self.scan[1], 'found on the map after turning once')
        else:
            self.set_state('ambiguous', 'still two places fit: move the robot a bit (by hand or teleop) '
                                        'and it tries again')

    # -------------------------------------------------- output

    def apply(self, m: Match, stamp, text):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = m.x, m.y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(m.yaw / 2), math.cos(m.yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05 ** 2
        msg.pose.covariance[35] = math.radians(3) ** 2
        self.init_pub.publish(msg)
        if self.state == 'localized':
            self.corrections += 1
        self.pose, self.score, self.low_since = (m.x, m.y, m.yaw), m.score, None
        self.set_state('localized', text)
        self.get_logger().info(f'{text}: ({m.x:.2f}, {m.y:.2f}, {math.degrees(m.yaw):.0f} deg)')

    def set_state(self, state, text):
        if (state, text) != (self.state, self.text):
            if state in ('lost', 'ambiguous'):      # two lines: rclpy refuses two severities from one line
                self.get_logger().warn(f'{state}: {text}')
            else:
                self.get_logger().info(f'{state}: {text}')
        self.state, self.text = state, text
        self.publish_status()

    def publish_status(self):
        pose = [round(v, 3) for v in self.pose] if self.pose else None
        self.status_pub.publish(String(data=json.dumps({
            'state': self.state, 'score': round(self.score, 3), 'pose': pose,
            'corrections': self.corrections, 'text': self.text})))


def main():
    rclpy.init()
    node = Relocalize()
    executor = MultiThreadedExecutor(num_threads=2)     # scans keep coming in while a search runs
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.turn_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
