"""Keeps one map while the robot is carried around, switched on somewhere else, or maps a second room.

slam_toolbox can only map in one go: it trusts the odometry, so a robot that is picked up and put
down elsewhere draws the room a second time on top of the first. This node sits between slam_toolbox
and everything else:

    slam_toolbox: /map_slam, frame slam_map  ->  sessions: /map, frame map  ->  Nav2, missions, the UI
    TF:  map -> slam_map (here) -> odom_fused (slam_toolbox) -> odom -> base_footprint

- Carried away: scans that do not fit the ones before (sessions_core.JumpDetector), or a call of
  ~/moved. The map as it was before the jump is frozen, slam_toolbox starts an empty one, and the
  scan is looked up on the frozen map. Found: the new piece is laid exactly where it belongs.
- Not found (another room, an unmapped corner): the robot maps a piece of its own, "separate", and
  keeps comparing it with the frozen map. Once the two overlap clearly they are joined. Until then
  the piece lies FAR metres off in the map frame, so nothing mixes up the two.
- base_map: start from a saved map (save_map or join_maps) instead of an empty one; the robot first
  finds itself on it, and what it sees from then on is added.
- While a base map is there the pose is checked against it and small drift is taken out.

Publishes:
  /map (OccupancyGrid, latched): frozen map and current piece as one. Furniture is in it.
  /localization/status (String, JSON, latched): like relocalize; state searching, localized, lost
    (just moved, looking it up) or separate (on a piece of its own, not joined yet)
  /map/sessions (String, JSON, latched): {"session": n, "separate": bool, "joined": n, "single": bool}
  /map/event (String, JSON): {"event": "separate"}, {"event": "joined", "transform": [dx, dy, dyaw]}
    (what was recorded on the separate piece moves by it), {"event": "dropped"}
  ~/moved (std_srvs/Trigger): I have just moved the robot by hand
"""
import array
import json
import math
import threading
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import Reset
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener

from limo_mapping.relocalize_core import Verdict, global_search, local_search, scan_points
from limo_mapping.sessions_core import (FAR, IDENTITY, JumpDetector, Layer, cloud_around, compose, invert,
                                        match_cloud, merge, model_of, moved, read_map, wall_direction)

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
COSTMAPS = ('/global_costmap/clear_entirely_global_costmap', '/local_costmap/clear_entirely_local_costmap')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Sessions(Node):
    def __init__(self):
        super().__init__('sessions')
        p = lambda name, value: self.declare_parameter(name, value).value   # noqa: E731
        self.map_frame, self.slam_frame = p('map_frame', 'map'), p('slam_frame', 'slam_map')
        self.odom_frame, self.base_frame = p('odom_frame', 'odom_fused'), p('base_frame', 'base_footprint')
        self.give_up = p('give_up', 8.0)            # s of looking it up before it starts a separate piece
        self.join_period = p('join_period', 3.0)    # s between attempts to join
        self.align_period = p('align_period', 5.0)  # s between checks of the pose against the base map
        self.verdict = Verdict(good=p('good', 0.5), lost=p('lost', 0.3), better=p('better', 0.15),
                               margin=p('margin', 0.06))
        base_map = p('base_map', '')

        self.lock = threading.RLock()
        self.base = read_map(base_map) if base_map else None    # frozen, in the map frame
        self.base_model = self.base_partial = self.base_direction = None
        self.live = None                    # slam_toolbox's map of this session, in slam_map
        self.history = deque(maxlen=4)      # (receive time, Layer): the map before a jump
        self.at = IDENTITY                  # slam_map in map
        self.session, self.joined = 1, 0
        self.state = 'searching' if self.base else 'localized'
        self.text = 'looking where the robot is on the saved map' if self.base else 'mapping from here'
        self.score = 0.0
        self.since = time.monotonic()       # ... this state
        self.checked = 0.0
        self.ignore_until = 0.0             # maps slam_toolbox still sends from before a reset
        self.jump = None                    # time of the last scan before a jump, not handled yet
        self.detector = JumpDetector()
        self.scan = None                    # (points in base_footprint, stamp)
        self.freeze(self.base)

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.tf_out = StaticTransformBroadcaster(self)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', LATCHED)
        self.status_pub = self.create_publisher(String, '/localization/status', LATCHED)
        self.sessions_pub = self.create_publisher(String, '/map/sessions', LATCHED)
        self.event_pub = self.create_publisher(String, '/map/event', 10)
        scans, checks, calls = (MutuallyExclusiveCallbackGroup(), MutuallyExclusiveCallbackGroup(),
                                ReentrantCallbackGroup())
        self.reset_client = self.create_client(Reset, '/slam_toolbox/reset', callback_group=calls)
        self.clear_clients = [self.create_client(ClearEntireCostmap, n, callback_group=calls) for n in COSTMAPS]
        self.create_subscription(OccupancyGrid, p('slam_topic', '/map_slam'), self.on_map, LATCHED,
                                 callback_group=scans)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data, callback_group=scans)
        self.create_service(Trigger, '~/moved', self.on_moved, callback_group=calls)
        self.create_timer(1.0, self.tick, callback_group=checks)
        self.send_tf()
        self.publish_map()
        self.publish_status()

    # -------------------------------------------------- input

    def on_map(self, msg):
        now = time.monotonic()
        if now < self.ignore_until or msg.info.width == 0:
            return
        i = msg.info
        grid = np.array(msg.data, dtype=np.int8).reshape(i.height, i.width)
        layer = Layer(grid, i.resolution, i.origin.position.x, i.origin.position.y)
        with self.lock:
            self.live = layer
            if self.jump is None:
                self.history.append((now, layer))
            if self.state in ('localized', 'separate'):
                self.publish_map()

    def on_scan(self, msg):
        laser = self.lookup(self.base_frame, msg.header.frame_id, Time())
        stamp = Time.from_msg(msg.header.stamp)
        odom = self.lookup(self.odom_frame, self.base_frame, stamp)
        if laser is None or odom is None:
            return
        pts = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, laser)
        with self.lock:
            self.scan = (pts, stamp)
            before = self.detector.update(pts, odom, time.monotonic())
            if before is not None and self.jump is None and self.state in ('localized', 'separate'):
                self.jump = before

    def on_moved(self, request, response):
        with self.lock:
            if self.state in ('localized', 'separate') and self.jump is None:
                self.jump = time.monotonic() - 3.0
                self.told = True
        response.success, response.message = True, 'looking up where the robot is now'
        return response

    told = False        # ~/moved: do not ask the map whether the robot really moved

    # -------------------------------------------------- every second

    def tick(self):
        with self.lock:
            scan, state, jump = self.scan, self.state, self.jump
        if scan is None or len(scan[0]) < 20:
            return
        if jump is not None:
            self.on_jump(jump, *scan)
        elif state in ('searching', 'lost'):
            self.look_up(*scan)
        elif state == 'separate':
            self.try_join(scan[1])
        else:
            self.align(*scan)
        self.publish_status()

    def on_jump(self, before, pts, stamp):
        """The scans do not fit the ones before: freeze the map from before and start a new session,
        unless the current pose still fits that map (someone walked past close by)."""
        with self.lock:
            old = [layer for t, layer in self.history if t <= before] or [layer for _, layer in self.history][:1]
            layer = old[-1] if old else None
        pose = self.lookup(self.slam_frame, self.base_frame, stamp)
        told, self.told = self.told, False
        if layer is not None and pose is not None and not told:
            score = model_of(layer).score(pts, pose)
            if score >= self.verdict.good:
                self.get_logger().info(f'the view changed at once, but the map still fits ({score:.2f})')
                self.jump = None
                return
        self.get_logger().warn('the robot was moved by hand: looking up where it is')
        with self.lock:
            separate = self.state == 'separate'
            if separate:                    # a piece that never found its place: nothing to lay it on
                self.event({'event': 'dropped'})
            elif layer is not None:
                self.freeze(merge(self.base, layer, self.at) if self.base else moved(layer, self.at))
            self.set_state('lost', 'moved by hand: looking up where it is')
        self.publish_status()               # missions and explore stop their goals on it
        self.restart_slam()
        self.jump = None

    def look_up(self, pts, stamp):
        """Where does this scan fit on the frozen map? After give_up s: nowhere, map a separate piece."""
        waited = time.monotonic() - self.since
        if self.base is not None and self.live is not None and self.detector.settled(time.monotonic()):
            best, other = global_search(self.base_model, pts)
            if self.verdict.accept_global(best, other):
                if self.anchor(best, stamp, 'found on the map'):
                    return
            elif best is not None:
                self.text = f'best place so far fits {best.score:.2f}'
        if self.live is not None and (self.base is None or waited > self.give_up):
            with self.lock:
                if self.base is None:       # moved before there was any map: start over here
                    self.at = IDENTITY
                    self.set_state('localized', 'mapping from here')
                else:
                    self.at = (FAR, 0.0, 0.0)
                    self.set_state('separate', 'not on the map: mapping this part until the two overlap')
                    self.event({'event': 'separate'})
                self.jumped()

    def try_join(self, stamp):
        if time.monotonic() - self.checked < self.join_period:
            return
        self.checked = time.monotonic()
        live, pose = self.live, self.lookup(self.slam_frame, self.base_frame, stamp)
        if live is None or pose is None:
            return
        cloud = cloud_around(live, pose)
        if len(cloud) < 60:
            return
        best, other = match_cloud(self.base_partial, self.base_direction, cloud)
        self.score = best.score if best else 0.0
        if self.verdict.accept_global(best, other):
            self.anchor(best, stamp, 'this part overlaps the map: joined')

    def align(self, pts, stamp):
        """Take out drift between this session and the frozen map below it."""
        if self.base is None or time.monotonic() - self.checked < self.align_period:
            self.score = self.score if self.base else 1.0
            return
        self.checked = time.monotonic()
        pose = self.lookup(self.map_frame, self.base_frame, stamp)
        if pose is None:
            return
        self.score = self.base_partial.score(pts, pose)
        near = local_search(self.base_partial, pts, pose, xy=0.4, xy_step=0.05, ang=math.radians(10),
                            ang_step=math.radians(1))
        if self.verdict.correct(self.score, near):
            self.anchor(near, stamp, f'drift of {math.dist(pose[:2], (near.x, near.y)):.2f} m taken out')

    # -------------------------------------------------- changes

    def freeze(self, layer):
        self.base = layer
        if layer is not None:
            self.base_model, self.base_partial = model_of(layer), model_of(layer, partial=True)
            self.base_direction = wall_direction(layer.occupied(), layer.res)

    def anchor(self, match, stamp, text):
        """The robot stands at match on the map: lay slam_map so that it does."""
        slam = self.lookup(self.slam_frame, self.base_frame, stamp)
        if slam is None:
            return False
        with self.lock:
            old, self.at = self.at, compose((match.x, match.y, match.yaw), invert(slam))
            if self.state == 'separate':
                self.joined += 1
                self.event({'event': 'joined', 'transform': list(compose(self.at, invert(old)))})
            self.score = match.score
            self.set_state('localized', text)
            self.jumped()
        self.get_logger().info(f'{text}: ({match.x:.2f}, {match.y:.2f}, {math.degrees(match.yaw):.0f} deg), '
                               f'fits {match.score:.2f}')
        return True

    def restart_slam(self):
        """An empty map in slam_toolbox; its first scan then starts a new slam_map."""
        with self.lock:
            self.live = None
            self.history.clear()
            self.session += 1
            self.ignore_until = math.inf
        done = threading.Event()
        if self.reset_client.wait_for_service(timeout_sec=3.0):
            self.reset_client.call_async(Reset.Request()).add_done_callback(lambda _: done.set())
        if not done.wait(5.0):
            self.get_logger().error('slam_toolbox did not reset: the map may be drawn twice')
        self.ignore_until = time.monotonic() + 0.5
        self.since = time.monotonic()

    def jumped(self):
        """map -> base_footprint has just changed: tell TF, redraw, forget obstacles at the old place."""
        self.send_tf()
        self.publish_map()
        for c in self.clear_clients:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())

    def set_state(self, state, text):
        self.state, self.text, self.since = state, text, time.monotonic()

    # -------------------------------------------------- output

    def lookup(self, target, source, stamp):
        try:
            t = self.tf.lookup_transform(target, source, stamp, timeout=Duration(seconds=0.1))
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def send_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = self.map_frame, self.slam_frame
        t.transform.translation.x, t.transform.translation.y = float(self.at[0]), float(self.at[1])
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.at[2] / 2), math.cos(self.at[2] / 2)
        self.tf_out.sendTransform(t)

    def publish_map(self):
        with self.lock:
            if self.state == 'separate' or self.base is None:
                layer = moved(self.live, self.at) if self.live else None
            elif self.state == 'localized' and self.live is not None:
                layer = merge(self.base, self.live, self.at)
            else:
                layer = self.base
        if layer is None:
            return
        msg = OccupancyGrid()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = layer.res
        msg.info.height, msg.info.width = (int(n) for n in layer.grid.shape)
        msg.info.origin.position.x, msg.info.origin.position.y = float(layer.ox), float(layer.oy)
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array('b', layer.grid.astype(np.int8).tobytes())
        self.map_pub.publish(msg)

    def event(self, what):
        self.event_pub.publish(String(data=json.dumps(what)))

    def publish_status(self):
        pose = self.lookup(self.map_frame, self.base_frame, Time())
        self.status_pub.publish(String(data=json.dumps({
            'state': self.state, 'score': round(self.score, 3), 'text': self.text,
            'pose': [round(v, 3) for v in pose] if pose else None, 'corrections': self.session - 1})))
        self.sessions_pub.publish(String(data=json.dumps({
            'session': self.session, 'separate': self.state == 'separate', 'joined': self.joined,
            'single': self.session == 1 and self.base is None})))


def main():
    rclpy.init()
    node = Sessions()
    executor = MultiThreadedExecutor(num_threads=4)     # scans and maps keep coming in while it searches
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
