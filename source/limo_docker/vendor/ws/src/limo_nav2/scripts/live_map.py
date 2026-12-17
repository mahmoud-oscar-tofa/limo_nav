#!/usr/bin/env python3
"""The map Nav2 plans on: slam_toolbox's /map kept up to date with what the LiDAR sees now, plus the
walls the LiDAR cannot see.

  /map (slam_toolbox)    -> /map_live          global costmap, static layer (and the UI's map)
  /nav/bump (bump_guard) -> /nav/virtual_map   local costmap, static layer: what the LiDAR cannot see
  /depth/low_obstacles, /depth/floor (depth_obstacles)
  /scan                  -> /scan_clearing     both costmaps' obstacle layers, clearing only

The map is tidied up first: unknown holes of a few cells in free space (gaps between beams) are free. Occupied spots of one or two cells stay: the leg of a chair looks like that. One that
was only a stray return goes as a moved object does: the beams pass through it.

Moved objects. slam_toolbox's map keeps what stood there while mapping: a box that has been carried
away since stays an obstacle in /map, and an obstacle layer cannot clear a static map. So every scan
is traced through the map. Where beams pass straight through an occupied cell and hit something at
least `beyond` m further on, the cell gets a vote. After `votes` scans it is free in /map_live; as soon
as a beam ends on it again, it is an obstacle again. Only thin crossings vote (at most `max_crossing`
m of occupied cells along a beam), so a beam that grazes a wall lengthwise does not erase the wall
when the localization is a few cm off.

New objects. A free cell of the map on which beams end in `add_votes` scans (+2 per scan, -1 for each
scan whose beam passes through it) is an obstacle in /map_live, so the map follows what changed.
Cells within 10 cm of the map's walls never count (the localization is a few cm off at times).
Scattered returns (legs: a beam ends on them now and then, the others pass beside): `cluster_hits` returns of
several scans within `cluster_radius` cells make an obstacle in /map_live and /nav/virtual_map; they fade with
time (`stray_decay`), not with beams passing by.
The costmaps' obstacle layers mark new objects from /scan too, and /scan_clearing lets them clear
those marks once the objects are gone. The LiDAR driver gives 0.0 for "no return": open space or out of
range, but also random single beams on dark or shiny surfaces (12 % of the beams on the real robot).
/scan_clearing turns runs of at least `min_run` such beams into inf, which the obstacle layers
(inf_is_valid) trace as free up to their raytrace range. Single 0.0 beams stay 0.0 (ignored), and a
cell that any beam marks stays marked: Nav2 clears first, then marks.

Low obstacles (depth_obstacles: the depth camera sees something lower than the LiDAR, a stick): +2
per depth frame that shows it, -1 per frame that shows floor there; from `low_votes` (6: about three
frames that agree; with 2 a single noisy frame on a speckled floor left a phantom for good) lethal in
/map_live and /nav/virtual_map. The LiDAR passes over them, so scans never clear them, and they stay
when the robot is so close that the camera no longer sees them.

Points, no lines: an occupied cell is always one the LiDAR measured, walls are not redrawn. Tables,
chairs and boxes are in /map_live, the robot must not drive into them. /map/clean (OccupancyGrid,
latched) has only the points of the walls (limo_mapping.walls.wall_points), for the UI.

Furniture the camera recognised (/objects: chairs, couches, ...): the floor it stands on is occupied in
/map_live. The LiDAR only sees the legs, some of them only now and then.

Narrow gaps (`min_gap`, 0.5 m, /nav/min_gap changes it): between two obstacles closer together than this,
the legs of a chair or a table for example, /map_live is occupied, so no path leads through. The LIMO
would fit between many of them, but with a few cm of error in its position it touches them, and it
cannot turn round in there. Doorways (0.7 m and more) stay open.

Pushing (/nav/padding is 0, "Distance to walls" on the page): only the walls (wall_points) and the virtual
walls stay lethal. Everything else in /map_live gets PUSHABLE, a high cost that a path may cross, and
/nav/virtual_map has the walls too, because the costmaps' obstacle layers are off then (limo_server).

Kept across restarts (`edits_file`): the cells the LiDAR sees through (a wall that is not there) and
the new obstacles are written to a JSON file every `edits_period` s and when the node stops, and
read back when the map comes in. They correct themselves as at runtime: a beam ending on a freed
cell makes it a wall again.

Virtual walls (bump_guard: something lower than the LiDAR stopped the robot): lethal in /map_live and
/nav/virtual_map until this node stops. Scans never clear them.
  ros2 service call /live_map/clear_virtual std_srvs/srv/Trigger     removes them and the low obstacles
"""
import array
import json
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PolygonStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from live_map_core import OCCUPIED, Grid, LiveGrid, clearing_ranges  # noqa: E402

try:
    from limo_mapping.walls import fill_holes, wall_points
except ImportError:                 # limo_mapping not built: the map stays as slam_toolbox draws it
    wall_points = None

FURNITURE = {'chair', 'couch', 'bench', 'potted plant', 'suitcase', 'refrigerator', 'toilet'}   # stands on the floor
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q):
    return np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LiveMap(Node):
    def __init__(self):
        super().__init__('live_map')
        p = self.declare_parameter
        self.map_frame = p('map_frame', 'map').value
        self.every = p('every_nth_scan', 2).value          # 10 Hz LiDAR -> traced at 5 Hz
        self.min_run = p('min_run', 5).value
        self.publish_period = p('publish_period', 1.0).value
        self.live = LiveGrid(votes=p('votes', 10).value, beyond=p('beyond', 0.3).value,
                             max_crossing=p('max_crossing', 0.15).value, max_trace=p('max_trace', 4.0).value,
                             add_votes=p('add_votes', 5).value, add_range=p('add_range', 3.0).value,
                             low_votes=p('low_votes', 6).value, min_gap=p('min_gap', 0.5).value,
                             cluster_hits=p('cluster_hits', 4).value, cluster_radius=p('cluster_radius', 2).value,
                             stray_decay=p('stray_decay', 25).value)
        self.base_frame = p('base_frame', 'base_footprint').value
        self.floor = None
        self.low_count = 0
        self.robot_at = (0.0, 0.0)
        self.robot_radius = p('robot_radius', 0.22).value     # m: half the LIMO's diagonal, + 2 cm
        self.furniture_margin = p('furniture_margin', 0.15).value   # m added around chairs and other furniture
        self.header = None
        self.last_grid, self.last_map = None, 0.0       # the last /map it worked on, and when
        self.push = False                   # the distance to walls is 0: it may push things
        # the value (0..64) of free map cells the depth camera has not seen as bare floor: a small cost, so
        # Nav2 plans over the floor the camera saw (10: a cost of about 25 of 254)
        self.unseen_cost = p('unseen_cost', 10).value
        self.trouble_radius = p('trouble_radius', 0.35).value   # m: a new trouble zone (grows when it happens again)
        self.dirty = False
        self.scans = 0
        self.freed_count = 0
        self.edits_file = os.path.expanduser(p('edits_file', '').value)
        self.edits_loaded = False
        self.saved_edits = None

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.live_pub = self.create_publisher(OccupancyGrid, '/map_live', LATCHED)
        self.virtual_pub = self.create_publisher(OccupancyGrid, '/nav/virtual_map', LATCHED)
        self.clear_pub = self.create_publisher(LaserScan, '/scan_clearing', qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PolygonStamped, '/nav/bump', self.on_bump, 10)
        self.create_subscription(PointStamped, '/nav/trouble', self.on_trouble, 10)
        self.create_subscription(PointCloud2, '/depth/floor', self.on_floor, 5)
        self.create_subscription(PointCloud2, '/depth/low_obstacles', self.on_low, 5)
        self.create_subscription(PointCloud2, '/depth/overhead', self.on_overhead, 5)
        self.create_subscription(String, '/explore/style', self.on_style, LATCHED)
        self.create_service(Trigger, '~/clear_virtual', self.on_clear)
        self.create_subscription(String, '/map/event', self.on_map_event, 10)
        self.create_subscription(Float32, '/nav/min_gap', self.on_min_gap, LATCHED)
        self.create_subscription(Float32, '/nav/padding', self.on_padding, LATCHED)
        try:
            from vision_msgs.msg import Detection3DArray
            self.create_subscription(Detection3DArray, '/objects', self.on_objects, LATCHED)
        except ImportError:                 # no detector either then
            pass
        self.clean_pub = self.create_publisher(OccupancyGrid, '/map/clean', LATCHED)
        self.create_timer(self.publish_period, self.publish_if_changed)
        self.create_timer(p('edits_period', 30.0).value, self.save_edits)     # without a file: nothing

    # -------------------------------------------------- input

    def on_map(self, msg):
        i = msg.info
        grid = Grid(i.resolution, i.origin.position.x, i.origin.position.y, i.width, i.height)
        # mapping sends one every second, and finding the walls is slow: every second one will do,
        # unless the map grew
        now = time.monotonic()
        if self.live.grid is not None and grid.same(self.last_grid) and now - self.last_map < 1.8:
            return
        self.last_grid, self.last_map = grid, now
        data = np.asarray(msg.data, dtype=np.int8).reshape(i.height, i.width)
        walls = None
        if wall_points is not None:
            data = fill_holes(data)
            points = wall_points(data, i.resolution)
            walls = points >= OCCUPIED
            self.clean_pub.publish(OccupancyGrid(header=msg.header, info=i, data=array.array(
                'b', points.tobytes())))
        self.live.set_map(grid, data, raw=data, walls=walls)
        self.header = msg.header
        if self.edits_file and not self.edits_loaded:
            self.edits_loaded = True
            try:
                with open(self.edits_file, encoding='utf-8') as f:
                    n = self.live.import_edits(json.load(f))
                self.get_logger().info(f'{n} map edits from {self.edits_file}')
            except FileNotFoundError:
                pass
            except (OSError, ValueError) as e:
                self.get_logger().warn(f'map edits not read ({e})')
        self.publish()

    def on_objects(self, msg):
        things = []
        for d in msg.detections:
            best = max(d.results, key=lambda r: r.hypothesis.score, default=None)
            if best is not None and best.hypothesis.class_id in FURNITURE:
                at = d.bbox.center.position
                # plus furniture_margin: the robot keeps away from chairs, their legs and the person on them
                # at least 0.3 m: a chair's feet stand out about that far from its middle, under the LiDAR,
                # and the robot drove up onto them (the size seen is often only the seat or one leg)
                things.append((at.x, at.y, min(max(d.bbox.size.x / 2, 0.3), 0.45) + self.furniture_margin))
        if things != self.live.things:
            self.live.things = things
            self.dirty = True

    def on_min_gap(self, msg):
        if msg.data != self.live.min_gap:
            self.live.min_gap = msg.data
            self.dirty = True

    def on_padding(self, msg):
        push = msg.data <= 0
        if push != self.push:
            self.push = push
            self.dirty = True
            self.get_logger().warn('pushing: only walls block the way now' if push else 'not pushing any more')

    def on_map_event(self, msg):
        """Another map was opened (limo_mapping sessions): what was learnt about the old one is void."""
        event = json.loads(msg.data)
        if event['event'] != 'opened':
            return
        self.save_edits()
        self.live.clear_virtual()
        self.live.grid = None               # set_map starts counting from nothing
        self.low_count, self.dirty = 0, False
        self.edits_file = event['map'] + '.edits.json' if event['map'] else ''
        self.edits_loaded, self.saved_edits = False, None

    def save_edits(self):
        if not self.edits_file or self.live.grid is None:
            return
        edits = self.live.export_edits()
        if edits == self.saved_edits:
            return
        tmp = self.edits_file + '.tmp'
        try:
            os.makedirs(os.path.dirname(self.edits_file) or '.', exist_ok=True)
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump(edits, f)
            os.replace(tmp, self.edits_file)         # never a half-written file
            self.saved_edits = edits
        except OSError as e:
            self.get_logger().warn(f'map edits not saved ({e})')

    def on_scan(self, msg):
        clear = LaserScan(header=msg.header, angle_min=msg.angle_min, angle_max=msg.angle_max,
                          angle_increment=msg.angle_increment, time_increment=msg.time_increment,
                          scan_time=msg.scan_time, range_min=msg.range_min, range_max=msg.range_max)
        clear.ranges = clearing_ranges(msg.ranges, msg.range_min, msg.range_max, self.min_run).tolist()
        self.clear_pub.publish(clear)

        self.scans += 1
        if self.live.grid is None or self.scans % self.every:
            return
        try:
            t = self.tf.lookup_transform(self.map_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                                         timeout=Duration(seconds=0.05))
        except TransformException:
            return
        r = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + msg.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        yaw = yaw_of(t.transform.rotation)
        if self.live.add_scan(t.transform.translation.x, t.transform.translation.y, angles[ok] + yaw, r[ok]):
            self.dirty = True

    def on_floor(self, msg):
        self.floor = msg          # depth_obstacles publishes floor, then the low obstacles of the same frame

    def to_map(self, msg):
        """(x, y) map points of a PointCloud2, at its stamp. None if that transform is not there."""
        if msg.width * msg.height == 0:
            return np.zeros((0, 2))
        try:
            t = self.tf.lookup_transform(self.map_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                                         timeout=Duration(seconds=0.05))
        except TransformException:
            return None
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y'))
        self.robot_at = (t.transform.translation.x, t.transform.translation.y)
        yaw = yaw_of(t.transform.rotation)
        c, s = np.cos(yaw), np.sin(yaw)
        return np.stack([t.transform.translation.x + c * pts[:, 0] - s * pts[:, 1],
                         t.transform.translation.y + s * pts[:, 0] + c * pts[:, 1]], axis=1)

    def on_overhead(self, msg):
        if self.live.grid is None:
            return
        tables = self.to_map(msg)
        if tables is not None and self.live.add_tables(tables) and self.live.tables:
            self.dirty = True

    def on_style(self, msg):
        """The page's tickboxes (JSON): "tables" keeps the robot out from under tables."""
        try:
            tables = bool(json.loads(msg.data).get('tables', False))
        except (ValueError, AttributeError):
            return
        if tables != self.live.tables:
            self.live.tables = tables
            self.dirty = True
            self.get_logger().info('tables: kept out from under them' if tables else 'tables: may drive under them')

    def on_low(self, msg):
        if self.live.grid is None:
            return
        low = self.to_map(msg)
        floor = self.to_map(self.floor) if self.floor is not None and self.floor.header.stamp == msg.header.stamp \
            else np.zeros((0, 2))
        if low is None or floor is None:
            return
        self.live.free_robot(*self.robot_at, self.robot_radius)
        if self.live.add_low(low, floor):
            self.dirty = True
            n = int(self.live.low_cells().sum())
            if n >= self.low_count + 5 or (n and not self.low_count):     # not every cell, every frame
                self.get_logger().warn(f'depth camera: something lower than the LiDAR, {n} cells in the map')
                self.low_count = n
            elif n < self.low_count:
                self.low_count = n

    def on_bump(self, msg):
        if msg.header.frame_id != self.map_frame:
            self.get_logger().warn(f'bump in {msg.header.frame_id}, not {self.map_frame}: ignored')
            return
        self.live.add_virtual((pt.x, pt.y) for pt in msg.polygon.points)
        self.get_logger().warn(f'virtual wall added ({len(msg.polygon.points)} points), '
                               f'{len(self.live.virtual)} points in all')
        self.publish()

    def on_trouble(self, msg):
        """The robot got stuck, held or wedged there: a zone it never plans into again (kept with the map)."""
        if msg.header.frame_id != self.map_frame:
            self.get_logger().warn(f'trouble in {msg.header.frame_id}, not {self.map_frame}: ignored')
            return
        r = self.live.add_trouble(msg.point.x, msg.point.y, self.trouble_radius)
        self.get_logger().warn(f'trouble at ({msg.point.x:.2f}, {msg.point.y:.2f}): kept out of {r:.2f} m '
                               f'around it, {len(self.live.trouble)} zones')
        self.publish()
        self.save_edits()

    def on_clear(self, request, response):
        n = self.live.clear_virtual()
        low = self.live.clear_low()
        self.low_count = 0
        self.publish()
        response.success, response.message = True, (f'removed {n} virtual wall points and trouble zones and '
                                                     f'{low} low obstacle cells')
        return response

    # -------------------------------------------------- output

    def publish_if_changed(self):
        if self.dirty:
            self.publish()

    def grid_msg(self, data):
        g = self.live.grid
        msg = OccupancyGrid()
        msg.header.frame_id = self.header.frame_id or self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = g.res
        msg.info.width, msg.info.height = g.width, g.height
        msg.info.origin.position.x, msg.info.origin.position.y = g.ox, g.oy
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array('b', data.astype(np.int8).tobytes())    # fast; a list is slow for big maps
        return msg

    def publish(self):
        if self.live.grid is None:
            return
        self.dirty = False
        try:
            t = self.tf.lookup_transform(self.map_frame, self.base_frame, Time()).transform.translation
            robot = (t.x, t.y)
        except TransformException:
            robot = None
        self.live_pub.publish(self.grid_msg(self.live.live(robot, robot_radius=self.robot_radius, push=self.push,
                                                                 unseen=self.unseen_cost)))
        self.virtual_pub.publish(self.grid_msg(self.live.virtual_only(self.push, robot, self.robot_radius)))
        freed = int(self.live.freed().sum())
        added = int(self.live.added().sum())
        if abs(freed + added - self.freed_count) >= 5 or (freed + added == 0) != (self.freed_count == 0):
            self.get_logger().info(f'map changed: {freed} cells free now (the LiDAR sees through them), '
                                   f'{added} cells new obstacles')               # no 8 <-> 9 flicker
            self.freed_count = freed + added


def main():
    rclpy.init()
    node = LiveMap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.save_edits()
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:   # a second Ctrl-C (ros2 launch sends one too) while closing down
            pass


if __name__ == '__main__':
    main()
