#!/usr/bin/env python3
"""The map Nav2 plans on: slam_toolbox's /map kept up to date with what the LiDAR sees now, plus the
walls the LiDAR cannot see.

  /map (slam_toolbox)    -> /map_live          global costmap, static layer
  /nav/bump (bump_guard) -> /nav/virtual_map   local costmap, static layer: the virtual walls only
  /scan                  -> /scan_clearing     both costmaps' obstacle layers, clearing only

Moved objects. slam_toolbox's map keeps what stood there while mapping: a box that has been carried
away since stays an obstacle in /map, and an obstacle layer cannot clear a static map. So every scan
is traced through the map. Where beams pass straight through an occupied cell and hit something at
least `beyond` m further on, the cell gets a vote. After `votes` scans it is free in /map_live; as soon
as a beam ends on it again, it is an obstacle again. Only thin crossings vote (at most `max_crossing`
m of occupied cells along a beam), so a beam that grazes a wall lengthwise does not erase the wall
when the localization is a few cm off.

New objects are marked by the obstacle layers from /scan, and /scan_clearing lets them clear those
marks once the objects are gone. The LiDAR driver gives 0.0 for "no return": open space or out of
range, but also random single beams on dark or shiny surfaces (12 % of the beams on the real robot).
/scan_clearing turns runs of at least `min_run` such beams into inf, which the obstacle layers
(inf_is_valid) trace as free up to their raytrace range. Single 0.0 beams stay 0.0 (ignored), and a
cell that any beam marks stays marked: Nav2 clears first, then marks.

Virtual walls (bump_guard: something lower than the LiDAR stopped the robot): lethal in /map_live and
/nav/virtual_map until this node stops. Scans never clear them.
  ros2 service call /live_map/clear_virtual std_srvs/srv/Trigger     removes them all
"""
import array
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PolygonStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from live_map_core import Grid, LiveGrid, clearing_ranges  # noqa: E402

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
                             max_crossing=p('max_crossing', 0.15).value, max_trace=p('max_trace', 4.0).value)
        self.header = None
        self.dirty = False
        self.scans = 0
        self.freed_count = 0

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.live_pub = self.create_publisher(OccupancyGrid, '/map_live', LATCHED)
        self.virtual_pub = self.create_publisher(OccupancyGrid, '/nav/virtual_map', LATCHED)
        self.clear_pub = self.create_publisher(LaserScan, '/scan_clearing', qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PolygonStamped, '/nav/bump', self.on_bump, 10)
        self.create_service(Trigger, '~/clear_virtual', self.on_clear)
        self.create_timer(self.publish_period, self.publish_if_changed)

    # -------------------------------------------------- input

    def on_map(self, msg):
        i = msg.info
        grid = Grid(i.resolution, i.origin.position.x, i.origin.position.y, i.width, i.height)
        self.live.set_map(grid, msg.data)
        self.header = msg.header
        self.publish()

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

    def on_bump(self, msg):
        if msg.header.frame_id != self.map_frame:
            self.get_logger().warn(f'bump in {msg.header.frame_id}, not {self.map_frame}: ignored')
            return
        self.live.add_virtual((pt.x, pt.y) for pt in msg.polygon.points)
        self.get_logger().warn(f'virtual wall added ({len(msg.polygon.points)} points), '
                               f'{len(self.live.virtual)} points in all')
        self.publish()

    def on_clear(self, request, response):
        n = self.live.clear_virtual()
        self.publish()
        response.success, response.message = True, f'removed {n} virtual wall points'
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
        self.live_pub.publish(self.grid_msg(self.live.live()))
        self.virtual_pub.publish(self.grid_msg(self.live.virtual_only()))
        freed = int(self.live.freed().sum())
        if abs(freed - self.freed_count) >= 5 or (freed == 0) != (self.freed_count == 0):  # no 8 <-> 9 flicker
            self.get_logger().info(f'{freed} cells of the map are free now (the LiDAR sees through them)')
            self.freed_count = freed


def main():
    rclpy.init()
    node = LiveMap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:   # a second Ctrl-C (ros2 launch sends one too) while closing down
            pass


if __name__ == '__main__':
    main()
