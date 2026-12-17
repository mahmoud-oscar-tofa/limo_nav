#!/usr/bin/env python3
"""Obstacles lower than the LiDAR, from the depth camera: a stick, a board, a cable channel.

  /camera/depth/image_raw + camera info -> /depth/obstacles       everything between min_height and
                                                                   max_height over the floor (costmaps)
                                        -> /depth/low_obstacles   the part the LiDAR does not see
                                                                   (live_map keeps it in the map)
                                        -> /depth/floor           cells that show only floor (clearing)
                                        -> /depth/overhead        something 0.35..1 m up with nothing
                                                                   below it: a table top's edge (live_map
                                                                   keeps the robot out when asked to)
                                        -> /depth/freeness        JSON {"bins": [...]}: per slice of the
                                                                   image, left to right, how far it is
                                                                   free (0..1 of max_range; the page's
                                                                   green-red strip)

All three are PointCloud2 in base_frame, one point per 5 cm cell (its centre, at the height of its
highest point), stamped like the depth image. The floor is fitted in every frame (camera mounting and
the robot rocking on its wheels), and a cell needs min_points points, so single noisy pixels do not
make obstacles. Runs at most `rate` Hz on every `stride`-th pixel.

Camera info: the depth camera's own (/camera/depth/camera_info, the real Dabai: depth 640x400, colour
640x480, other lenses) once it comes, the colour camera's until then (the simulation has only that).
The depth image is subscribed with the publisher's reliability: reliable where the driver offers it,
so a frame that loses a UDP fragment between containers is sent again instead of dropped.
"""
import json
import os
import sys

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from depth_obstacles_core import (back_project, classify, depth_array, fit_floor, freeness,  # noqa: E402
                                  holes, overhead, rotation)


class DepthObstacles(Node):
    def __init__(self):
        super().__init__('depth_obstacles')
        p = self.declare_parameter
        self.base_frame = p('base_frame', 'base_footprint').value
        self.laser_frame = p('laser_frame', 'laser_link').value
        self.period = 1.0 / p('rate', 5.0).value
        self.stride = p('stride', 3).value
        self.near, self.far = p('near', 0.25).value, p('far', 2.5).value
        self.opts = dict(cell=p('cell', 0.05).value, min_height=p('min_height', 0.015).value,
                         height_per_m=p('height_per_m', 0.006).value, max_height=p('max_height', 0.28).value,
                         floor_tolerance=p('floor_tolerance', 0.012).value, min_range=p('min_range', 0.2).value,
                         max_range=p('max_range', 1.5).value, min_points=p('min_points', 4).value,
                         lidar_height=p('lidar_height', 0.116).value)
        self.info = None
        self.depth_info = None
        self.last = None
        self.lidar_known = False
        self.frames = 0

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.obst_pub = self.create_publisher(PointCloud2, '/depth/obstacles', 5)
        self.low_pub = self.create_publisher(PointCloud2, '/depth/low_obstacles', 5)
        self.floor_pub = self.create_publisher(PointCloud2, '/depth/floor', 5)
        self.overhead_pub = self.create_publisher(PointCloud2, '/depth/overhead', 5)
        self.free_pub = self.create_publisher(String, '/depth/freeness', 5)
        self.table_low, self.table_high = p('table_low', 0.35).value, p('table_high', 1.0).value
        self.tables = False         # the page's "Not under tables": the strip counts table tops too
        # no depth where the floor should be: something black (chair feet, a bag), within hole_range m
        self.holes = p('holes', True).value
        self.hole_range = p('hole_range', 1.2).value
        self.hole_points = p('hole_points', 6).value
        self.hole_min_range = p('hole_min_range', 0.4).value     # m from the robot's middle
        self.hole_min_depth = p('hole_min_depth', 0.5).value     # m: closer the camera measures no floor at all
        self.create_subscription(String, '/explore/style', self.on_style, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(CameraInfo, p('info_topic', '/camera/color/camera_info').value,
                                 self.on_info, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, p('depth_info_topic', '/camera/depth/camera_info').value,
                                 self.on_depth_info, qos_profile_sensor_data)
        self.depth_topic = p('depth_topic', '/camera/depth/image_raw').value
        self.depth_sub = None
        self.connect_timer = self.create_timer(1.0, self.connect)

    def connect(self):
        """Subscribe to the depth image once it has a publisher, with that publisher's reliability."""
        pubs = self.get_publishers_info_by_topic(self.depth_topic)
        if not pubs:
            return
        reliable = all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE for i in pubs)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE) if reliable else qos_profile_sensor_data
        self.depth_sub = self.create_subscription(Image, self.depth_topic, self.on_depth, qos)
        self.connect_timer.cancel()
        self.get_logger().info(f'{self.depth_topic}: subscribed ({"reliable" if reliable else "best effort"})')

    def on_style(self, msg):
        try:
            self.tables = bool(json.loads(msg.data).get('tables', False))
        except (ValueError, AttributeError):
            pass

    @staticmethod
    def intrinsics(msg):
        return (msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.width, msg.height)

    def on_info(self, msg):
        self.info = self.intrinsics(msg)

    def on_depth_info(self, msg):
        if msg.k[0] > 0:
            self.depth_info = self.intrinsics(msg)

    def transform(self, frame, stamp):
        """base_frame <- frame at stamp (the latest one if that is not there)."""
        for t in (Time.from_msg(stamp), Time()):
            try:
                return self.tf.lookup_transform(self.base_frame, frame, t, timeout=Duration(seconds=0.02))
            except TransformException:
                continue
        return None

    def find_lidar_height(self):
        """The LiDAR's height on this robot, from TF (once); the parameter until then."""
        try:
            t = self.tf.lookup_transform(self.base_frame, self.laser_frame, Time())
        except TransformException:
            return
        self.opts['lidar_height'] = t.transform.translation.z
        self.lidar_known = True
        self.get_logger().info(f'LiDAR at {self.opts["lidar_height"]:.3f} m: lower obstacles go into the map')

    def on_depth(self, msg):
        now = self.get_clock().now()
        info = self.depth_info or self.info
        if info is None or (self.last is not None and (now - self.last).nanoseconds < self.period * 1e9):
            return
        self.last = now
        if not self.lidar_known:
            self.find_lidar_height()
        t = self.transform(msg.header.frame_id, msg.header.stamp)
        if t is None:
            return
        fx, fy, cx, cy, w, h = info
        if (w, h) != (msg.width, msg.height):          # depth at another resolution than the camera info
            sx, sy = msg.width / w, msg.height / h
            fx, cx, fy, cy = fx * sx, cx * sx, fy * sy, cy * sy
        try:
            depth = depth_array(msg.data, msg.encoding, msg.width, msg.height, msg.step)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=30.0)
            return
        pts, cols = back_project(depth, fx, fy, cx, cy, self.stride, self.near, self.far, columns=True)
        if len(pts) == 0:
            return
        q, tr = t.transform.rotation, t.transform.translation
        rot, trans = rotation(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z])
        pts = pts @ rot.T + trans
        plane = fit_floor(pts)
        obstacles, low, floor = classify(pts, plane, **self.opts)
        o = self.opts
        black = None
        if self.holes:          # black things give no depth: where the floor should be, nothing came back
            cells, black = holes(depth, fx, fy, cx, cy, self.stride, rot, trans, plane, cell=o['cell'],
                                 min_range=self.hole_min_range, max_range=self.hole_range,
                                 min_points=self.hole_points, floor_cells=floor, min_depth=self.hole_min_depth)
            if len(cells):
                obstacles, low = np.concatenate([obstacles, cells]), np.concatenate([low, cells])
        tables = overhead(pts, plane, cell=o['cell'], low=self.table_low, high=self.table_high,
                          min_height=o['min_height'], max_height=o['max_height'], height_per_m=o['height_per_m'],
                          min_range=o['min_range'], max_range=o['max_range'], min_points=o['min_points'])
        header = Header(stamp=msg.header.stamp, frame_id=self.base_frame)
        for pub, cloud in ((self.obst_pub, obstacles), (self.overhead_pub, tables), (self.low_pub, low),
                           (self.floor_pub, floor)):
            pub.publish(point_cloud2.create_cloud_xyz32(header, cloud.astype(np.float32)))
        bins = freeness(pts, cols, msg.width, plane, top=self.table_high if self.tables else o['max_height'],
                        min_height=o['min_height'], height_per_m=o['height_per_m'], min_range=o['min_range'],
                        max_range=o['max_range'], holes=black)
        self.free_pub.publish(String(data=json.dumps({'bins': bins})))
        self.frames += 1
        if len(low):
            self.get_logger().info(f'{len(low)} cells lower than the LiDAR in view', throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = DepthObstacles()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
