#!/usr/bin/env python3
"""Makes the simulated scan look like the real LIMO's LiDAR driver output.

Measured on the real robot (2026-12-08, standing still indoors):
  - a beam without a return is 0.0 (Gazebo gives inf), also below range_min;
  - of the beams that do see something, about 12 % read 0.0 in any one scan (dark, shiny or
    glancing surfaces), so a node must never take 0.0 for an obstacle at 0 m.

  /sim/scan_raw -> /scan
"""
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class LidarSim(Node):
    def __init__(self):
        super().__init__('lidar_sim')
        self.dropout = self.declare_parameter('dropout', 0.12).value
        seed = self.declare_parameter('seed', 0).value
        self.rng = random.Random(seed or None)
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_subscription(LaserScan, '/sim/scan_raw', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        lo, hi, rng, p = msg.range_min, msg.range_max, self.rng.random, self.dropout
        # inf and nan fail lo <= r <= hi, so they become 0.0 too
        msg.ranges = [r if lo <= r <= hi and rng() >= p else 0.0 for r in msg.ranges]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = LidarSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
