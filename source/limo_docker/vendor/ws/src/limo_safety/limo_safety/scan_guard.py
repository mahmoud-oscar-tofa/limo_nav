"""Hold the autonomous drivers while the LiDAR is blind or stale (limo_safety.scan_check).

- /scan -> ScanCheck; a 10 Hz tick catches a scan that stops coming
- /safety/scan_blind (Bool, latched): the twist_mux lock (priority 89, like stall): Nav2 and the
  VLA are held, bump_guard's back-up and the gamepad still drive
- /safety/intervention: {"source": "scan_guard", "reason": ...} when it locks, for the logs
Re-arms by itself after 3 good scans in a row (0.3 s at 10 Hz).
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from limo_safety.run import spin
from limo_safety.scan_check import ScanCheck

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class ScanGuard(Node):
    def __init__(self):
        super().__init__('scan_guard')
        p = self.declare_parameter
        self.check = ScanCheck(p('max_age', 0.5).value, p('min_returns', 5).value, p('rearm', 3).value)
        self.lock_pub = self.create_publisher(Bool, '/safety/scan_blind', LATCHED)
        self.log_pub = self.create_publisher(String, '/safety/intervention', 10)
        self.create_subscription(LaserScan, p('scan_topic', '/scan').value, self.on_scan, qos_profile_sensor_data)
        self.locked = None
        self.publish(True)                           # locked until the first good scans
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, lambda: self.lock_pub.publish(Bool(data=self.locked)))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        ok = self.check.scan(self.now(), stamp if stamp > 0 else None, msg.angle_min, msg.angle_increment,
                             msg.ranges, msg.range_min, msg.range_max)
        self.publish(not ok)

    def tick(self):
        self.publish(not self.check.tick(self.now()))

    def publish(self, locked):
        if locked == self.locked:
            return
        self.locked = locked
        self.lock_pub.publish(Bool(data=locked))
        if locked:
            self.get_logger().warn(f'LiDAR not usable, autonomous driving held: {self.check.reason}')
            self.log_pub.publish(String(data=json.dumps({'source': 'scan_guard', 'reason': self.check.reason})))
        else:
            self.get_logger().info('LiDAR ok again, released')


def main():
    rclpy.init()
    node = ScanGuard()
    spin(node)

