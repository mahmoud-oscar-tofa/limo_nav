"""Stops the robot when every velocity source goes silent while it is moving.

twist_mux only forwards messages; when the active source crashes or loses its connection, nothing
is sent any more and many robot bases keep driving at the last speed. If /cmd_vel_mux has been
silent for `timeout` s after a non-zero command, this publishes zero on /cmd_vel_mux once
(the collision monitor passes it on to /cmd_vel).
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from limo_safety.run import spin


class CmdVelWatchdog(Node):
    def __init__(self):
        super().__init__('cmd_vel_watchdog')
        self.declare_parameter('timeout', 0.5)
        self.timeout = self.get_parameter('timeout').value
        self.last = None
        self.moving = False
        self.pub = self.create_publisher(Twist, '/cmd_vel_mux', 10)
        self.create_subscription(Twist, '/cmd_vel_mux', self._on_cmd, 10)
        self.create_timer(0.05, self._check)

    def _on_cmd(self, msg):
        self.last = self.get_clock().now()
        self.moving = any(abs(v) > 1e-3 for v in (msg.linear.x, msg.linear.y, msg.angular.z))

    def _check(self):
        if not self.moving or self.last is None:
            return
        if (self.get_clock().now() - self.last).nanoseconds * 1e-9 > self.timeout:
            self.get_logger().warn('no velocity command for %.1f s while moving: stopping' % self.timeout)
            self.moving = False
            self.pub.publish(Twist())


def main():
    rclpy.init()
    node = CmdVelWatchdog()
    spin(node)


if __name__ == '__main__':
    main()
