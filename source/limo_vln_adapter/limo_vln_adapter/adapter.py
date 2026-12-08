"""LIMO adapter for LightNav-0 (robot_deploy "bring your own robot" interface).

vln_mpc publishes mpc/cmd_vel (TwistStamped). This forwards it to /nav/vla_cmd_vel (Twist), the
LightNav-0 input of twist_mux, clamped to the approach limits. If vln_mpc stops publishing for
`timeout` s (crash, network loss to the server), it sends zero 3 times and goes silent, so
twist_mux falls back to the next source and the robot never keeps driving on an old command.
"""
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.time import Time


def clamp(value, limit):
    return max(-limit, min(limit, value))


def to_twist(msg: TwistStamped, v_max: float, w_max: float) -> Twist:
    out = Twist()
    out.linear.x = clamp(msg.twist.linear.x, v_max)
    out.angular.z = clamp(msg.twist.angular.z, w_max)
    return out  # a differential robot: y, z, roll and pitch stay 0


class LimoVlnAdapter(Node):
    def __init__(self):
        super().__init__('limo_vln_adapter')
        self.declare_parameter('max_linear', 0.3)
        self.declare_parameter('max_angular', 1.0)
        self.declare_parameter('timeout', 0.35)
        self.declare_parameter('max_stamp_age', 0.5)
        self.v_max = self.get_parameter('max_linear').value
        self.w_max = self.get_parameter('max_angular').value
        self.timeout = self.get_parameter('timeout').value
        self.max_age = self.get_parameter('max_stamp_age').value
        self.last = None
        self.zeros_left = 0
        self.warned_clock = False
        self.pub = self.create_publisher(Twist, '/nav/vla_cmd_vel', 10)
        self.create_subscription(TwistStamped, 'mpc/cmd_vel', self._on_cmd, 10)
        self.create_timer(0.05, self._watchdog)

    def _on_cmd(self, msg):
        now = self.get_clock().now()
        self._check_stamp(msg, now)
        self.last = now
        self.zeros_left = 3
        self.pub.publish(to_twist(msg, self.v_max, self.w_max))

    def _check_stamp(self, msg, now):
        # vln_mpc runs on the robot's clock. A large offset means sim time vs wall time, or a PC
        # with a different clock: odometry and commands would not line up.
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds == 0:
            return
        age = abs((now - stamp).nanoseconds) * 1e-9
        if age > self.max_age and not self.warned_clock:
            self.warned_clock = True
            self.get_logger().warn(f'mpc/cmd_vel stamp is {age:.2f} s off the robot clock: '
                                   'check use_sim_time and that vln_mpc runs on the robot')

    def _watchdog(self):
        if self.last is None or self.zeros_left == 0:
            return
        if (self.get_clock().now() - self.last).nanoseconds * 1e-9 > self.timeout:
            if self.zeros_left == 3:
                self.get_logger().warn('no mpc/cmd_vel: stopping')
            self.pub.publish(Twist())
            self.zeros_left -= 1


def main():
    rclpy.init()
    rclpy.spin(LimoVlnAdapter())


if __name__ == '__main__':
    main()
