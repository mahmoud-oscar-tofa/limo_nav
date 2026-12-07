"""Gamepad e-stop: one button sets /safety/estop to true, another sets it back to false.

The state is re-published every second, so a node started later (twist_mux) still gets it.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool


class EstopButton(Node):
    def __init__(self):
        super().__init__('estop_button')
        self.declare_parameter('estop_button', 1)
        self.declare_parameter('reset_button', 7)
        self.estop_btn = self.get_parameter('estop_button').value
        self.reset_btn = self.get_parameter('reset_button').value
        self.estop = False
        self.pub = self.create_publisher(Bool, '/safety/estop', 10)
        self.create_subscription(Joy, 'joy', self._on_joy, 10)
        self.create_timer(1.0, self._publish)

    @staticmethod
    def _pressed(msg, i):
        return 0 <= i < len(msg.buttons) and msg.buttons[i] == 1

    def _on_joy(self, msg):
        if self._pressed(msg, self.estop_btn) and not self.estop:
            self.estop = True
            self.get_logger().warn('E-STOP on')
            self._publish()
        elif self._pressed(msg, self.reset_btn) and self.estop:
            self.estop = False
            self.get_logger().info('E-stop released')
            self._publish()

    def _publish(self):
        self.pub.publish(Bool(data=self.estop))


def main():
    rclpy.init()
    rclpy.spin(EstopButton())


if __name__ == '__main__':
    main()
