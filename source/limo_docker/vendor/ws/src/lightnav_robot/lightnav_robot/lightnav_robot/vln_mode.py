"""Tells vln_mpc the task is object navigation: "objnav" on vln/mode (latched), so it obeys the
model's stop flag. vln_mpc subscribes transient local, so publishing once is enough; it is sent
again every 5 s anyway, for a vln_mpc that restarts with a different QoS."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class VlnMode(Node):
    def __init__(self):
        super().__init__('vln_mode')
        self.mode = self.declare_parameter('mode', 'objnav').value
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, 'vln/mode', qos)
        self.send()
        self.create_timer(5.0, self.send)

    def send(self):
        self.pub.publish(String(data=self.mode))


def main():
    rclpy.init()
    node = VlnMode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
