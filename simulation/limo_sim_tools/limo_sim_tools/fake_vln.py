"""Stand-in for the LightNav-0 robot stack (O7: vln_client + vln_mpc) in the simulation.

Same interface as the real stack: reads vln/instruction ("Go to the <class> in front and stop.")
and mpc/enable, publishes mpc/cmd_vel (TwistStamped) while running, and vln/response with
"stop": true once the object is about stop_gap away. Drives straight at the nearest object of that
class in view, so the adapter (T8), safety layer (T6) and mission control (T10) can be tested.
"""
import json
import math
import re

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String

from limo_sim_tools.world import CAMERA_X, WorldView, load_objects

INSTRUCTION = re.compile(r'go to the (.+?) in front and stop', re.IGNORECASE)


class FakeVln(Node):
    def __init__(self):
        super().__init__('fake_vln')
        self.declare_parameter('objects_file', '')
        self.declare_parameter('v_max', 0.3)
        self.declare_parameter('w_max', 1.0)
        self.declare_parameter('stop_gap', 0.45)
        self.declare_parameter('hfov', 1.24)
        self.declare_parameter('max_range', 4.0)
        self.objects = load_objects(self.get_parameter('objects_file').value)
        self.world = WorldView(self)
        self.instruction = ''
        self.enabled = False
        self.target = None
        self.create_subscription(String, 'vln/instruction', self._on_instruction, 10)
        self.create_subscription(Bool, 'mpc/enable', self._on_enable, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, 'mpc/cmd_vel', 10)
        self.resp_pub = self.create_publisher(String, 'vln/response', 10)
        self.status_pub = self.create_publisher(String, 'vln/status', 10)
        self.create_timer(0.1, self._tick)

    def _on_instruction(self, msg):
        self.instruction = msg.data
        self.target = None

    def _on_enable(self, msg):
        self.enabled = msg.data
        if not msg.data:
            self.target = None

    def _status(self, text):
        self.status_pub.publish(String(data=text))

    def _pick_target(self):
        m = INSTRUCTION.search(self.instruction)
        if m is None or self.world.pose is None:
            return None
        cls = m.group(1).strip().lower()
        seen = [(self.world.camera_view(o, self.get_parameter('hfov').value,
                                        self.get_parameter('max_range').value), o)
                for o in self.objects if o.cls == cls]
        seen = [(v[1], o) for v, o in seen if v is not None]
        return min(seen, key=lambda t: t[0])[1] if seen else None

    def _tick(self):
        if not (self.enabled and self.instruction):
            self._status('IDLE')
            return
        if self.target is None:
            self.target = self._pick_target()
            if self.target is None:
                self._status('ERROR')
                return
            self.get_logger().info(f'approaching {self.target.name}')
        self._status('RUNNING')
        fx, fy = self.world.to_robot(self.target.x, self.target.y)
        heading = math.atan2(fy, fx)
        gap = math.hypot(fx - CAMERA_X, fy) - self.target.radius
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        stop = gap <= self.get_parameter('stop_gap').value
        if not stop:
            v_max, w_max = self.get_parameter('v_max').value, self.get_parameter('w_max').value
            cmd.twist.angular.z = max(-w_max, min(w_max, 1.5 * heading))
            if abs(heading) < 0.5:
                slow = min(1.0, max(0.3, (gap - 0.3) / 0.6))
                cmd.twist.linear.x = v_max * math.cos(heading) * slow
        self.cmd_pub.publish(cmd)
        self.resp_pub.publish(String(data=json.dumps({'stop': stop, 'gap_m': round(gap, 3)})))
        if stop:
            self.get_logger().info(f'stop at {gap:.2f} m from {self.target.name}')
            self.enabled = False
            self.target = None


def main():
    rclpy.init()
    rclpy.spin(FakeVln())


if __name__ == '__main__':
    main()
