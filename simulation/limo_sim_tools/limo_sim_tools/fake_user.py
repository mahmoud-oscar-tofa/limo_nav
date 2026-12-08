"""Stand-in for user tracking (O5): a simulated person following the robot.

The user starts next to the robot when the mission reaches ALERT, then walks along the robot's path
at walking speed, keeping about follow_gap behind it. Publishes the straight-line distance on
/user/distance (NaN when farther than max_visible, like a tracker that lost the person).

The user can be made to stop, to test keep-up:
- publish true / false on /sim/user/pause, or
- set auto_pauses, e.g. "4,6;14,5": 4 s after GUIDE starts stop for 6 s, at 14 s stop for 5 s.
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from limo_sim_tools.world import WorldView


class FakeUser(Node):
    def __init__(self):
        super().__init__('fake_user')
        self.declare_parameter('walk_speed', 0.8)
        self.declare_parameter('follow_gap', 0.8)
        self.declare_parameter('max_visible', 4.0)
        self.declare_parameter('auto_pauses', '')
        self.world = WorldView(self)
        self.trail = []  # points the user still has to walk, ending at the robot
        self.user = None
        self.paused = False
        self.guide_start = None
        self.pauses = self._parse(self.get_parameter('auto_pauses').value)
        self.create_subscription(String, '/mission/state', self._on_state, 10)
        self.create_subscription(Bool, '/sim/user/pause', self._on_pause, 10)
        self.pub = self.create_publisher(Float32, '/user/distance', 10)
        self.dt = 0.1
        self.create_timer(self.dt, self._tick)

    @staticmethod
    def _parse(text):
        out = []
        for part in filter(None, (t.strip() for t in text.split(';'))):
            start, dur = (float(v) for v in part.split(','))
            out.append((start, start + dur))
        return out

    def _on_pause(self, msg):
        self.paused = msg.data

    def _on_state(self, msg):
        if msg.data == 'ALERT' and self.world.pose is not None:
            self._place_user_behind_robot()
        if msg.data == 'GUIDE' and self.guide_start is None:
            self.guide_start = self.get_clock().now()
        if msg.data in ('ARRIVED', 'FAILED', 'IDLE'):
            self.guide_start = None

    def _place_user_behind_robot(self):
        x, y, yaw = self.world.pose
        self.user = (x - 0.6 * math.cos(yaw), y - 0.6 * math.sin(yaw))
        self.trail = []

    def _auto_paused(self):
        if self.guide_start is None:
            return False
        t = (self.get_clock().now() - self.guide_start).nanoseconds * 1e-9
        return any(a <= t < b for a, b in self.pauses)

    def _tick(self):
        if self.world.pose is None:
            return
        if self.user is None:
            self._place_user_behind_robot()
        rx, ry, _ = self.world.pose
        if not self.trail or math.dist(self.trail[-1], (rx, ry)) > 0.05:
            self.trail.append((rx, ry))
        if not (self.paused or self._auto_paused()):
            self._walk(self.get_parameter('walk_speed').value * self.dt)
        d = math.dist(self.user, (rx, ry))
        out = Float32()
        out.data = float('nan') if d > self.get_parameter('max_visible').value else d
        self.pub.publish(out)

    def _walk(self, step):
        gap = self.get_parameter('follow_gap').value
        robot = self.trail[-1]
        while step > 0 and self.trail and math.dist(self.user, robot) > gap:
            nxt = self.trail[0]
            seg = math.dist(self.user, nxt)
            if seg <= step:
                self.user = nxt
                step -= seg
                if len(self.trail) > 1:
                    self.trail.pop(0)
                else:
                    break
            else:
                f = step / seg
                self.user = (self.user[0] + f * (nxt[0] - self.user[0]), self.user[1] + f * (nxt[1] - self.user[1]))
                step = 0


def main():
    rclpy.init()
    rclpy.spin(FakeUser())


if __name__ == '__main__':
    main()
