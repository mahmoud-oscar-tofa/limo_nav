"""Reports every safety intervention as JSON on /safety/intervention.

An intervention is:
- slowdown / stop: the collision monitor sent less than it got (/cmd_vel vs /cmd_vel_mux)
- estop: true on /safety/estop (gamepad) or /safety/remote_estop (limo_server: laptop or phone)
- teleop_takeover: the teleop source became active while a mission was running

Each message: {"stamp", "source", "reason", "v_in": [linear, angular], "v_out": [linear, angular]}.
One message when an intervention starts or changes reason, not one per velocity message.
"""
import json
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String

from limo_safety.run import spin

# Mission states in which no mission is running
IDLE_STATES = {'', 'IDLE', 'ARRIVED', 'FAILED'}


def classify(v_in, v_out, tolerance=0.01):
    """'stop', 'slowdown' or None, comparing (linear, angular) in and out."""
    moving_in = abs(v_in[0]) > tolerance or abs(v_in[1]) > tolerance
    if not moving_in:
        return None
    if abs(v_out[0]) <= tolerance and abs(v_out[1]) <= tolerance:
        return 'stop'
    if abs(v_out[0]) < abs(v_in[0]) - tolerance or abs(v_out[1]) < abs(v_in[1]) - tolerance:
        return 'slowdown'
    return None


def smallest_recent(history):
    """Per axis, the smallest |velocity| asked for recently, with its sign. The output can lag the
    input by a message, so a ramping command must not look like a slowdown."""
    lin = min((v[0] for v in history), key=abs)
    ang = min((v[1] for v in history), key=abs)
    return lin, ang


def active_source(last_seen, priorities, now, timeout):
    """Name of the highest-priority source heard from within timeout, like twist_mux picks it."""
    alive = [name for name, t in last_seen.items() if t is not None and now - t <= timeout]
    return max(alive, key=lambda n: priorities[n]) if alive else 'none'


class InterventionLogger(Node):
    def __init__(self):
        super().__init__('intervention_logger')
        self.declare_parameter('source_names', ['teleop', 'recovery', 'vla', 'navigation'])
        self.declare_parameter('source_topics', ['/nav/teleop_cmd_vel', '/nav/recovery_cmd_vel', '/nav/vla_cmd_vel',
                                                 '/nav/nav2_cmd_vel'])
        self.declare_parameter('source_priorities', [100, 90, 50, 10])
        self.declare_parameter('source_timeout', 0.5)
        self.declare_parameter('teleop_source', 'teleop')
        names = self.get_parameter('source_names').value
        topics = self.get_parameter('source_topics').value
        prios = self.get_parameter('source_priorities').value
        self.priorities = dict(zip(names, prios))
        self.last_seen = {n: None for n in names}
        self.timeout = self.get_parameter('source_timeout').value
        self.teleop = self.get_parameter('teleop_source').value

        self.v_in = (0.0, 0.0)
        self.history = deque()  # (time, (linear, angular)) of the last 0.2 s of /cmd_vel_mux
        self.reason = None
        self.estop = {}                 # topic -> last value
        self.mission_state = ''
        self.takeover = False

        for name, topic in zip(names, topics):
            self.create_subscription(Twist, topic, lambda _m, n=name: self._on_source(n), 10)
        self.create_subscription(Twist, '/cmd_vel_mux', self._on_in, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_out, 10)
        for topic in ('/safety/estop', '/safety/remote_estop'):
            self.create_subscription(Bool, topic, lambda m, t=topic: self._on_estop(t, m), 10)
        self.create_subscription(String, '/mission/state', self._on_state, 10)
        self.pub = self.create_publisher(String, '/safety/intervention', 10)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _source(self):
        return active_source(self.last_seen, self.priorities, self._now(), self.timeout)

    def _report(self, reason, v_out):
        msg = {'stamp': round(self._now(), 3), 'source': self._source(), 'reason': reason,
               'v_in': [round(v, 3) for v in self.v_in], 'v_out': [round(v, 3) for v in v_out]}
        self.pub.publish(String(data=json.dumps(msg)))
        self.get_logger().info(f'intervention: {msg}')

    def _on_source(self, name):
        self.last_seen[name] = self._now()
        teleop_active = self._source() == self.teleop
        if teleop_active and not self.takeover and self.mission_state not in IDLE_STATES:
            self._report('teleop_takeover', self.v_in)
        self.takeover = teleop_active

    def _on_in(self, msg):
        self.v_in = (msg.linear.x, msg.angular.z)
        now = self._now()
        self.history.append((now, self.v_in))
        while self.history and now - self.history[0][0] > 0.2:
            self.history.popleft()

    def _on_out(self, msg):
        v_out = (msg.linear.x, msg.angular.z)
        recent = [v for _, v in self.history] or [self.v_in]
        reason = classify(smallest_recent(recent), v_out)
        if reason is not None and reason != self.reason:
            self._report(reason, v_out)
        self.reason = reason

    def _on_estop(self, topic, msg):
        if msg.data and not any(self.estop.values()):
            self._report('estop', (0.0, 0.0))
        self.estop[topic] = msg.data

    def _on_state(self, msg):
        self.mission_state = msg.data


def main():
    rclpy.init()
    node = InterventionLogger()
    spin(node)


if __name__ == '__main__':
    main()
