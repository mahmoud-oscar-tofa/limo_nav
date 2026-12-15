"""Stop the robot when it is told to move but does not: commanded motion against what the LiDAR sees.

Wheels spinning against a step, a wheel caught on a cable, a box pushed along: /cmd_vel says drive or
turn, the wheels may even turn (so /odom says it moves), but the world around the robot stays where
it was. Every `period` s this node compares the commanded motion of the last `window` s (/cmd_vel, the
command the base really gets, after the collision monitor) with the motion the scans show over the
same time (scan-to-scan ICP, stall_core). When the robot was told to drive at least `min_dist` m or
turn at least `min_turn` rad and the scans show less than `ratio` of it, it is stalled:

- /safety/stall true: a twist_mux lock (priority 89) that holds Nav2 and VLA (not bump_guard's
  back-up at 90, not the gamepad at 100) for `hold` s, longer each time it stalls again within
  `repeat_window` s (hold x number of stalls), then false.
- /safety/stall_event (std_msgs/String, JSON {"direction": "forward" | "backward" | "turn",
  "commanded_m", "moved_m", "commanded_rad", "moved_rad"}): bump_guard marks the spot and backs out.
- /safety/intervention: {"source": "stall_guard", "reason": "stalled", ...} for the evaluation logs.

Only judged when the scans can show that kind of motion (stall_core.observable): driving along a bare
corridor changes nothing in a scan and is never called a stall. Nothing is judged while the gamepad
drives (/nav/teleop_cmd_vel in the last second): the person sees what is going on.

Pushing (/nav/padding is 0, the page's "Distance to walls"): what is within `push_near` m of the LiDAR is
left out of the scans, as long as enough of the room is seen past it. A box that is pushed along stays
at the same place in front of the robot and would look like standing still.
"""
import json
import math
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String

from limo_safety.run import spin
from limo_safety.stall_core import StallCheck, best_icp, observable

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class StallGuard(Node):
    def __init__(self):
        super().__init__('stall_guard')
        p = self.declare_parameter
        self.window = p('window', 1.5).value
        self.period = p('period', 0.2).value
        self.hold = p('hold', 2.0).value
        self.repeat_window = p('repeat_window', 30.0).value
        self.min_cmd_v = p('min_cmd_speed', 0.03).value
        self.min_cmd_w = p('min_cmd_turn', 0.15).value
        self.push_near = p('push_near', 0.4).value
        self.push = False
        self.check = StallCheck(min_dist=p('min_dist', 0.08).value, min_turn=p('min_turn', 0.25).value,
                                ratio=p('ratio', 0.25).value)
        self.cmds = deque(maxlen=400)       # (t, v, w)
        self.scans = deque(maxlen=60)       # (t, points)
        self.teleop_at = -1e9
        self.stalls = deque()               # times of recent stalls
        self.locked_until = None

        self.lock_pub = self.create_publisher(Bool, '/safety/stall', LATCHED)
        self.event_pub = self.create_publisher(String, '/safety/stall_event', 10)
        self.log_pub = self.create_publisher(String, '/safety/intervention', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Twist, '/nav/teleop_cmd_vel', self.on_teleop, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Float32, '/nav/padding', self.on_padding, LATCHED)
        self.create_timer(self.period, self.tick)
        self.lock_pub.publish(Bool(data=False))

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_cmd(self, msg):
        self.cmds.append((self.now(), msg.linear.x, msg.angular.z))

    def on_teleop(self, msg):
        if abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3:
            self.teleop_at = self.now()

    def on_padding(self, msg):
        push = msg.data <= 0
        if push != self.push:
            self.push = push
            self.scans.clear()          # with and without the near points: not to be compared

    def on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + msg.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < min(msg.range_max, 8.0))
        if self.push:
            room = ok & (r > self.push_near)
            if room.sum() >= 40:
                ok = room
        pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)
        if len(pts) > 180:
            pts = pts[np.linspace(0, len(pts) - 1, 180).astype(int)]
        self.scans.append((self.now(), pts))

    def commanded(self, t):
        """(distance, turn, mean v, mean w) commanded over the window, or None unless the robot was
        told to move all the time (no gaps, every command above the minimum)."""
        start = t - self.window
        cmds = [c for c in self.cmds if c[0] >= start - 0.1]
        if len(cmds) < 5 or cmds[0][0] > start + 0.3 or t - cmds[-1][0] > 0.3:
            return None
        if any(b[0] - a[0] > 0.3 for a, b in zip(cmds, cmds[1:])):
            return None
        if not all(abs(v) >= self.min_cmd_v or abs(w) >= self.min_cmd_w for _, v, w in cmds):
            return None
        dist = turn = 0.0
        for (t0, v, w), (t1, _, _) in zip(cmds, cmds[1:] + [(t, 0, 0)]):
            dist += abs(v) * (t1 - t0)
            turn += abs(w) * (t1 - t0)
        n = len(cmds)
        return dist, turn, sum(c[1] for c in cmds) / n, sum(c[2] for c in cmds) / n

    def tick(self):
        t = self.now()
        if self.locked_until is not None:
            if t < self.locked_until:
                return
            self.locked_until = None
            self.lock_pub.publish(Bool(data=False))
            self.cmds.clear()                   # judge only what comes after the hold
            return
        if t - self.teleop_at < 1.0 or len(self.scans) < 2:
            return
        cmd = self.commanded(t)
        if cmd is None:
            return
        dist, turn, v, w = cmd
        older = [s for s in self.scans if s[0] <= t - self.window + 0.1]
        if not older:
            return
        (_, ref), (_, cur) = older[-1], self.scans[-1]
        if len(ref) < 20 or len(cur) < 20:
            return
        span = self.window          # the commanded motion over the window, as a second ICP start
        commanded = (v * span * math.cos(w * span / 2), v * span * math.sin(w * span / 2), w * span)
        motion, _ = best_icp(ref, cur, [(0.0, 0.0, 0.0), commanded])
        moved = math.hypot(motion[0], motion[1])
        turned = abs(motion[2])
        seen_dist = dist >= self.check.min_dist and observable(ref, cur, motion, (0.1 * math.copysign(1, v), 0.0, 0.0))
        seen_turn = turn >= self.check.min_turn and observable(ref, cur, motion, (0.0, 0.0, 0.1 * math.copysign(1, w)))
        if not self.check.judge(dist, turn, moved, turned, seen_dist, seen_turn):
            return
        self.stalled(t, dist, turn, moved, turned, v)

    def stalled(self, t, dist, turn, moved, turned, v):
        while self.stalls and t - self.stalls[0] > self.repeat_window:
            self.stalls.popleft()
        self.stalls.append(t)
        hold = self.hold * len(self.stalls)
        direction = 'turn' if dist < self.check.min_dist else ('forward' if v > 0 else 'backward')
        info = {'direction': direction, 'commanded_m': round(dist, 3), 'moved_m': round(moved, 3),
                'commanded_rad': round(turn, 3), 'moved_rad': round(turned, 3)}
        self.get_logger().warn(f'stalled ({direction}): told to move {dist:.2f} m / {turn:.2f} rad in '
                               f'{self.window:.1f} s, the scans show {moved:.3f} m / {turned:.3f} rad; '
                               f'holding {hold:.0f} s (stall {len(self.stalls)} in {self.repeat_window:.0f} s)')
        self.lock_pub.publish(Bool(data=True))
        self.locked_until = t + hold
        self.event_pub.publish(String(data=json.dumps(info)))
        self.log_pub.publish(String(data=json.dumps({
            'stamp': round(t, 3), 'source': 'stall_guard', 'reason': 'stalled', **info})))


def main():
    rclpy.init()
    node = StallGuard()
    spin(node, on_exit=lambda: node.lock_pub.publish(Bool(data=False)))


if __name__ == '__main__':
    main()
