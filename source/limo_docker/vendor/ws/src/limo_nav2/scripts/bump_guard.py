#!/usr/bin/env python3
"""Get the robot free when it cannot move: a wall lower than the LiDAR, or the safety layer holding it.

1. Walls lower than the LiDAR. The LiDAR is 0.116 m above the floor. A doorstep, a low board or a
   fallen object is lower: the safety layer and the costmaps never see it, Nav2 drives into it, the
   wheels push (and may spin, so the wheel distance in /odom can even say it moves) and the robot
   stands still. Noticed as: for `window` s Nav2 or VLA command at least `min_speed` m/s forward with
   little turning (/cmd_vel_mux), the safety layer lets it through (not stopping), but what is ahead
   in the scan does not come closer: the median change of the beams within +-`sector` rad, corrected
   for any turn (/odom heading, from the gyro), is below `ratio` x the commanded distance, and over
   the last `stall` s it has not come closer at all (under `stall_distance`). Turning more than
   `max_turned` rad in the window is never judged: the scan comparison is not reliable then. Then a
   virtual wall across the front of the robot goes on /nav/bump (map frame): live_map makes it lethal
   for the planner and the controller from then on, and the scans never clear it. Where the robot is
   comes from the scan too: its map pose at the start of the window plus how far the scan says it
   came. The pose right now is off by as much as the wheels slipped (seen in the sim: 0.2 m), so that
   pose also goes to localization (/initialpose, as RViz's "2D Pose Estimate"): slam_toolbox matches
   the next scan near it. Otherwise Nav2 thinks the robot is already in the wall it just marked and
   cannot plan.

2. Held by the safety layer. Nav2 plans close past a corner, the collision monitor's stop zone (0.20 m
   ahead, 0.21 m around when turning on the spot) stops it, and it keeps commanding into it: nothing
   moves any more, not even a turn. Noticed as: motion commanded for `held_window` s while the
   collision monitor is stopping. The first time nothing is marked (the obstacle is in the costmaps
   already). Held again within `again_within` s and `again_radius` m of the same place, Nav2 plans that
   way again and again: then a virtual wall `held_half_width` m either side goes across the front as in 1.,
   so the planner has to find another way.

3. limo_safety's stall_guard says so (/safety/stall_event, direction "forward"): it compares the
   commanded motion with scan matching over all motion, notices first, and holds Nav2 and VLA. The
   same as 1. then, without waiting for this node's own window. Direction "turn" (told to turn on
   the spot, the scan does not turn: a wheel wedged against something low): backed up as in 2.,
   nothing marked.

Either way it then backs up `backup` m at `backup_speed` m/s on /nav/recovery_cmd_vel (twist_mux
priority 90: above Nav2 and VLA, below the gamepad; the e-stop still blocks it), never further than
the robot drove forward just before: it backs along its own track, which it has just left. The
LiDAR does not see behind the robot, so this is the only reversing in the stack. Nav2 then has room
to turn and plan again. Nothing happens while the gamepad drives (/nav/teleop_cmd_vel in the last
second): the person steering sees what the robot cannot.

Pushing (/nav/padding is 0): a box the robot pushes stays just as far ahead, which 1. would take for
standing still. Only stall_guard (3.) decides then, it compares the rest of the room. What does not
move when pushed becomes a virtual wall like any other.
"""
import json
import math
import os
import sys
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Point32, PointStamped, PolygonStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from live_map_core import front_points, scan_progress  # noqa: E402


LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class BumpGuard(Node):
    def __init__(self):
        super().__init__('bump_guard')
        p = lambda name, value: self.declare_parameter(name, value).value  # noqa: E731
        self.map_frame = p('map_frame', 'map')
        self.base_frame = p('base_frame', 'base_link')
        self.window = p('window', 1.5)              # s of pushing before it counts
        self.held_window = p('held_window', 2.0)    # s held by the safety layer before it counts
        self.min_speed = p('min_speed', 0.08)       # m/s commanded forward
        self.max_turn = p('max_turn', 0.2)          # rad/s: turning more than this is not pushing ahead
        self.max_turned = p('max_turned', 0.15)     # rad turned in the window: more is not judged
        self.stall = p('stall', 0.6)                # s at the end of the window that must show no progress
        self.stall_distance = p('stall_distance', 0.04)  # m: "no progress" in the scan
        self.sector = p('sector', 0.5)              # rad either side of straight ahead
        self.ratio = p('ratio', 0.3)                # came closer by less than this x commanded: stuck
        self.min_expected = p('min_expected', 0.1)  # m: shorter commanded distances are not judged
        self.backup = p('backup', 0.15)             # m
        self.backup_speed = p('backup_speed', 0.1)  # m/s
        self.cooldown = p('cooldown', 3.0)          # s after a back-up before it judges again
        self.front = p('front', 0.161)              # m from base_link to the front of the robot
        self.half_width = p('half_width', 0.13)     # m, half the width of the wall it marks
        self.margin = p('margin', 0.03)             # m between the robot's front and the wall it marks
        self.relocalize = p('relocalize', True)     # send the slip-free pose to localization (/initialpose)
        self.again_within = p('again_within', 60.0)  # s: held again at the same place within this: mark it
        self.again_radius = p('again_radius', 0.4)  # m: "the same place"
        self.held_half_width = p('held_half_width', 0.2)    # m, half the width of the wall it marks then
        self.held_at = deque(maxlen=20)             # (t, (x, y)): where the safety layer held it

        self.cmds = deque()     # (t, v, w) of /cmd_vel_mux: what Nav2 / VLA want, before the safety layer
        self.out = deque()      # (t, v) of /cmd_vel: what the base gets (the safety layer may slow it)
        self.scans = deque()    # (t, ranges, heading, map pose (x, y, yaw) or None)
        self.anchor = None      # (x, y, yaw, came): map pose at the start of the stuck window + progress
        self.scan_info = None
        self.odom = deque()     # (t, x, y)
        self.yaw = 0.0          # heading from /odom (the gyro on the real robot)
        self.held_since = None  # since when the collision monitor stops the robot
        self.teleop_at = -1e9
        self.push = False       # the distance to walls is 0: it may push things
        self.backing = None     # (start x, start y, distance, end time) while backing up
        self.quiet_until = 0.0
        self.bumps = 0

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.bump_pub = self.create_publisher(PolygonStamped, '/nav/bump', 10)
        # where it got into trouble (stuck, held, wedged): live_map keeps the robot out of there for good
        self.trouble_pub = self.create_publisher(PointStamped, '/nav/trouble', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cmd_pub = self.create_publisher(Twist, '/nav/recovery_cmd_vel', 10)
        self.create_subscription(Twist, '/cmd_vel_mux', self.on_cmd, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_out, 10)
        self.create_subscription(CollisionMonitorState, '/safety/collision_monitor_state', self.on_monitor, 10)
        self.create_subscription(Twist, '/nav/teleop_cmd_vel', self.on_teleop, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, '/safety/stall_event', self.on_stall, 10)
        self.create_subscription(Float32, '/nav/padding', self.on_padding, LATCHED)
        self.create_timer(0.05, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # -------------------------------------------------- input

    def on_cmd(self, msg):
        t = self.now()
        self.cmds.append((t, msg.linear.x, msg.angular.z))
        while self.cmds and self.cmds[0][0] < t - 3 * self.window:
            self.cmds.popleft()

    def on_out(self, msg):
        t = self.now()
        self.out.append((t, msg.linear.x))
        while self.out and self.out[0][0] < t - 3 * self.window:
            self.out.popleft()

    def on_teleop(self, msg):
        self.teleop_at = self.now()

    def on_padding(self, msg):
        self.push = msg.data <= 0

    def on_monitor(self, msg):
        if msg.action_type == CollisionMonitorState.STOP:
            self.held_since = self.held_since or self.now()
        else:
            self.held_since = None

    def on_scan(self, msg):
        t = self.now()
        self.scan_info = (msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
        self.scans.append((t, np.asarray(msg.ranges, dtype=float), self.yaw, self.map_pose()))
        while self.scans and self.scans[0][0] < t - 3 * self.window:
            self.scans.popleft()

    def on_odom(self, msg):
        t = self.now()
        p = msg.pose.pose.position
        self.yaw = yaw_of(msg.pose.pose.orientation)
        if not self.odom or math.dist(self.odom[-1][1:], (p.x, p.y)) > 0.005 or t - self.odom[-1][0] > 0.5:
            self.odom.append((t, p.x, p.y))
        while self.odom and self.odom[0][0] < t - 20.0:
            self.odom.popleft()

    # -------------------------------------------------- the loop

    def on_stall(self, msg):
        try:
            direction = json.loads(msg.data).get('direction')
        except (ValueError, AttributeError):
            return
        t = self.now()
        if direction not in ('forward', 'turn') or self.backing or t - self.teleop_at < 1.0:
            return
        if direction == 'turn':
            # wedged: a wheel against something it cannot see (it turns freely in open space), so
            # Nav2's spins fail again and again. Backing up along the track gives it room to turn.
            self.get_logger().warn('stall_guard: cannot turn on the spot')
            self.free(t, mark=False, why='cannot turn')
            return
        self.anchor = None
        self.get_logger().warn('stall_guard: pushing forward without moving')
        self.free(t, mark=True)

    def tick(self):
        t = self.now()
        if self.backing:
            self.back_up(t)
        elif t < self.quiet_until or t - self.teleop_at < 1.0:
            return
        elif self.held(t):
            self.free(t, mark=False)
        elif not self.push and self.stuck(t):
            self.free(t, mark=True)

    def commanded(self, t, window):
        """The commands of the last window s, or None unless they came all the time."""
        start = t - window
        cmds = [c for c in self.cmds if c[0] >= start]
        if len(cmds) < 5 or cmds[0][0] > start + 0.3 or t - cmds[-1][0] > 0.3:
            return None                     # not commanded for the whole window
        if any(t1 - t0 > 0.3 for (t0, *_), (t1, *_) in zip(cmds, cmds[1:])):
            return None                     # a gap: commands stopped for a while
        return cmds

    def held(self, t):
        if self.held_since is None or t - self.held_since < self.held_window:
            return False
        cmds = self.commanded(t, self.held_window)
        if not cmds or not all(v > 0.02 or abs(w) > 0.1 for _, v, w in cmds):
            return False                    # not asked to move (or asked to back away)
        self.get_logger().warn(f'the safety layer has stopped the robot for {t - self.held_since:.1f} s '
                               'while Nav2 keeps driving into it')
        return True

    def stuck(self, t):
        cmds = self.commanded(t, self.window)
        if not cmds or self.held_since is not None:
            return False
        if any(v < self.min_speed or abs(w) > self.max_turn for _, v, w in cmds):
            return False
        older = [s for s in self.scans if s[0] <= t - self.window + 0.05]
        if not older or not self.scans or self.scan_info is None:
            return False
        (t0, old, yaw0, pose0), (t1, new, yaw1, _) = older[-1], self.scans[-1]
        out = [v for tt, v in self.out if tt >= t0]
        if not out:
            return False
        expected = sum(out) / len(out) * (t1 - t0)     # what the base was told after the safety layer
        if expected < self.min_expected:
            return False
        a0, inc, lo, hi = self.scan_info
        turned = math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))
        if abs(turned) > self.max_turned:
            return False
        came = scan_progress(old, new, a0, inc, self.sector, lo, hi, turned=turned)
        if came is None or came >= self.ratio * expected:
            return False
        # a robot that pushes against something stands still at the end, not only slows down
        recent = [sc for sc in self.scans if sc[0] <= t1 - self.stall + 0.05]
        if not recent:
            return False
        _, mid, yaw_mid, _ = recent[-1]
        turned = math.atan2(math.sin(yaw1 - yaw_mid), math.cos(yaw1 - yaw_mid))
        lately = scan_progress(mid, new, a0, inc, self.sector, lo, hi, turned=turned)
        if lately is None or lately >= self.stall_distance:
            return False
        self.anchor = (*pose0, max(came, 0.0)) if pose0 else None
        self.get_logger().warn(f'pushing without moving: commanded {expected:.2f} m forward in '
                               f'{t1 - t0:.1f} s, came {came:.3f} m closer to what is ahead')
        return True

    def free(self, t, mark, why='held by the safety layer'):
        """Mark a low wall (when mark) and back up along the track."""
        window = self.window if mark else self.held_window
        again = False
        if not mark and why == 'held by the safety layer':
            pose = self.map_pose()
            if pose is not None:
                again = any(t - tt < self.again_within and math.dist(pose[:2], xy) < self.again_radius
                            for tt, xy in self.held_at)
                self.held_at.append((t, pose[:2]))
            if again:               # it keeps planning into it: a wall there, so it looks for another way
                self.anchor = None
                mark = True
        marked = None
        if mark:
            self.bumps += 1
            marked = self.mark(self.held_half_width if again else self.half_width)
        self.trouble(marked, ahead=0.0 if why == 'cannot turn' else self.front + 0.15)
        # how far it drove forward before it got stuck: that far back is its own, free track
        track = [(x, y) for tt, x, y in self.odom if tt <= t - window]
        travelled = sum(math.dist(a, b) for a, b in zip(track, track[1:]))
        distance = min(self.backup, travelled)
        if mark:
            where = f'at ({marked[0]:.2f}, {marked[1]:.2f}) in {self.map_frame}' if marked else \
                f'(no {self.map_frame} frame: not marked)'
            what = (f'held again at the same place, marked it {where}: Nav2 plans another way' if again else
                    f'bump {self.bumps} {where}: something below the LiDAR; marked it')
        else:
            what = why
        if distance < 0.03 or not self.odom:
            self.get_logger().warn(f'{what}; no track to back up along, not backing up')
            self.quiet_until = t + self.cooldown
            return
        self.get_logger().warn(f'{what}; backing up {distance:.2f} m')
        _, x, y = self.odom[-1]
        self.backing = (x, y, distance, t + distance / self.backup_speed + 2.0)

    def trouble(self, at=None, ahead=0.3):
        """Tell live_map where the robot got into trouble: at (x, y), or ahead m in front of it."""
        if at is None:
            pose = self.map_pose(timeout=0.2)
            if pose is None:
                return
            at = (pose[0] + ahead * math.cos(pose[2]), pose[1] + ahead * math.sin(pose[2]))
        msg = PointStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.point.x, msg.point.y = float(at[0]), float(at[1])
        self.trouble_pub.publish(msg)

    def map_pose(self, timeout=0.0):
        """(x, y, yaw) of the robot in the map frame now, or None."""
        try:
            tf = self.tf.lookup_transform(self.map_frame, self.base_frame, Time(), timeout=Duration(seconds=timeout))
        except TransformException:
            return None
        return tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)

    def mark(self, half_width=None):
        """Publish the virtual wall (half_width m either side, default self.half_width) in the map frame;
        returns its middle or None."""
        if self.anchor:
            # where it was before pushing + what the scan says it came since: the wheels slip on what
            # it pushes against, so the pose now (wheel distance) has run ahead of the robot
            x0, y0, yaw, came = self.anchor
            bx, by = x0 + came * math.cos(yaw), y0 + came * math.sin(yaw)
            now = self.map_pose()
            if self.relocalize and now and math.dist(now[:2], (bx, by)) > 0.05:
                self.correct_pose(bx, by, now[2])
                self.get_logger().warn(f'the wheels slipped {math.dist(now[:2], (bx, by)):.2f} m: '
                                       f'told localization the robot is at ({bx:.2f}, {by:.2f})')
        else:
            pose = self.map_pose(timeout=0.2)
            if pose is None:
                return None
            bx, by, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        msg = PolygonStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for fx, fy in front_points(self.front + self.margin, half_width or self.half_width):
            msg.polygon.points.append(Point32(x=bx + c * fx - s * fy, y=by + s * fx + c * fy))
        self.bump_pub.publish(msg)
        d = self.front + self.margin
        return bx + c * d, by + s * d

    def correct_pose(self, x, y, yaw):
        """Tell localization where the robot is (it searches near this pose with the next scan)."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05 ** 2
        msg.pose.covariance[35] = math.radians(3) ** 2
        self.pose_pub.publish(msg)

    def back_up(self, t):
        x0, y0, distance, end = self.backing
        done = self.odom and math.dist(self.odom[-1][1:], (x0, y0)) >= distance
        if done or t > end:
            for _ in range(3):
                self.cmd_pub.publish(Twist())
            self.backing = None
            self.quiet_until = t + self.cooldown
            self.cmds.clear()
            self.out.clear()
            self.get_logger().info('backed up' if done else 'back-up timed out')
            return
        cmd = Twist()
        cmd.linear.x = -self.backup_speed
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = BumpGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:   # a second Ctrl-C (ros2 launch sends one too) while closing down
            pass


if __name__ == '__main__':
    main()
