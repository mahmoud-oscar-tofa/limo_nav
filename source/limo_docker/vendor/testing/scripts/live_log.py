#!/usr/bin/env python3
"""Live log: what the robot is doing, every second, and every event the moment it happens.

Status line (every --every s; sim time in front):
  [  42.0 s] pose ( 1.20, -0.40,  87°) true err 0.05 m | v 0.32 w +0.10 by nav2 | goal 2.4 m left | safety ok | mission SEARCH
Events, marked with >>:
  Nav2 goals and behaviours (spin, wait, ...), recoveries, collision monitor stop / slowdown, e-stop,
  safety interventions, mission states, and the log lines of mission control, target search,
  gyro_odom and the activators, plus every warning and error from any node (/rosout).

It also publishes /sim/true_pose: the sim's true pose in the map frame, for the purple arrow in RViz
(the map starts where the robot started, so this is only right when the sim spawned it at 0, 0, 0;
--truth-frame '' turns it off).

  python3 scripts/live_log.py --ros-args -p use_sim_time:=true
"""
import argparse
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import Log
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

STATUS = {GoalStatus.STATUS_ACCEPTED: 'accepted', GoalStatus.STATUS_EXECUTING: 'running',
          GoalStatus.STATUS_CANCELING: 'cancelling', GoalStatus.STATUS_SUCCEEDED: 'succeeded',
          GoalStatus.STATUS_CANCELED: 'cancelled', GoalStatus.STATUS_ABORTED: 'FAILED'}
ACTION = {CollisionMonitorState.STOP: 'STOP', CollisionMonitorState.SLOWDOWN: 'slowdown',
          CollisionMonitorState.APPROACH: 'approach', CollisionMonitorState.LIMIT: 'limit'}
SOURCES = [('teleop', '/nav/teleop_cmd_vel'), ('vla', '/nav/vla_cmd_vel'), ('nav2', '/nav/nav2_cmd_vel')]  # twist_mux priority order
BEHAVIOURS = ['navigate_to_pose', 'spin', 'wait', 'drive_on_heading', 'assisted_teleop']
INFO_FROM = ('mission', 'search', 'gyro_odom', 'activate', 'adapter', 'vln', 'nav_goals', 'keep_up', 'safety_stop')
REPEAT_S = 10.0   # the same log line again within this time is counted, not printed


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LiveLog(Node):
    def __init__(self, every, truth_frame):
        super().__init__('live_log')
        self.truth_frame = truth_frame
        self.truth = None
        self.cmd = (None, 0.0)                  # last /cmd_vel and when (wall clock)
        self.source_seen = {}                   # twist_mux input -> wall time of its last message
        self.safety = 'ok'
        self.estop = False
        self.mission = None
        self.goal_status = {}                   # (action, goal id) -> status
        self.feedback = None                    # (distance left, recoveries, wall time)
        self.recoveries = 0
        self.seen_log = {}                      # (node, text) -> [last printed (wall), times skipped]
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.create_subscription(Odometry, '/sim/ground_truth', self.on_truth, 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', (m, time.monotonic())), 10)
        for name, topic in SOURCES:
            self.create_subscription(Twist, topic, lambda _m, n=name: self.source_seen.__setitem__(n, time.monotonic()), 10)
        self.create_subscription(CollisionMonitorState, '/safety/collision_monitor_state', self.on_safety, 10)
        self.estops = {}                        # e-stop topic -> last value (gamepad, remote)
        for topic in ('/safety/estop', '/safety/remote_estop'):
            self.create_subscription(Bool, topic, lambda m, t=topic: self.on_estop(t, m), 10)
        self.create_subscription(String, '/safety/intervention', lambda m: self.event(f'safety: {m.data}'), 10)
        self.create_subscription(String, '/mission/state', self.on_mission, latched)
        self.map_area = None                    # m² of the map that is known (free or wall), from /map
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        for action in BEHAVIOURS:
            self.create_subscription(GoalStatusArray, f'/{action}/_action/status',
                                     lambda m, a=action: self.on_status(a, m), 10)
        self.create_subscription(NavigateToPose.Impl.FeedbackMessage, '/navigate_to_pose/_action/feedback',
                                 self.on_feedback, 10)
        self.create_subscription(Log, '/rosout', self.on_log, 100)
        self.true_pub = self.create_publisher(PoseStamped, '/sim/true_pose', 10) if truth_frame else None
        self.create_timer(every, self.status)

    # ------------------------------------------------------------------ output

    def stamp(self):
        return f'[{self.get_clock().now().nanoseconds * 1e-9:7.1f} s]'

    def event(self, text):
        print(f'{self.stamp()} >> {text}', flush=True)

    # ------------------------------------------------------------------ events

    def on_truth(self, msg):
        self.truth = msg
        if self.true_pub:
            p = PoseStamped()
            p.header.stamp = msg.header.stamp
            p.header.frame_id = self.truth_frame
            p.pose = msg.pose.pose
            self.true_pub.publish(p)

    def on_safety(self, msg):
        state = ACTION.get(msg.action_type, 'ok')
        if state != 'ok':
            state += f' ({msg.polygon_name})'
        if state != self.safety:
            self.event(f'collision monitor: {state}')
            self.safety = state

    def on_estop(self, topic, msg):
        if msg.data != self.estops.get(topic, False):
            who = 'gamepad' if topic == '/safety/estop' else 'remote'
            self.event(f'E-STOP ON ({who})' if msg.data else f'e-stop released ({who})')
        self.estops[topic] = msg.data
        self.estop = any(self.estops.values())

    def on_map(self, msg):
        known = len(msg.data) - msg.data.count(-1)
        area = known * msg.info.resolution ** 2
        if self.map_area is None:
            self.event(f'map: {msg.info.width} x {msg.info.height} cells of {msg.info.resolution * 100:.0f} cm, '
                       f'{area:.0f} m² known')
        self.map_area = area

    def on_mission(self, msg):
        if msg.data != self.mission:
            self.event(f'mission: {self.mission or "-"} -> {msg.data}')
            self.mission = msg.data

    def on_status(self, action, msg):
        for s in msg.status_list:
            key = (action, bytes(s.goal_info.goal_id.uuid))
            if self.goal_status.get(key) == s.status or s.status not in STATUS:
                continue
            self.goal_status[key] = s.status
            text = f'{action}: {STATUS[s.status]}'
            if action == 'navigate_to_pose' and s.status == GoalStatus.STATUS_EXECUTING:
                self.recoveries = 0
            if action == 'navigate_to_pose' and s.status >= GoalStatus.STATUS_SUCCEEDED:
                self.feedback = None
                if self.recoveries:
                    text += f' after {self.recoveries} recover{"y" if self.recoveries == 1 else "ies"}'
            self.event(text)

    def on_feedback(self, msg):
        f = msg.feedback
        if f.number_of_recoveries > self.recoveries:
            self.event(f'navigate_to_pose: recovery #{f.number_of_recoveries} (stuck or no path)')
            self.recoveries = f.number_of_recoveries
        self.feedback = (f.distance_remaining, time.monotonic())

    def on_log(self, msg):
        if msg.name == self.get_name():
            return
        if msg.level < Log.WARN and not any(k in msg.name for k in INFO_FROM):
            return
        key = (msg.name, msg.msg)
        now = time.monotonic()
        seen = self.seen_log.get(key)
        if seen and now - seen[0] < REPEAT_S:
            seen[1] += 1
            return
        repeat = f' (and {seen[1]} more times)' if seen and seen[1] else ''
        self.seen_log[key] = [now, 0]
        level = {Log.WARN: 'WARN ', Log.ERROR: 'ERROR ', Log.FATAL: 'FATAL '}.get(msg.level, '')
        self.event(f'{level}{msg.name}: {msg.msg}{repeat}')

    # ------------------------------------------------------------------ status line

    def pose(self):
        for frame in ('map', 'odom_fused', 'odom'):
            try:
                t = self.tf.lookup_transform(frame, 'base_link', Time())
            except TransformException:
                continue
            return frame, t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)
        return None

    def status(self):
        parts = []
        pose = self.pose()
        if pose is None:
            parts.append('pose -')
        else:
            frame, x, y, yaw = pose
            parts.append(f'pose ({x:5.2f}, {y:5.2f}, {math.degrees(yaw):4.0f}°)' + ('' if frame == 'map' else f' in {frame}'))
            if frame == 'map' and self.truth is not None and self.truth_frame == 'map':
                tp = self.truth.pose.pose.position
                parts[-1] += f' true err {math.hypot(tp.x - x, tp.y - y):.2f} m'
        now = time.monotonic()
        cmd, when = self.cmd
        if cmd is None or now - when > 0.5 or (abs(cmd.linear.x) < 1e-3 and abs(cmd.angular.z) < 1e-3):
            parts.append('standing')
        else:
            driver = next((n for n, _ in SOURCES if now - self.source_seen.get(n, -1e9) < 0.5), '?')
            parts.append(f'v {cmd.linear.x:4.2f} w {cmd.angular.z:+5.2f} by {driver}')
        if self.feedback and now - self.feedback[1] < 2.0:
            parts.append(f'goal {self.feedback[0]:.1f} m left')
        if self.map_area is not None:
            parts.append(f'map {self.map_area:.0f} m²')
        parts.append('E-STOP' if self.estop else f'safety {self.safety}')
        if self.mission:
            parts.append(f'mission {self.mission}')
        print(f'{self.stamp()} ' + ' | '.join(parts), flush=True)


def main():
    rclpy.init(args=sys.argv)
    parser = argparse.ArgumentParser()
    parser.add_argument('--every', type=float, default=1.0, help='status line every N s (sim time)')
    parser.add_argument('--truth-frame', default='map', help="frame for /sim/true_pose; '' = do not publish")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    node = LiveLog(args.every, args.truth_frame)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # stopped between tests: Ctrl+C shuts the context down while spin is still waiting
        if rclpy.ok():
            raise
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
