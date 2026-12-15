#!/usr/bin/env python3
"""Collect approach data for LightNav-0 at one point: drive up to it many times, from different angles.

  ros2 run demo_recording collect_point.py --x 1.5 --y -0.8 --target chair [--angles 8] [--rounds 3]
      [--distance 2.0] [--stop 0.5] [--rate 4] [--speed 0.3] [--out /data/demos]
  --x object --y object: the nearest <target> on the object map instead of coordinates

Started from the page: click an object or a spot on the map, then "Collect data" (job collect_point).
For every pass (approaches.py) it drives to the start of the pass without recording, then up to the point
with the camera at `rate` frames per second, and stops `stop` m in front of it. Angles the robot cannot get
to, or from which only a detour leads to the point, are left out; from closer by is tried first.

Each pass is an episode folder like those of collect.py (episode.py), so nav_dataset/build_dataset.py reads
them: the position of every frame is in frames.csv, the whole drive in odom.csv. The start and end of every
pass together are in <out>/passes_<date>_<time>.csv. A pass counts as a success when the robot got there,
looks at the point and did not back up on the way: the camera looks ahead, so that would teach it wrongly.

Pause or losing its place ends the pass; it is driven again afterwards. Halting the job stops the robot.
"""
import argparse
import csv
import json
import math
import os
import signal
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rcl_interfaces.msg import Parameter, ParameterType
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String

from collect import FRONT, LATCHED, Collector           # next to this file
from demo_recording.approaches import approaches, facing, off_by, straight_enough
from demo_recording.episode import Episode
from demo_recording.topics import INSTRUCTION

NORMAL_SPEED = 0.5      # Nav2's speed for everything else (limo_nav2 nav2_params.yaml)
RUN_UP = 0.6            # m: a shorter approach is not worth recording
PASS_COLUMNS = ['pass', 'round', 'traj_id', 'angle_deg', 'point_x', 'point_y', 'start_x', 'start_y', 'start_yaw',
                'end_x', 'end_y', 'end_yaw', 'frames', 'result', 'success']


def say(text):
    print(text, flush=True)


class PointCollector(Collector):
    def __init__(self, a):
        super().__init__(a)
        self.halted = self.paused = self.lost = False
        self.backed_up = 0.0            # m driven backwards in this pass
        self.last_odom = None
        self.create_subscription(Bool, '/safety/pause', lambda m: setattr(self, 'paused', m.data), LATCHED)
        self.create_subscription(String, '/localization/status', self.on_localization, LATCHED)
        self.drive_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.plan_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.param_client = self.create_client(SetParameters, '/controller_server/set_parameters')

    def on_localization(self, msg):
        self.lost = json.loads(msg.data).get('state') not in ('localized', 'separate')

    def on_odom(self, msg):
        super().on_odom(msg)
        now = time.monotonic()
        if self.last_odom is not None and self.odom_v < -0.02:
            self.backed_up -= self.odom_v * min(now - self.last_odom, 0.2)
        self.last_odom = now

    # ---------------------------------------------------------------- Nav2

    def wait_for(self, future, seconds):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end and not self.halted:
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.result() if future.done() else None

    def stamped(self, pose):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = pose[0], pose[1]
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        return msg

    def path(self, start, goal):
        """Nav2's path as [(x, y), ...], [] when there is none."""
        request = ComputePathToPose.Goal(goal=self.stamped(goal), start=self.stamped(start), use_start=True)
        handle = self.wait_for(self.plan_client.send_goal_async(request), 5.0)
        if handle is None or not handle.accepted:
            return []
        answer = self.wait_for(handle.get_result_async(), 10.0)
        if answer is None or answer.status != GoalStatus.STATUS_SUCCEEDED:
            return []
        return [(p.pose.position.x, p.pose.position.y) for p in answer.result.path.poses]

    def drive(self, goal, timeout):
        """'ok', 'failed', 'timeout', 'interrupted' (paused, or it lost its place) or 'halted'."""
        sent, end = self.drive_client.send_goal_async(NavigateToPose.Goal(pose=self.stamped(goal))), time.monotonic() + 5.0
        while not sent.done() and time.monotonic() < end:       # also when halted: only then it can be cancelled
            rclpy.spin_once(self, timeout_sec=0.05)
        handle = sent.result() if sent.done() else None
        if handle is None or not handle.accepted:
            return 'failed'
        done, end = handle.get_result_async(), time.monotonic() + timeout
        while not done.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            why = 'halted' if self.halted else 'interrupted' if self.paused or self.lost else \
                'timeout' if time.monotonic() > end else ''
            if why:
                cancelled, until = handle.cancel_goal_async(), time.monotonic() + 3.0
                while not cancelled.done() and time.monotonic() < until:        # also when halted
                    rclpy.spin_once(self, timeout_sec=0.05)
                return why
        return 'ok' if done.result().status == GoalStatus.STATUS_SUCCEEDED else 'failed'

    def set_speed(self, speed):
        if not self.param_client.wait_for_service(timeout_sec=2.0):
            return say("Nav2's speed cannot be set: driving at its own")
        value = Parameter(name='FollowPath.desired_linear_vel')
        value.value.type = ParameterType.PARAMETER_DOUBLE
        value.value.double_value = float(speed)
        future = self.param_client.call_async(SetParameters.Request(parameters=[value]))
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

    # ---------------------------------------------------------------- one pass

    def choose(self, point, a, stop):
        """(start pose, end pose) for approach a, or None: this side cannot be driven."""
        here = self.map_pose()
        if here is None:
            return None
        for more in (0.0, 0.15, 0.3):                   # something wide stands there: stop farther off
            end = facing(point, a.angle, stop + more)
            for share in (1.0, 0.8, 0.6):
                if self.halted:
                    return None
                if a.distance * share < stop + more + RUN_UP:
                    break
                start = facing(point, a.angle, a.distance * share)
                if straight_enough(self.path(start, end), start, end) and self.path(here, start):
                    return start, end
        return None

    def wait_until_free(self):
        if self.paused or self.lost:
            say('   paused: waiting' if self.paused else '   waiting until the robot knows where it is')
        while (self.paused or self.lost) and not self.halted:
            self.spin_for(0.2)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--x', required=True, help='m, map frame; "object": the nearest <target> on the object map')
    p.add_argument('--y', required=True)
    p.add_argument('--target', default='chair', help='what stands there, for the instruction')
    p.add_argument('--angles', type=int, default=8, help='directions per round')
    p.add_argument('--rounds', type=int, default=3)
    p.add_argument('--distance', type=float, default=2.0, help='m from the point to the start of a pass')
    p.add_argument('--stop', type=float, default=0.5, help="m between the robot's front and the point at the end")
    p.add_argument('--rate', type=float, default=4.0, help='frames per second')
    p.add_argument('--speed', type=float, default=0.3, help='m/s')
    p.add_argument('--out', default=os.environ.get('LIMO_DEMO_DIR', '/data/demos'))
    p.add_argument('--image', default='/camera/color/image_raw/compressed')
    a = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if a.angles < 1 or a.rounds < 1:
        sys.exit('FAIL: angles and rounds must be at least 1')
    a.mode = 'point'                    # Collector: frames are saved while the robot moves

    # our own handlers: rclpy's would shut ROS down before the Nav2 goal is cancelled
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    node = PointCollector(a)
    signal.signal(signal.SIGINT, lambda *_: setattr(node, 'halted', True))
    signal.signal(signal.SIGTERM, lambda *_: setattr(node, 'halted', True))
    try:
        return collect(node, a)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def collect(node, a):
    node.spin_for(2.0)                  # latched topics, TF
    end = time.monotonic() + 30.0
    while node.map_pose() is None and not node.halted and time.monotonic() < end:
        node.spin_for(0.5)
    robot = node.map_pose()
    if robot is None:
        sys.exit('FAIL: the robot does not know where it is (no map -> base_link): start the job robot and wait')
    if node.state not in (None, 'IDLE', 'ARRIVED', 'FAILED'):
        sys.exit(f'FAIL: the mission is busy ({node.state}): cancel it first')
    if not (node.drive_client.wait_for_server(timeout_sec=10.0) and node.plan_client.wait_for_server(timeout_sec=10.0)):
        sys.exit('FAIL: Nav2 does not run: start the job robot first')

    thing = None
    if 'object' in (a.x, a.y):
        thing = node.nearest_target(robot)
        if thing is None:
            sys.exit(f'FAIL: no {node.target} on the object map: give x and y instead')
        point = (thing['x'], thing['y'])
    else:
        try:
            point = (float(a.x), float(a.y))
        except ValueError:
            sys.exit(f'FAIL: x and y must be numbers or "object", not {a.x}, {a.y}')
        near = node.nearest_target(point)               # an object clicked on the page: its size counts too
        if near and math.dist(point, (near['x'], near['y'])) < 0.3:
            thing = near
    stop = FRONT + a.stop + (thing['size'] / 2 if thing else 0.0)

    plan = approaches(point, robot, a.angles, a.rounds, a.distance)
    session = time.strftime('%Y%m%d_%H%M%S')
    os.makedirs(a.out, exist_ok=True)
    table = os.path.join(a.out, f'passes_{session}.csv')
    good = frames = driven = 0
    say(f'{len(plan)} passes to the {node.target} at ({point[0]:.2f}, {point[1]:.2f}): {a.angles} angles, '
        f'{a.rounds} rounds, {a.rate:g} frames/s')
    node.set_speed(a.speed)
    try:
        with open(table, 'w', newline='', encoding='utf-8') as f:
            rows = csv.writer(f)
            rows.writerow(PASS_COLUMNS)
            for approach in plan:
                result = 'interrupted'
                while result == 'interrupted' and not node.halted:
                    node.wait_until_free()
                    result, ok, n, row = one_pass(node, a, approach, point, stop, session, thing)
                    if row:
                        rows.writerow(row)
                        f.flush()
                        driven, good, frames = driven + 1, good + ok, frames + n
                if node.halted:
                    break
    finally:
        node.halted = False             # the last request still has to go out
        node.set_speed(NORMAL_SPEED)
    say(f'{driven} passes recorded, {good} good ones, {frames} frames: {table}')
    say(f'{"PASS" if good else "FAIL"}: {good} of {len(plan)} approaches collected')
    return 0 if good else 1


def one_pass(node, a, approach, point, stop, session, thing):
    """Drive one approach: (result, success, frames, row of the table or None: nothing was recorded)."""
    nothing = 0, 0, None
    title = f'pass {approach.number}, round {approach.round}, from {math.degrees(approach.angle):.0f}°'
    way = node.choose(point, approach, stop)
    if way is None:
        if node.halted:
            return 'halted', *nothing
        # no path at all while it is lost or held still says nothing about this side
        if node.paused or node.lost:
            return 'interrupted', *nothing
        say(f'{title}: no straight way from there, left out')
        return 'no way', *nothing
    say(f'{title}: to its start at ({way[0][0]:.2f}, {way[0][1]:.2f})')
    result = node.drive(way[0], 90.0)
    if result != 'ok':
        say(f'   {result}: did not get to the start')
        return result, *nothing

    node.spin_for(0.5)                  # stand still: the recording begins with a sharp picture
    start = node.map_pose() or way[0]
    count = 1
    traj_id = f'{session}_{node.target.replace(" ", "_")}_p{approach.number:03d}'
    while os.path.exists(os.path.join(a.out, traj_id)):         # an interrupted pass is driven again
        count += 1
        traj_id = f'{session}_{node.target.replace(" ", "_")}_p{approach.number:03d}_{count}'
    node.backed_up = 0.0
    node.episode = Episode(a.out, traj_id, {
        'instruction': INSTRUCTION.format(node.target), 'target': node.target, 'mode': 'point', 'rate': a.rate,
        'start': list(start), 'target_object': thing, 'session': session, 'pass': approach.number,
        'round': approach.round, 'angle_deg': round(math.degrees(approach.angle), 1), 'point': list(point)}, a.rate)
    result = node.drive(way[1], 60.0)
    episode, node.episode = node.episode, None
    end = node.map_pose() or (math.nan,) * 3
    far, past = off_by(point, end)
    planned = math.dist(point, way[1][:2])
    problem = result if result != 'ok' else 'too far off' if not far <= planned + 0.25 else \
        'not facing it' if not past <= math.radians(30) else 'backed up' if node.backed_up > 0.2 else \
        'hardly any pictures' if episode.frames < 4 else ''
    episode.meta.update(end=None if math.isnan(end[0]) else list(end), backed_up=round(node.backed_up, 2))
    episode.finish(problem.upper() or 'ARRIVED', not problem)
    say(f'   {episode.frames} frames, ended at ({end[0]:.2f}, {end[1]:.2f}): {problem or "good"}')
    row = [approach.number, approach.round, traj_id, f'{math.degrees(approach.angle):.1f}',
           *(f'{v:.3f}' for v in (*point, *start, *end)), episode.frames, problem or 'arrived', int(not problem)]
    return result, int(not problem), episode.frames, row


if __name__ == '__main__':
    sys.exit(main())
