#!/usr/bin/env python3
"""T13 Nav2 and return tests.

goals:  drive to every goal of a goals file at each speed; final position / heading error.
return: N times: remember the start, drive to a goal, come back; error at the start pose.

Errors are measured in the robot's own map (TF map -> base_link), and also against the true pose
when the simulation publishes /sim/ground_truth (start the sim with odom:=wheels).

  python3 scripts/nav_goals.py goals  --goals goals_small_house.yaml --speeds 0.5 0.35
  python3 scripts/nav_goals.py return --goals goals_small_house.yaml --runs 10
  (simulation: add --ros-args -p use_sim_time:=true)
"""
import argparse
import math
import sys

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rcl_interfaces.msg import Parameter, ParameterType
from rcl_interfaces.srv import SetParameters

from common import Sensors, init, now, spin_for, summary, wait_for, write_csv


def pose_msg(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def set_speed(nav, speed):
    client = nav.create_client(SetParameters, '/controller_server/set_parameters')
    client.wait_for_service(timeout_sec=5.0)
    p = Parameter()
    p.name = 'FollowPath.desired_linear_vel'
    p.value.type = ParameterType.PARAMETER_DOUBLE
    p.value.double_value = speed
    future = client.call_async(SetParameters.Request(parameters=[p]))
    rclpy.spin_until_future_complete(nav, future, timeout_sec=5.0)


def angle_diff(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def go(nav, sensors, goal, truth_goal=None):
    """Drive to goal (x, y, yaw in map). Returns a result row: ok, time, map errors, true errors."""
    t0 = now(nav)
    nav.goToPose(pose_msg(nav, *goal))
    while not nav.isTaskComplete():
        pass
    result = nav.getResult()
    spin_for(nav, 1.0)  # let the robot settle
    mp = sensors.map_pose()
    pos_err = math.dist(mp[:2], goal[:2]) if mp else float('nan')
    yaw_err = angle_diff(mp[2], goal[2]) if mp else float('nan')
    true_err = float('nan')
    tp = sensors.truth_pose()
    if tp and truth_goal is not None:
        true_err = math.dist(tp[:2], truth_goal[:2])
    row = [result == TaskResult.SUCCEEDED, round(now(nav) - t0, 1),
           round(pos_err, 3), round(math.degrees(yaw_err), 1), round(true_err, 3)]
    print(f'   {"reached" if row[0] else "NOT REACHED"} after {row[1]} s: off by {row[2]} m and {row[3]}°'
          + ('' if math.isnan(true_err) else f' (really {row[4]} m)'), flush=True)
    return row


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('test', choices=['goals', 'return'])
    parser.add_argument('--goals', required=True)
    parser.add_argument('--speeds', type=float, nargs='+', default=[0.5, 0.35])
    parser.add_argument('--runs', type=int, default=10)
    args = parser.parse_args(init(sys.argv))
    with open(args.goals, encoding='utf-8') as f:
        goals = [tuple(float(v) for v in g) for g in yaml.safe_load(f)['goals']]

    nav = BasicNavigator('nav_goals_test')
    sensors = Sensors(nav)
    nav.nav_to_pose_client.wait_for_server()
    if not wait_for(nav, lambda: sensors.map_pose() is not None, 20.0):
        raise SystemExit('no TF map -> base_link')
    header = ['speed', 'run', 'goal_x', 'goal_y', 'reached', 'time_s', 'pos_err_m', 'yaw_err_deg', 'true_pos_err_m']
    rows = []
    if args.test == 'goals':
        for speed in args.speeds:
            set_speed(nav, speed)
            for i, g in enumerate(goals, 1):
                print(f'goal {i}/{len(goals)} at {speed} m/s: to ({g[0]:.1f}, {g[1]:.1f})', flush=True)
                # true goal: the map starts at the robot's spawn, so map == world when spawned at 0,0,0
                row = go(nav, sensors, g, g)
                rows.append([speed, i, g[0], g[1], *row])
        set_speed(nav, 0.5)
    else:
        set_speed(nav, 0.5)
        for run in range(1, args.runs + 1):
            start = sensors.map_pose()
            truth_start = sensors.truth_pose()
            g = goals[(run - 1) % len(goals)]
            print(f'return {run}/{args.runs}: out to ({g[0]:.1f}, {g[1]:.1f})', flush=True)
            go(nav, sensors, g)
            print(f'return {run}/{args.runs}: back to the start ({start[0]:.2f}, {start[1]:.2f})', flush=True)
            row = go(nav, sensors, start, truth_start)
            rows.append([0.5, run, round(start[0], 3), round(start[1], 3), *row])
    write_csv(f'nav_{args.test}.csv', header, rows)
    for speed in sorted({r[0] for r in rows}):
        summary(f'{args.test} position error at {speed} m/s (map)', [r[6] for r in rows if r[0] == speed and r[4]])
        summary(f'{args.test} position error at {speed} m/s (true)', [r[8] for r in rows if r[0] == speed and r[4]])
    print(f'reached {sum(r[4] for r in rows)}/{len(rows)}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
