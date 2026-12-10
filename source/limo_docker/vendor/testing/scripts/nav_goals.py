#!/usr/bin/env python3
"""T13 Nav2 and return tests.

objects: runs times at each speed: drive to a random object of the object map (object_localization's
         /objects, or the file save_map wrote next to the map), as close as is safe, facing it;
         the gap left in front of it and the position error. Without objects: the goals file.
goals:   drive to every goal of a goals file at each speed; final position / heading error.
return:  N times: remember the start, drive to a goal (a random object with --objects-file), come
         back; error at the start pose.

Errors are measured in the robot's own map (TF map -> base_link), and also against the true pose
when the simulation publishes /sim/ground_truth (the sim's default odom:=limo, or odom:=wheels).

  python3 scripts/nav_goals.py objects --objects-file maps/test_area.objects.yaml --goals goals.yaml --runs 5
  python3 scripts/nav_goals.py goals  --goals goals_small_house.yaml --speeds 0.5 0.35
  python3 scripts/nav_goals.py return --goals goals_small_house.yaml --runs 10
  (simulation: add --ros-args -p use_sim_time:=true)
"""
import argparse
import math
import os
import random
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rcl_interfaces.msg import Parameter, ParameterType
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.srv import SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

import approach
from common import Sensors, init, now, pause_of, result, spin_for, summary, wait_clock, wait_for, write_csv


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


GOAL_TIMEOUT = 180.0        # s of robot time for one goal; then it is cancelled and counts as not reached
GOAL_WALL_TIMEOUT = 600.0   # s of wall time, in case the clock or Nav2's answer stops coming
STUCK_TIME = 30.0           # s without getting STUCK_PROGRESS closer: stuck, the goal is given up
STUCK_PROGRESS = 0.25       # m (Nav2's distance_remaining along its path)


def cancel(nav):
    """Cancel the running goal, at most 5 s (BasicNavigator.cancelTask() would wait without a limit)."""
    if nav.goal_handle is not None:
        rclpy.spin_until_future_complete(nav, nav.goal_handle.cancel_goal_async(), timeout_sec=5.0)


def go(nav, sensors, goal, truth_goal=None):
    """Drive to goal (x, y, yaw in map). Returns a result row: ok, time, map errors, true errors."""
    wait_clock(nav)
    pause = pause_of(nav)
    t0, paused = now(nav), 0.0         # the time of a pause is left out
    wall_end = time.monotonic() + GOAL_WALL_TIMEOUT
    nav.goToPose(pose_msg(nav, *goal))
    timed_out = False
    best, best_t = None, now(nav)       # closest distance_remaining so far, and when it got there
    while not nav.isTaskComplete():
        if pause.on:                    # Nav2 is held anyway (twist_mux): cancel, wait, send it again
            cancel(nav)
            wall_pause = time.monotonic()
            paused += pause.wait(nav)
            wall_end += time.monotonic() - wall_pause
            nav.goToPose(pose_msg(nav, *goal))
            best, best_t = None, now(nav)
            continue
        fb = nav.getFeedback()
        left = fb.distance_remaining if fb else 0.0
        if left > 0 and (best is None or left < best - STUCK_PROGRESS):
            best, best_t = left, now(nav)
        why = None
        if now(nav) - t0 - paused > GOAL_TIMEOUT or time.monotonic() > wall_end:
            why = f'not there after {now(nav) - t0 - paused:.0f} s'
        elif now(nav) - best_t > STUCK_TIME:
            why = f'stuck: not {STUCK_PROGRESS} m closer in {STUCK_TIME:.0f} s'
        if why:
            print(f'   {why}: cancelling the goal', flush=True)
            cancel(nav)
            timed_out = True
            break
    result = None if timed_out else nav.getResult()
    spin_for(nav, 1.0)  # let the robot settle
    mp = sensors.map_pose()
    pos_err = math.dist(mp[:2], goal[:2]) if mp else float('nan')
    yaw_err = angle_diff(mp[2], goal[2]) if mp else float('nan')
    true_err = float('nan')
    tp = sensors.truth_pose()
    if tp and truth_goal is not None:
        true_err = math.dist(tp[:2], truth_goal[:2])
    row = [result == TaskResult.SUCCEEDED, round(now(nav) - t0 - paused, 1),
           round(pos_err, 3), round(math.degrees(yaw_err), 1), round(true_err, 3)]
    print(f'   {"reached" if row[0] else "NOT REACHED"} after {row[1]} s: off by {row[2]} m and {row[3]}°'
          + ('' if math.isnan(true_err) else f' (really {row[4]} m)'), flush=True)
    return row


GAPS = []                   # gap left in front of each object reached (objects test)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def known_objects(nav, path):
    """The object map: object_localization's /objects (seen now) and the file saved with the map
    (seen while mapping); an object in both counts once, as seen now."""
    live = {}

    def keep(msg):
        for d in msg.detections:
            h = max(d.results, key=lambda r: r.hypothesis.score, default=None)
            c = d.bbox.center.position
            live[d.id] = {'id': d.id, 'class': h.hypothesis.class_id if h else d.id,
                          'x': c.x, 'y': c.y, 'z': c.z, 'size': d.bbox.size.x}
    try:
        from vision_msgs.msg import Detection3DArray
        nav.create_subscription(Detection3DArray, '/objects', keep, LATCHED)
        spin_for(nav, 2.0)
    except ImportError:
        pass
    objs = list(live.values())
    if path and os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            for o in (yaml.safe_load(f) or {}).get('objects', []):
                if not any(p['class'] == o['class'] and math.dist((p['x'], p['y']), (o['x'], o['y'])) < 0.5
                           for p in objs):
                    objs.append(o)
    return objs


def costmap(nav, timeout=10.0):
    got = {}
    sub = nav.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                  lambda m: got.setdefault('m', m), LATCHED)
    wait_for(nav, lambda: 'm' in got, timeout)
    nav.destroy_subscription(sub)
    return approach.Grid.from_msg(got['m']) if 'm' in got else None


def plan_approach(nav, sensors, obj, tries=8, farther_than=0.0):
    """The nearest safe pose in front of obj (gap > farther_than) that Nav2 can plan a path to:
    (gap, x, y, yaw) or None."""
    grid = costmap(nav)
    if grid is None:
        print('   no /global_costmap/costmap', flush=True)
        return None
    poses = [p for p in approach.approach_poses(grid, obj) if p[0] > farther_than + 1e-6]
    here = sensors.map_pose()
    start = pose_msg(nav, *here) if here else None
    for gap, x, y, yaw in poses[:tries * 3:3] if len(poses) > tries else poses:
        if start is None or nav.getPath(start, pose_msg(nav, x, y, yaw), use_start=True) is not None:
            return gap, x, y, yaw
    return None


APPROACH_TRIES = 3       # poses tried per object, each RETRY_STEP farther than the last
RETRY_STEP = 0.1         # m
BACK_OFF = 0.3           # m reversed after an object is reached: right in front of it, the camera
                         # puts it in the costmap and Nav2's controller will not turn away from it


def back_off(nav):
    nav.backup(backup_dist=BACK_OFF, backup_speed=0.1, time_allowance=10)
    end = time.monotonic() + 15.0
    while not nav.isTaskComplete() and time.monotonic() < end:
        pass
    if not nav.isTaskComplete():
        cancel(nav)


def approach_object(nav, sensors, obj, speed, run, rows):
    print(f'approach {run} at {speed} m/s: {obj["id"]} ({obj["class"]}) at ({obj["x"]:.2f}, {obj["y"]:.2f})',
          flush=True)
    planned, row, spent, gap = None, None, 0.0, -RETRY_STEP
    for attempt in range(APPROACH_TRIES):  # not there (stuck, blocked): a pose a bit farther away
        if attempt:
            back_off(nav)               # out of the inflated zone it got stuck in, or nothing plans
        planned = plan_approach(nav, sensors, obj, farther_than=gap + RETRY_STEP if attempt else 0.0)
        if planned is None and not attempt:
            back_off(nav)               # the last test may have left it too close to something
            planned = plan_approach(nav, sensors, obj)
        if planned is None:
            break
        gap, x, y, yaw = planned
        print(f'   to ({x:.2f}, {y:.2f}), {gap:.2f} m in front of it', flush=True)
        row = go(nav, sensors, (x, y, yaw), None)
        spent += row[1]
        if row[0]:
            break
    if row is None:
        print('   no safe pose Nav2 can reach in front of it: counts as not reached', flush=True)
        result('approach', speed=speed, run=run, object=obj['id'], cls=obj['class'], reached=False, no_pose=True)
        rows.append([speed, run, round(obj['x'], 3), round(obj['y'], 3), False] + [float('nan')] * 4)
        return
    row[1] = round(spent, 1)
    mp = sensors.map_pose()
    got = round(approach.front_gap(mp, obj), 3) if mp else float('nan')
    print(f'   gap left in front of it: {got} m (planned {gap})', flush=True)
    if row[0]:
        GAPS.append(got)
        back_off(nav)
    rows.append([speed, run, round(x, 3), round(y, 3), *row])
    result('nav', speed=speed, goal=run, reached=row[0], time_s=row[1], pos_err_m=row[2], yaw_err_deg=row[3])
    result('approach', speed=speed, run=run, object=obj['id'], cls=obj['class'], reached=row[0],
           gap_planned_m=gap, gap_m=got, time_s=row[1], pos_err_m=row[2])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('test', choices=['objects', 'goals', 'return'])
    parser.add_argument('--goals', help='goals file (x, y, yaw); objects / return: used when no object is known')
    parser.add_argument('--objects-file', help='the object map saved with the map (save_map)')
    parser.add_argument('--speeds', type=float, nargs='+', default=[0.5, 0.35])
    parser.add_argument('--runs', type=int, default=10)
    parser.add_argument('--seed', type=int, help='random object order (default: a new one, printed)')
    args = parser.parse_args(init(sys.argv))
    goals = []
    if args.goals and os.path.exists(args.goals):
        with open(args.goals, encoding='utf-8') as f:
            goals = [tuple(float(v) for v in g) for g in yaml.safe_load(f)['goals']]

    nav = BasicNavigator('nav_goals_test')
    sensors = Sensors(nav)
    nav.nav_to_pose_client.wait_for_server()
    if not wait_for(nav, lambda: sensors.map_pose() is not None, 20.0):
        raise SystemExit('no TF map -> base_link')
    header = ['speed', 'run', 'goal_x', 'goal_y', 'reached', 'time_s', 'pos_err_m', 'yaw_err_deg', 'true_pos_err_m']
    rows = []
    objects = known_objects(nav, args.objects_file) if args.test in ('objects', 'return') else []
    seed = args.seed if args.seed is not None else random.randrange(10000)
    rng = random.Random(seed)
    if args.test in ('objects', 'return'):
        print(f'{len(objects)} objects known: {", ".join(o["id"] for o in objects) or "none"}; seed {seed}', flush=True)
    if args.test == 'objects' and not objects:
        raise SystemExit('no objects on the map: nothing to approach (map with the objects job running, '
                         'then save_map)')
    if not goals and args.test in ('goals', 'return') and not objects:
        raise SystemExit('no goals file')
    if args.test == 'objects':
        for speed in args.speeds:
            set_speed(nav, speed)
            for run in range(1, args.runs + 1):
                approach_object(nav, sensors, rng.choice(objects), speed, run, rows)
        set_speed(nav, 0.5)
    elif args.test == 'goals':
        for speed in args.speeds:
            set_speed(nav, speed)
            for i, g in enumerate(goals, 1):
                print(f'goal {i}/{len(goals)} at {speed} m/s: to ({g[0]:.1f}, {g[1]:.1f})', flush=True)
                # true goal: the map starts at the robot's spawn, so map == world when spawned at 0,0,0
                row = go(nav, sensors, g, g)
                rows.append([speed, i, g[0], g[1], *row])
                result('nav', speed=speed, goal=i, reached=row[0], time_s=row[1], pos_err_m=row[2],
                       yaw_err_deg=row[3])
        set_speed(nav, 0.5)
    else:
        set_speed(nav, 0.5)
        here = sensors.map_pose()
        if math.hypot(here[0], here[1]) > 0.3:   # missions start on the start mark: where mapping began,
            print('to the start mark (0, 0) first', flush=True)    # free, unlike the last test's goal
            if objects:
                back_off(nav)
            go(nav, sensors, (0.0, 0.0, 0.0))
        for run in range(1, args.runs + 1):
            start = sensors.map_pose()
            truth_start = sensors.truth_pose()
            if objects:
                obj = rng.choice(objects)
                planned = plan_approach(nav, sensors, obj, farther_than=0.45)  # this test is the way back
                g = planned[1:] if planned else None
                print(f'return {run}/{args.runs}: out to {obj["id"]}', flush=True)
            else:
                g = goals[(run - 1) % len(goals)]
            if g is None:
                print('   no safe pose in front of it: this run goes nowhere', flush=True)
            else:
                print(f'return {run}/{args.runs}: out to ({g[0]:.1f}, {g[1]:.1f})', flush=True)
                go(nav, sensors, g)
                if objects:
                    back_off(nav)
            print(f'return {run}/{args.runs}: back to the start ({start[0]:.2f}, {start[1]:.2f})', flush=True)
            row = go(nav, sensors, start, truth_start)
            rows.append([0.5, run, round(start[0], 3), round(start[1], 3), *row])
            result('return', run=run, reached=row[0], time_s=row[1], pos_err_m=row[2], yaw_err_deg=row[3])
    write_csv(f'nav_{args.test}.csv', header, rows)
    for speed in sorted({r[0] for r in rows}):
        summary(f'{args.test} position error at {speed} m/s (map)', [r[6] for r in rows if r[0] == speed and r[4]])
        summary(f'{args.test} position error at {speed} m/s (true)', [r[8] for r in rows if r[0] == speed and r[4]])
    if GAPS:
        summary('gap left in front of the object (m)', GAPS)
    print(f'reached {sum(r[4] for r in rows)}/{len(rows)}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
