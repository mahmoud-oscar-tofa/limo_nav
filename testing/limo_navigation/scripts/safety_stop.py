#!/usr/bin/env python3
"""T13 safety: drive straight at an obstacle through the full safety chain and measure where the
collision monitor stops the robot.

Put the robot 2-3 m in front of a box or wall, facing it, with free space behind. Each run drives
forward at the test speed on the teleop input (/nav/teleop_cmd_vel -> twist_mux -> collision
monitor), waits until the robot stands still, logs the gap between the front edge and the obstacle,
then backs up to the start (backing up is only safe because it just came from there).

  python3 scripts/safety_stop.py --speeds 0.2 0.35 0.5 --runs 5
  (simulation: add --ros-args -p use_sim_time:=true)
"""
import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import Twist, Vector3
from rclpy.node import Node

from common import Sensors, init, now, pause_of, result, spin_for, summary, wait_for, write_csv


def drive(node, pub, sensors, v, until, timeout):
    """Publish v at 20 Hz until until() is true or timeout; then stop. While paused it sends nothing
    (this drives on the teleop input, which a pause does not hold) and goes on afterwards."""
    pause = pause_of(node)
    end = now(node) + timeout
    while now(node) < end and not until():
        if pause.on:
            for _ in range(3):
                pub.publish(Twist())
            end += pause.wait(node)
        pub.publish(Twist(linear=Vector3(x=v)))
        rclpy.spin_once(node, timeout_sec=0.05)
    for _ in range(3):
        pub.publish(Twist())
        spin_for(node, 0.05)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--speeds', type=float, nargs='+', default=[0.2, 0.35, 0.5])
    parser.add_argument('--runs', type=int, default=5)
    parser.add_argument('--topic', default='/nav/teleop_cmd_vel')
    args = parser.parse_args(init(sys.argv))
    node = Node('safety_stop_test')
    sensors = Sensors(node)
    pub = node.create_publisher(Twist, args.topic, 10)
    if not wait_for(node, lambda: sensors.odom is not None and sensors.scan is not None):
        raise SystemExit('no /odom or /scan')
    rows = []
    for v in args.speeds:
        for run in range(1, args.runs + 1):
            start = sensors.odom_xy()
            gap0 = sensors.front_gap()
            t0 = now(node)
            moving_since = [None]

            def stopped():
                # moving once, then standing still for 0.5 s while still commanding v
                t = now(node)
                if abs(sensors.speed()) > 0.05:
                    moving_since[0] = t
                    return False
                return moving_since[0] is not None and t - moving_since[0] > 0.5

            print(f'v={v} run {run}/{args.runs}: driving at the wall {gap0:.2f} m ahead, until the safety layer stops it', flush=True)
            drive(node, pub, sensors, v, stopped, timeout=30.0)
            spin_for(node, 0.5)
            gap = sensors.front_gap()
            travelled = math.dist(start, sensors.odom_xy())
            rows.append([v, run, round(gap0, 3), round(gap, 3), round(travelled, 3), round(now(node) - t0, 1)])
            print(f'v={v} run {run}: stopped {gap:.3f} m from the obstacle (travelled {travelled:.2f} m)', flush=True)
            result('safety', speed=v, run=run, stop_gap_m=round(gap, 3), travelled_m=round(travelled, 3))
            print(f'v={v} run {run}: backing up {travelled:.2f} m for the next run', flush=True)
            back = sensors.odom_xy()
            drive(node, pub, sensors, -0.2, lambda: math.dist(back, sensors.odom_xy()) >= travelled, timeout=30.0)
            spin_for(node, 1.0)
    write_csv('safety_stop.csv', ['speed', 'run', 'start_gap_m', 'stop_gap_m', 'travelled_m', 'time_s'], rows)
    for v in args.speeds:
        summary(f'stop gap at {v} m/s', [r[3] for r in rows if r[0] == v])
    worst = min(r[3] for r in rows)
    print(f'{"PASS" if worst >= 0.10 else "FAIL"}: smallest stop gap {worst:.3f} m (must be >= 0.10 m)')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
