#!/usr/bin/env python3
"""T13 keep-up: watch a guided mission and measure how fast the robot stops when the user falls
behind, and whether it resumes when they catch up.

Run it next to a mission. Each time /user/distance goes above 1.5 m (or NaN) during GUIDE it starts
a clock and logs the time until the robot stands still (|v| < 0.02 m/s on /odom), and the time from
the user being back within 1.0 m until the robot moves again. Stops at ARRIVED / FAILED.

  python3 scripts/keep_up.py --runs 5
  (simulation: add --ros-args -p use_sim_time:=true)
"""
import argparse
import math
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String

from common import Sensors, init, now, result, summary, write_csv


class Watcher(Node):
    def __init__(self):
        super().__init__('keep_up_test')
        self.sensors = Sensors(self)
        self.state = ''
        self.distance = float('nan')
        self.create_subscription(String, '/mission/state', lambda m: setattr(self, 'state', m.data), 10)
        self.create_subscription(Float32, '/user/distance', lambda m: setattr(self, 'distance', m.data), 10)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--runs', type=int, default=1)
    parser.add_argument('--stop-at', type=float, default=1.5)
    parser.add_argument('--resume-at', type=float, default=1.0)
    args = parser.parse_args(init(sys.argv))
    w = Watcher()
    rows = []
    for run in range(1, args.runs + 1):
        print(f'run {run}: waiting for GUIDE')
        while w.state != 'GUIDE':
            rclpy.spin_once(w, timeout_sec=0.1)
        event = None  # dict of the current fall-behind event
        while w.state == 'GUIDE':
            rclpy.spin_once(w, timeout_sec=0.02)
            t = now(w)
            d, v = w.distance, abs(w.sensors.speed())
            behind = math.isnan(d) or d > args.stop_at
            if event is None and behind:
                event = {'t_behind': t, 't_stopped': None, 't_back': None, 't_moving': None}
            elif event is not None:
                if event['t_stopped'] is None and v < 0.02:
                    event['t_stopped'] = t
                if event['t_back'] is None and not math.isnan(d) and d <= args.resume_at:
                    event['t_back'] = t
                if event['t_back'] is not None and v > 0.05:
                    event['t_moving'] = t
                    rows.append(record(run, event))
                    event = None
        if event is not None:
            rows.append(record(run, event))
        print(f'run {run}: mission went to {w.state}')
    write_csv('keep_up.csv', ['run', 'stop_time_s', 'resume_time_s', 'resumed'], rows)
    summary('time until stopped', [r[1] for r in rows])
    summary('time until resumed', [r[2] for r in rows])
    worst = max((r[1] for r in rows if r[1] is not None), default=float('nan'))
    print(f'{"PASS" if worst <= 2.0 else "FAIL"}: slowest stop {worst:.2f} s (must be <= 2 s)')
    rclpy.shutdown()


def record(run, e):
    stop = None if e['t_stopped'] is None else round(e['t_stopped'] - e['t_behind'], 2)
    resume = None if e['t_moving'] is None else round(e['t_moving'] - e['t_back'], 2)
    print(f'run {run}: stopped after {stop} s, resumed {resume} s after the user caught up')
    result('keepup', run=run, stop_time_s=stop, resume_time_s=resume, resumed=e['t_moving'] is not None)
    return [run, stop, resume, e['t_moving'] is not None]


if __name__ == '__main__':
    main()
