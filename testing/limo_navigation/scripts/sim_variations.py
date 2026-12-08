#!/usr/bin/env python3
"""Simulation only: how far the robot really moves for a command, under one physics variation.

Start the sim with the variation (e.g. lateral_friction:=0.4 body_mass:=6.0 odom:=wheels), with
nothing else driving the robot, then run this. It drives open loop on /cmd_vel:
  straight  0.3 m/s for 4 s
  turn      0.5 rad/s for one full turn
  arc       0.2 m/s and 0.4 rad/s for 5 s
and compares the commanded motion, the true motion (/sim/ground_truth) and the wheel odometry
(/odom). Closed-loop parts (Nav2, the VLN adapter) must cope with the difference.

  python3 scripts/sim_variations.py --label friction0.4 --ros-args -p use_sim_time:=true
"""
import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import Twist, Vector3
from rclpy.node import Node

from common import Sensors, init, wait_for, write_csv, yaw_of


class Tracker:
    """Distance and unwrapped heading change of one odometry source."""

    def __init__(self, get):
        self.get = get
        self.reset()

    def reset(self):
        self.last = self.get()
        self.dist = 0.0
        self.turn = 0.0

    def update(self):
        now = self.get()
        self.dist += math.dist(now[:2], self.last[:2])
        self.turn += math.atan2(math.sin(now[2] - self.last[2]), math.cos(now[2] - self.last[2]))
        self.last = now


def odom_pose(msg):
    p = msg.pose.pose
    return p.position.x, p.position.y, yaw_of(p.orientation)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--label', default='default')
    args = parser.parse_args(init(sys.argv))
    node = Node('sim_variations')
    s = Sensors(node)
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    if not wait_for(node, lambda: s.odom is not None and s.truth is not None, 30.0):
        raise SystemExit('need /odom and /sim/ground_truth (start the sim with odom:=wheels)')
    truth = Tracker(lambda: odom_pose(s.truth))
    odom = Tracker(lambda: odom_pose(s.odom))
    clock = node.get_clock()
    rows = []
    for name, v, w, secs in [('straight', 0.3, 0.0, 4.0), ('turn', 0.0, 0.5, 2 * math.pi / 0.5), ('arc', 0.2, 0.4, 5.0)]:
        truth.reset()
        odom.reset()
        start = clock.now()
        while (clock.now() - start).nanoseconds * 1e-9 < secs:
            pub.publish(Twist(linear=Vector3(x=v), angular=Vector3(z=w)))
            rclpy.spin_once(node, timeout_sec=0.02)
            truth.update()
            odom.update()
        for _ in range(5):
            pub.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.05)
        settle = clock.now()
        while (clock.now() - settle).nanoseconds * 1e-9 < 1.5:  # coast to a stop, keep measuring
            rclpy.spin_once(node, timeout_sec=0.02)
            truth.update()
            odom.update()
        cmd_d, cmd_t = v * secs, w * secs
        rows.append([args.label, name, round(cmd_d, 3), round(truth.dist, 3), round(odom.dist, 3),
                     round(math.degrees(cmd_t), 1), round(math.degrees(truth.turn), 1), round(math.degrees(odom.turn), 1)])
        print(f'{args.label} {name}: distance cmd {cmd_d:.2f} true {truth.dist:.2f} odom {odom.dist:.2f} | '
              f'turn cmd {math.degrees(cmd_t):.0f} true {math.degrees(truth.turn):.0f} odom {math.degrees(odom.turn):.0f} deg')
    write_csv(f'sim_variations_{args.label}.csv',
              ['variation', 'move', 'cmd_dist_m', 'true_dist_m', 'odom_dist_m', 'cmd_turn_deg', 'true_turn_deg', 'odom_turn_deg'], rows)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
