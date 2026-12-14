#!/usr/bin/env python3
"""Record one approach demonstration (T11).

  ros2 run demo_recording record_demo.py --traj-id 0007 --target chair [--out <bag dir>] [--index index.csv]

Publishes "Go to the <class> in front and stop." on vln/instruction, records the topics of the
demonstration format into <out>/<traj-id> (mcap) until Ctrl+C, asks whether the approach succeeded,
and appends a row to the index. Start O3's detection node first: without /detections the bag fails
check_bag.py. Bags go on shared storage, never in git (S1).
"""
import argparse
import csv
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from demo_recording.topics import DEMO_CLASSES, INDEX_COLUMNS, INSTRUCTION, TOPICS


class Recorder(Node):
    def __init__(self, instruction):
        super().__init__('record_demo')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, 'vln/instruction', latched)
        self.instruction = instruction
        self.create_timer(1.0, self.publish)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

    def publish(self):
        self.pub.publish(String(data=self.instruction))

    def start_pose(self):
        """Robot pose at the start: map frame if there is a map, else odom."""
        # No lookup timeout: it would block this node, so /tf could not arrive while it waits.
        # Spin a little first, then ask without waiting.
        spin_for(self, 1.0)
        for frame in ('map', 'odom'):
            try:
                t = self.tf.lookup_transform(frame, 'base_link', Time())
            except TransformException:
                continue
            q = t.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return t.transform.translation.x, t.transform.translation.y, yaw
        return float('nan'), float('nan'), float('nan')

    def has_publisher(self, topic):
        return self.count_publishers(topic) > 0


def spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--traj-id', required=True)
    parser.add_argument('--target', required=True, choices=DEMO_CLASSES)
    parser.add_argument('--out', default=os.environ.get('LIMO_DEMO_DIR', os.path.expanduser('~/limo_demos')))
    parser.add_argument('--index', default='index.csv', help='material/demonstrations/index.csv')
    parser.add_argument('--sim', action='store_true', help='simulation: stamp the bag with sim time')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    bag = os.path.join(args.out, args.traj_id)
    if os.path.exists(bag):
        sys.exit(f'{bag} already exists; pick another --traj-id')
    os.makedirs(args.out, exist_ok=True)
    instruction = INSTRUCTION.format(args.target)

    rclpy.init(args=['--ros-args', '-p', f'use_sim_time:={str(args.sim).lower()}'])
    node = Recorder(instruction)
    spin_for(node, 1.5)  # discover publishers, fill TF
    missing = [t for t in TOPICS if t not in ('/vln/instruction', '/tf_static') and not node.has_publisher(t)]
    if missing:
        print('WARNING no publisher yet for: ' + ', '.join(missing))
    x, y, yaw = node.start_pose()
    node.publish()

    cmd = ['ros2', 'bag', 'record', '-s', 'mcap', '-o', bag, *TOPICS]
    if args.sim:
        cmd.append('--use-sim-time')
    rec = subprocess.Popen(cmd)
    print(f'recording {bag}: "{instruction}". Drive the approach, then press Ctrl+C.')
    try:
        while rec.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    if rec.poll() is None:
        rec.send_signal(signal.SIGINT)
    rec.wait()
    node.destroy_node()
    rclpy.try_shutdown()

    answer = input('Stopped <= 0.5 m in front of the object (success)? [y/N] ').strip().lower()
    success = 1 if answer.startswith('y') else 0
    new_file = not os.path.exists(args.index)
    with open(args.index, 'a', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(INDEX_COLUMNS)
        w.writerow([args.traj_id, instruction, args.target, f'{x:.3f}', f'{y:.3f}', f'{yaw:.3f}', success, bag])
    print(f'added {args.traj_id} to {args.index}; check it with: ros2 run demo_recording check_bag.py {bag}')


if __name__ == '__main__':
    main()
