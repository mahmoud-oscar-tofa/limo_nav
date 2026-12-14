#!/usr/bin/env python3
"""Collect approach data for LightNav-0: camera frames and positions while the robot heads for an object.

  ros2 run demo_recording collect.py --target chair [--mode mission|manual] [--rate 4] [--timeout 300]
      [--out /data/demos] [--ros-args -p use_sim_time:=true]

Started from the app (Tests page, job "collect", or the Record button next to Find):
- mode mission: the robot drives itself. A <target> on the object map: straight there (/mission/goto,
  the nearest one); otherwise a search (/mission/target_class) and then the guide to it. Frames are
  saved while the mission heads for the object (DRIVE, GUIDE, APPROACH). It ends with the mission's
  result; success = ARRIVED.
- mode manual: a person drives to the object (gamepad or app); frames are saved while it moves. It
  ends when the job is halted; success = the robot's front within 0.6 m of a <target> on the object
  map, facing it within 30 deg.
Halting the job also cancels the mission (the robot stops). The episode folder and the index row
are written either way (episode.py says what is in them). Data stays on the robot (/data), never in
git: copy it to the shared storage, then nav_dataset/build_dataset.py --index <out>/index.csv.
"""
import argparse
import json
import math
import os
import signal
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener

from demo_recording.episode import Episode, moving, should_record
from demo_recording.topics import INSTRUCTION

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
FRONT = 0.161           # base_link to the front of the LIMO's footprint (mission_control.approach)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class Collector(Node):
    def __init__(self, a):
        super().__init__('collect')
        self.a = a
        self.target = a.target.replace('_', ' ').strip().lower()     # job params have no spaces
        self.state, self.result, self.objects = None, None, []
        self.odom_v = self.odom_w = 0.0
        self.boxes = []          # (t, cx, cy, score) of the target, last 2 s
        self.episode = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(CompressedImage, a.image, self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(String, '/mission/state', self.on_state, LATCHED)
        self.create_subscription(String, '/mission/result', self.on_result, LATCHED)
        try:
            from vision_msgs.msg import Detection2DArray, Detection3DArray
            self.create_subscription(Detection2DArray, '/detections', self.on_detections, 10)
            self.create_subscription(Detection3DArray, '/objects', self.on_objects, LATCHED)
        except ImportError:
            self.get_logger().warn('no vision_msgs: no target boxes and no object map')
        self.goto_pub = self.create_publisher(String, '/mission/goto', 10)
        self.target_pub = self.create_publisher(String, '/mission/target_class', 10)
        self.cancel_pub = self.create_publisher(Empty, '/mission/cancel', 10)

    # ---------------------------------------------------------------- inputs

    def on_state(self, msg):
        self.state = msg.data

    def on_result(self, msg):
        try:
            self.result = json.loads(msg.data)
        except ValueError:
            pass

    def on_objects(self, msg):
        out = []
        for d in msg.detections:
            h = max(d.results, key=lambda r: r.hypothesis.score, default=None)
            if h is not None:
                c = d.bbox.center.position
                out.append({'id': d.id, 'class': h.hypothesis.class_id, 'x': c.x, 'y': c.y, 'z': c.z,
                            'size': d.bbox.size.x})
        self.objects = out

    def on_detections(self, msg):
        t = stamp(msg.header)
        best = None
        for d in msg.detections:
            for r in d.results:
                if r.hypothesis.class_id == self.target and (best is None or r.hypothesis.score > best[2]):
                    best = (d.bbox.center.position.x, d.bbox.center.position.y, r.hypothesis.score)
        if best:
            self.boxes.append((t, *best))
        self.boxes = [b for b in self.boxes if t - b[0] <= 2.0]

    def on_odom(self, msg):
        self.odom_v, self.odom_w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        if self.episode is None:
            return
        p = msg.pose.pose
        self.episode.pose(stamp(msg.header), (p.position.x, p.position.y, yaw_of(p.orientation)),
                          self.map_pose(), self.odom_v, self.odom_w)

    def on_image(self, msg):
        if self.episode is None or not should_record(self.a.mode, self.state, moving(self.odom_v, self.odom_w)):
            return
        t = stamp(msg.header)
        near = [b for b in self.boxes if abs(b[0] - t) <= 0.3]
        box = min(near, key=lambda b: abs(b[0] - t))[1:] if near else None
        self.episode.frame(t, bytes(msg.data), box)

    # ---------------------------------------------------------------- helpers

    def map_pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def nearest_target(self, pose):
        mine = [o for o in self.objects if o['class'] == self.target]
        if not mine or pose is None:
            return None
        return min(mine, key=lambda o: math.hypot(o['x'] - pose[0], o['y'] - pose[1]))

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def close_to(self, obj, pose, gap=0.6, facing=math.radians(30)):
        if obj is None or pose is None:
            return False
        fx, fy = pose[0] + FRONT * math.cos(pose[2]), pose[1] + FRONT * math.sin(pose[2])
        bearing = math.atan2(obj['y'] - pose[1], obj['x'] - pose[0]) - pose[2]
        return (math.hypot(obj['x'] - fx, obj['y'] - fy) - obj['size'] / 2 <= gap
                and abs(math.remainder(bearing, 2 * math.pi)) <= facing)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--target', required=True, help='a detector class (dining_table for "dining table")')
    p.add_argument('--mode', choices=['mission', 'manual'], default='mission')
    p.add_argument('--rate', type=float, default=4.0, help='frames per second at most')
    p.add_argument('--timeout', type=float, default=300.0, help='s; the episode ends then')
    p.add_argument('--out', default=os.environ.get('LIMO_DEMO_DIR', '/data/demos'))
    p.add_argument('--image', default='/camera/color/image_raw/compressed')
    a = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = Collector(a)
    log = node.get_logger()
    stop = {'now': False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(now=True))      # halt: end the episode cleanly
    signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True))
    node.spin_for(2.0)                       # latched state / objects, TF, a first image
    start = node.map_pose()
    waited = time.monotonic() + 30.0         # never assume the start: wait until the robot is localized
    while start is None and not stop['now'] and time.monotonic() < waited:
        node.spin_for(0.5)
        start = node.map_pose()
    if start is None:
        sys.exit('FAIL: the robot is not localized (no map -> base_link): start the robot job and wait')
    target_obj = node.nearest_target(start)
    instruction = INSTRUCTION.format(node.target)
    if a.mode == 'mission':
        if node.state not in (None, 'IDLE', 'ARRIVED', 'FAILED'):
            sys.exit(f'the mission is busy ({node.state}): cancel it first')
        if node.state is None:
            sys.exit('no mission_control (/mission/state): start the robot job first')

    traj_id = time.strftime('%Y%m%d_%H%M%S') + '_' + node.target.replace(' ', '_')
    meta = {'instruction': instruction, 'target': node.target, 'mode': a.mode, 'rate': a.rate,
            'start': list(start) if start else None, 'target_object': target_obj}
    node.episode = Episode(a.out, traj_id, meta, a.rate)
    print(f'recording {node.episode.dir}: "{instruction}" ({a.mode})', flush=True)

    node.result = None
    if a.mode == 'mission':
        if target_obj:
            node.goto_pub.publish(String(data=json.dumps({k: target_obj[k] for k in ('id', 'class', 'x', 'y', 'z', 'size')})))
            print(f'driving to {target_obj["id"]} at ({target_obj["x"]:.2f}, {target_obj["y"]:.2f})', flush=True)
        else:
            node.target_pub.publish(String(data=node.target))
            print(f'no {node.target} on the object map: searching for it', flush=True)
    else:
        print(f'drive to the {node.target}; halt the job when the robot stands in front of it', flush=True)

    end = time.monotonic() + a.timeout
    started = False
    result = 'TIMEOUT'
    while not stop['now'] and time.monotonic() < end:
        node.spin_for(0.2)
        if a.mode == 'mission':
            # the mission keeps re-sending its last result, so only a result after this mission has
            # run (state active, then ended) counts
            active = node.state not in ('IDLE', None, 'ARRIVED', 'FAILED')
            started = started or active
            if started and not active:
                node.spin_for(1.5)                 # the result is re-sent every second
                result = (node.result or {}).get('result', 'UNKNOWN')
                break
            if not started and time.monotonic() > end - a.timeout + 15.0:
                result = 'NOT STARTED'             # the mission ignored the request (busy, e-stop)
                break
    else:
        result = 'HALTED' if stop['now'] else 'TIMEOUT'
    if a.mode == 'mission' and result in ('HALTED', 'TIMEOUT'):
        node.cancel_pub.publish(Empty())           # the robot stops with the episode
        node.spin_for(0.3)

    pose = node.map_pose()
    if a.mode == 'mission':
        success = result == 'ARRIVED'
    else:
        result = 'STOPPED'
        success = node.close_to(node.nearest_target(pose), pose)
    index = node.episode.finish(result, success)
    ep = node.episode
    print(f'{ep.frames} frames, {ep.poses} poses; result {result}', flush=True)
    print(f'{"PASS" if success and ep.frames else "FAIL"}: episode {traj_id} '
          f'{"saved as a success" if success else "saved, not a success"} ({index})', flush=True)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if success and ep.frames else 1


if __name__ == '__main__':
    sys.exit(main())
