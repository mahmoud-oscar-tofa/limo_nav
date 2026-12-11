"""Publish measured box surfaces from registered ROS RGB-D and a resident NanoOWL worker."""
from collections import deque
import hashlib
import json
from pathlib import Path
import select
import subprocess
import sys
import time

import cv2
import numpy as np

from nearest_box import rank

RGB = '/camera/color/image_raw'
DEPTH = '/camera/depth/image_raw'
INFO = '/camera/color/camera_info'
OBS = '/mission/box_observations'


def stamp(msg):
    s = msg.header.stamp
    return s.sec*10**9 + s.nanosec


class Detector:
    def __init__(self):
        self.p = subprocess.Popen(['bash', str(Path(__file__).with_name('box_gpu.sh')), '--resident'],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        try:
            if self.reply(75) != {'ready': True}:
                raise RuntimeError('invalid model handshake')
        except BaseException:
            self.close()
            raise

    def reply(self, timeout):
        if not select.select([self.p.stdout], [], [], timeout)[0]:
            raise TimeoutError('model worker timed out')
        return json.loads(self.p.stdout.readline())

    def detect(self, rgb):
        data = rgb.tobytes()
        self.p.stdin.write(data)
        self.p.stdin.flush()
        result = self.reply(4)
        if result['rgb_sha256'] != hashlib.sha256(data).hexdigest():
            raise ValueError('frame mismatch')
        return result['candidates']

    def close(self):
        try:
            self.p.stdin.close()
        except BrokenPipeError:
            pass
        try:
            self.p.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.p.terminate()
            self.p.wait(timeout=5)


def optical_points(rgb, depth, camera, candidates):
    if rgb.shape != (480,640,3) or depth.shape != rgb.shape[:2]:
        raise ValueError('expected aligned 640x480 RGB-D')
    fx, fy, cx, cy = camera
    if not np.isfinite(camera).all() or min(fx,fy) <= 0:
        raise ValueError('invalid RGB calibration')
    estimates, _ = rank(candidates, depth, camera)
    points = []
    for c, e in zip(candidates, estimates):
        if e is None or e[2]-e[0] > .20:
            raise ValueError('candidate has unresolved surface depth')
        x,y,r,b = c['box']
        u,v = (x+r)/2, (y+b)/2
        ray = np.array([(u-cx)/fx,(v-cy)/fy,1.])
        points.append((ray * (e[1]/np.linalg.norm(ray))).tolist())
    return points


def pixels(msg, dtype, channels):
    raw = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, -1)
    if raw.shape[1]*raw.dtype.itemsize != msg.step:
        raise ValueError('invalid image stride')
    cropped = raw[:, :msg.width*channels]
    return cropped.reshape(msg.height, msg.width, channels) if channels > 1 else cropped


def main():
    if sys.argv[1:] == ['--benchmark']:
        detector = Detector()
        try:
            rgb = np.zeros((480,640,3), np.uint8)
            times = []
            for _ in range(8):
                begin = time.monotonic()
                detector.detect(rgb)
                times.append(round((time.monotonic()-begin)*1000, 1))
            print(json.dumps(dict(source='synthetic black RGB8', resident_inference_ms=times)))
        finally:
            detector.close()
        return
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('limo_box_observer')
    colors, depths, infos = (deque(maxlen=5) for _ in range(3))
    for topic, cls, buffer in [(RGB, Image, colors), (DEPTH, Image, depths), (INFO, CameraInfo, infos)]:
        node.create_subscription(cls, topic, buffer.append, qos_profile_sensor_data)
    pub = node.create_publisher(String, OBS, 1)
    detector = None
    last = -1
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
            if not colors or not depths or not infos:
                continue
            if detector is None:
                detector = Detector()
                colors.clear(); depths.clear(); infos.clear()
                continue
            color = colors[-1]
            ts = stamp(color)
            if ts <= last or node.get_clock().now().nanoseconds-ts > 200_000_000:
                continue
            z, info = [min(q, key=lambda msg: abs(stamp(msg)-ts)) for q in (depths,infos)]
            if max(abs(stamp(m)-ts) for m in (z,info)) > 50_000_000:
                continue
            last = ts
            frame = color.header.frame_id
            obs = dict(stamp_ns=min(ts,stamp(z)), rgb_stamp_ns=ts, frame=frame, points=[])
            try:
                if not frame or any(m.header.frame_id != frame or (m.width,m.height)!=(640,480) for m in (color,z,info)):
                    raise ValueError('RGB-D and calibration must use the same registered optical frame and dimensions')
                if color.encoding not in ('rgb8','bgr8') or z.encoding not in ('16UC1','32FC1'):
                    raise ValueError('unsupported registered image encoding')
                rgb = pixels(color, np.uint8, 3)
                if color.encoding == 'bgr8':
                    rgb = cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB)
                dtype = ('>' if z.is_bigendian else '<') + ('u2' if z.encoding=='16UC1' else 'f4')
                depth = pixels(z,dtype,1).astype(float) * (.001 if z.encoding=='16UC1' else 1.)
                k = info.k
                obs['points'] = optical_points(rgb,depth,(k[0],k[4],k[2],k[5]),detector.detect(rgb))
            except ValueError as exc:
                obs['error'] = str(exc)
            pub.publish(String(data=json.dumps(obs,allow_nan=False)))
    finally:
        if detector:
            detector.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
