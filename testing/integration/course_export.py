"""Bridge local sensor samples and the resulting box observations across ROS distributions."""
import array
from collections import deque
import json
import os
import select
import socket
import struct
import sys
import time

MAX_BODY = 4 * 1024 * 1024
MAX_HEADER = 32768
OBSERVATIONS = '/mission/box_observations'
MAX_OBSERVATION = 64 * 1024


def packet(topic, msg):
    from sensor_msgs.msg import CameraInfo, Image, LaserScan

    stamp = msg.header.stamp
    meta = dict(topic=topic, stamp_ns=stamp.sec * 10**9 + stamp.nanosec, frame=msg.header.frame_id)
    body = b''
    if isinstance(msg, Image):
        if msg.height * msg.step != len(msg.data) or len(msg.data) > MAX_BODY:
            raise ValueError('invalid image stride or payload length')
        meta.update(width=msg.width, height=msg.height, step=msg.step,
                    is_bigendian=msg.is_bigendian, encoding=msg.encoding)
        body = memoryview(msg.data).cast('B')
    elif isinstance(msg, CameraInfo):
        roi = msg.roi
        meta.update(width=msg.width, height=msg.height, distortion_model=msg.distortion_model,
                    k=list(msg.k), d=list(msg.d), r=list(msg.r), p=list(msg.p),
                    binning_x=msg.binning_x, binning_y=msg.binning_y,
                    roi=dict(x_offset=roi.x_offset, y_offset=roi.y_offset, width=roi.width,
                             height=roi.height, do_rectify=roi.do_rectify))
    elif isinstance(msg, LaserScan):
        if len(msg.ranges) > MAX_BODY // 4:
            raise ValueError('scan exceeds transport limit')
        for field in ('angle_min', 'angle_max', 'angle_increment', 'time_increment', 'scan_time',
                      'range_min', 'range_max'):
            meta[field] = getattr(msg, field)
        ranges = array.array('f', msg.ranges)
        if sys.byteorder != 'little':
            ranges.byteswap()
        body = memoryview(ranges).cast('B')
    else:
        raise ValueError('unsupported sensor message')
    header = json.dumps(meta, separators=(',', ':'), allow_nan=False).encode()
    if len(header) > MAX_HEADER:
        raise ValueError('sensor header exceeds transport limit')
    return struct.pack('!II', len(header), len(body)) + header, body


class CameraSampler:
    """Forward one complete acquired RGB, registered depth and calibration set at up to 8 Hz."""

    def __init__(self, send, wall_ns=time.time_ns, monotonic_ns=time.monotonic_ns):
        self.send = send
        self.wall_ns = wall_ns
        self.monotonic_ns = monotonic_ns
        self.rgb = '/camera/color/image_raw'
        self.depth = '/camera/depth/image_raw'
        self.info = '/camera/color/camera_info'
        self.history = {t: deque(maxlen=6) for t in (self.rgb, self.depth, self.info)}
        self.last_rgb = self.last_depth = -1
        self.next_send_ns = 0

    def receive(self, topic, message):
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        now = self.wall_ns()
        oldest = now - 250_000_000
        if not oldest <= stamp_ns <= now:
            return
        if self.last_rgb > now or self.last_depth > now:
            # UTC stepped back. Drop samples from the previous clock interval.
            for history in self.history.values():
                history.clear()
            self.last_rgb = self.last_depth = -1
        self.history[topic].append((stamp_ns, message))
        tick = self.monotonic_ns()
        if tick < self.next_send_ns:
            return
        depths = [v for v in self.history[self.depth] if oldest <= v[0] <= now and v[0] > self.last_depth]
        infos = [v for v in self.history[self.info] if oldest <= v[0] <= now]
        if not depths or not infos:
            return
        colors = sorted(self.history[self.rgb], key=lambda v: v[0], reverse=True)
        for color_stamp, color in colors:
            if color_stamp <= self.last_rgb or not oldest <= color_stamp <= now:
                continue
            depth_stamp, depth = min(depths, key=lambda v: abs(v[0]-color_stamp))
            info_stamp, info = min(infos, key=lambda v: abs(v[0]-color_stamp))
            if max(abs(color_stamp-depth_stamp), abs(color_stamp-info_stamp)) > 50_000_000:
                continue
            self.last_rgb, self.last_depth = color_stamp, depth_stamp
            self.next_send_ns = tick + 125_000_000
            for name, msg in ((self.info, info), (self.depth, depth), (self.rgb, color)):
                self.send(name, msg)
            return


def receive_observations(buffer):
    """Extract complete observation frames, retaining partial socket reads."""
    while len(buffer) >= 8:
        hlen, size = struct.unpack_from('!II', buffer)
        if not 0 < hlen <= MAX_HEADER or not 0 < size <= MAX_OBSERVATION:
            raise ValueError('invalid observation frame length')
        end = 8 + hlen + size
        if len(buffer) < end:
            break
        if json.loads(buffer[8:8+hlen]) != {'topic': OBSERVATIONS}:
            raise ValueError('unknown return channel')
        observation = buffer[8+hlen:end].decode('utf-8')
        del buffer[:end]
        yield observation


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image, LaserScan
    global OBSERVATIONS
    if os.getenv('LIMO_EXPORT_MODE') == 'search':
        OBSERVATIONS = '/mission/search_observations'
    from std_msgs.msg import String

    import course_telemetry

    topics = {
        '/camera/color/image_raw': Image,
        '/camera/depth/image_raw': Image,
        '/camera/color/camera_info': CameraInfo,
        '/scan': LaserScan,
    }

    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.settimeout(1.)
    # The host receiver may still be starting once Docker has initialized.
    end = time.monotonic() + 10.
    with sock:
        while True:
            try:
                sock.connect('/io/sensors.sock')
                break
            except (FileNotFoundError, ConnectionRefusedError):
                if time.monotonic() >= end:
                    raise
                time.sleep(.1)
        rclpy.init()
        node = rclpy.create_node('limo_course_sensor_export')
        incoming = bytearray()
        mode = os.getenv('LIMO_EXPORT_MODE', 'bridge')
        if mode in ('bridge', 'search'):
            pub = node.create_publisher(String, OBSERVATIONS, 1)
        elif mode == 'hallway':
            # Verify the separate stationary domain is idle before opening hardware.
            until = time.monotonic() + 2.
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.1)
                if any(node.count_publishers(t) for t in (*topics, '/cmd_vel', '/odom')):
                    raise RuntimeError('stationary domain is already in use')

        def read_observations():
            if select.select([sock], [], [], 0.)[0]:
                chunk = sock.recv(65536)
                if not chunk:
                    raise ConnectionError('sensor observer disconnected')
                incoming.extend(chunk)
                for observation in receive_observations(incoming):
                    pub.publish(String(data=observation))

        def telemetry(meta, body):
            header = json.dumps(meta, separators=(',', ':'), allow_nan=False).encode()
            if len(header) > MAX_HEADER or len(body) > MAX_BODY:
                raise ValueError('dashboard packet exceeds transport limit')
            sock.sendall(struct.pack('!II', len(header), len(body)) + header)
            if body:
                sock.sendall(body)

        sent = dict.fromkeys(topics, 0)
        def report_counts():
            print(json.dumps(dict(event='exported_sensor_samples', totals=sent)), flush=True)

        def send(topic, message):
            sent[topic] += 1
            header, data = packet(topic, message)
            sock.sendall(header)
            if data:
                sock.sendall(data)

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        try:
            camera_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
            sampler = CameraSampler(send)
            for topic, cls in topics.items():
                callback = send if topic == '/scan' else sampler.receive
                node.create_subscription(cls, topic, lambda m, t=topic, f=callback: f(t, m),
                                         qos if topic == '/scan' else camera_qos)
            grid_topic = '/map_live' if mode in ('search', 'observe') else '/map'
            course_telemetry.subscribe(node, telemetry, map_source=grid_topic)
            if mode in ('bridge', 'search'):
                node.create_timer(.02, read_observations)
            node.create_timer(10., report_counts)
            if mode == 'hallway':
                header = b'{"topic":"idle"}'
                sock.sendall(struct.pack('!II', len(header), 0) + header)
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
