"""Puts the detections from /detections on the map.

For every box: median depth over its inner 50 %, back-projected with the camera intrinsics, moved to
the map with TF at the image's own time. Then:
- /objects (vision_msgs/Detection3DArray, map frame, latched): every object seen at least min_hits (2)
  times, so the map knows where the chairs, bottles, ... are, with its colour as a second hypothesis
  ("color:red"). Everything the detector knows except people, they move. Also /objects/markers.
- /objects/photos (sensor_msgs/CompressedImage, the last 200 latched): a picture of each object, cut out
  of the detector's image (/detections/frame), again when there is a clearly better view. frame_id is
  its key; the object names it with a hypothesis "photo:<key>".
- /mission/target_pose: the object of /mission/target_class, once 5 sightings agree within 0.2 m,
  facing it from the robot. /target/distance: its distance from the robot (NaN after 1 s unseen).
  With /mission/target_color set only objects of about that colour count.
- /objects/tag (String, JSON {"class", "x", "y", "size", "color"}): a mission puts what it found on the
  map itself; such an object stays until /objects/clear.
- /localization/status, /map/event (limo_mapping sessions): nothing is mapped while the robot does not
  know where it is, and objects move along when a separate piece of map is joined.
The object map starts with the objects saved with the map (parameter objects_file, written by
save_objects), or empty; it is cleared when the map goes away for 5 s after there was one (a new
map), or on /objects/clear.
"""
import hashlib
import json
import math
import os
import time
from collections import deque

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Float32, String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray, Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from limo_mapping.sessions_core import part_of
from object_detection import color as colors
from object_localization.core import (PHOTO, ObjectMap, TargetTrack, back_project, box_depth, box_to_depth,
                                      depth_in_m, mask_depth, photo_box, photo_folder, to_centre,
                                      view_quality)

# The detections of an image come 1-2 s after it, and need the depth image of that moment
DEPTH_KEPT, DEPTH_EVERY = 4.0, 0.1      # s
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
PHOTOS = QoSProfile(depth=200, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
PHOTO_SIZE = 320        # pixels, its longer side

COLORS = {'bottle': (0.2, 0.6, 1.0), 'cup': (1.0, 0.6, 0.1), 'backpack': (0.6, 0.3, 0.9),
          'laptop': (0.1, 0.8, 0.5), 'chair': (0.9, 0.2, 0.3), 'suitcase': (0.3, 0.3, 0.3),
          'couch': (0.6, 0.4, 0.2), 'dining table': (0.8, 0.7, 0.3), 'tv': (0.1, 0.1, 0.6),
          'potted plant': (0.2, 0.7, 0.2), 'bed': (0.9, 0.5, 0.7)}   # others: grey


def transform_point(t, p):
    """Apply a geometry_msgs TransformStamped to a point (x, y, z)."""
    q, tr = t.transform.rotation, t.transform.translation
    x, y, z = p
    # v' = v + 2w (q x v) + 2 q x (q x v)
    cx, cy, cz = q.y * z - q.z * y, q.z * x - q.x * z, q.x * y - q.y * x
    ccx, ccy, ccz = q.y * cz - q.z * cy, q.z * cx - q.x * cz, q.x * cy - q.y * cx
    return (x + 2 * (q.w * cx + ccx) + tr.x, y + 2 * (q.w * cy + ccy) + tr.y, z + 2 * (q.w * cz + ccz) + tr.z)


def invert(t):
    """Inverse of a TransformStamped as a function point -> point."""
    q, tr = t.transform.rotation, t.transform.translation
    inv = type(t)()
    inv.transform.rotation.x, inv.transform.rotation.y, inv.transform.rotation.z = -q.x, -q.y, -q.z
    inv.transform.rotation.w = q.w
    return lambda p: transform_point(inv, (p[0] - tr.x, p[1] - tr.y, p[2] - tr.z))


def intrinsics(info):
    return (info.k[0], info.k[4], info.k[2], info.k[5])


class ObjectLocalization(Node):
    def __init__(self):
        super().__init__('object_localization')
        p = self.declare_parameter
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.min_depth = p('min_depth', 0.3).value
        self.max_depth = p('max_depth', 4.0).value
        self.view_depth = p('view_depth', 2.5).value      # objects closer than this must be seen when in view
        self.max_object_depth = p('max_object_depth', 0.5).value   # front-to-centre correction at most half this
        self.classes = {c for c in p('classes', ['']).value if c}       # none: whatever is detected ...
        self.ignored = set(p('ignored', ['person', 'cat', 'dog', 'bird']).value)     # ... but what walks around
        # on the robot's CPU a frame can take 1-2 s: an object driven past is in two or three of them
        self.objects = ObjectMap(merge_dist=p('merge_dist', 0.5).value, min_hits=p('min_hits', 3).value,
                                 max_misses=p('max_misses', 10).value,
                                 forget_unconfirmed=p('forget_unconfirmed', 30.0).value)
        self.photos_pub = self.create_publisher(CompressedImage, '/objects/photos', PHOTOS)
        self.frames, self.views = {}, {}        # image stamp -> the image; -> [(object, box, quality)] seen in it
        self.load(p('objects_file', '').value)
        self.had_map = False          # the map-lost clear is for a map that went away, not for the start
        self.target = TargetTrack(n=p('target_frames', 5).value, max_spread=p('target_spread', 0.2).value)
        self.target_class = self.target_color = ''
        self.target_seen = 0.0
        self.placed = True            # the robot knows where it is (always so without relocalize / sessions)

        self.color_k = self.depth_k = self.color_size = None
        self.depth_size = None
        self.depths = deque()         # (stamp, frame, depth in m) of the last DEPTH_KEPT s
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(CameraInfo, p('color_info_topic', '/camera/color/camera_info').value,
                                 self.on_color_info, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, p('depth_info_topic', '/camera/depth/camera_info').value,
                                 self.on_depth_info, qos_profile_sensor_data)
        self.create_subscription(Image, p('depth_topic', '/camera/depth/image_raw').value,
                                 self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, '/detections', self.on_detections, 10)
        self.masks = deque(maxlen=5)  # (stamp, label image) from a seg model: the objects' own pixels
        self.create_subscription(Image, '/detections/mask', self.on_mask, 5)
        self.create_subscription(CompressedImage, '/detections/frame', self.on_frame, 5)
        self.create_subscription(String, '/mission/target_class', self.on_target_class, 10)
        self.create_subscription(String, '/mission/target_color', self.on_target_color, 10)
        self.create_subscription(String, '/objects/tag', self.on_tag, 10)
        self.create_subscription(String, '/localization/status', self.on_localization, LATCHED)
        self.create_subscription(String, '/map/event', self.on_map_event, 10)
        self.objects_pub = self.create_publisher(Detection3DArray, '/objects', LATCHED)
        # not confirmed yet (seen fewer than min_hits times), score = sureness: for the page's slider only
        self.unsure_pub = self.create_publisher(Detection3DArray, '/objects/unsure', LATCHED)
        self.markers_pub = self.create_publisher(MarkerArray, '/objects/markers', LATCHED)
        self.pose_pub = self.create_publisher(PoseStamped, '/mission/target_pose', 10)
        self.dist_pub = self.create_publisher(Float32, '/target/distance', 10)
        self.create_service(Empty, '/objects/clear', self.on_clear)
        self.published_version = -1
        self.map_lost_since = None
        self.create_timer(0.5, self.tick)
        self.get_logger().info(f'mapping {sorted(self.classes) or "everything"} in {self.map_frame}')

    def load(self, path):
        if path and os.path.isfile(path):
            with open(path, encoding='utf-8') as f:
                saved = (yaml.safe_load(f) or {}).get('objects') or []
            self.objects.load(saved)
            for e, o in zip(saved, self.objects.objects[-len(saved):]):
                try:
                    with open(os.path.join(photo_folder(path), f'{e["photo"]}.jpg'), 'rb') as f:
                        self.set_photo(o, f.read(), 0.2)        # a good view of today replaces it
                except (KeyError, OSError):                     # saved without one
                    pass
            self.get_logger().info(f'{len(saved)} objects from {path}')

    def mapped(self, cls):
        return cls in self.classes if self.classes else cls not in self.ignored

    # --- inputs -----------------------------------------------------------------------------------
    def on_color_info(self, msg):
        self.color_k, self.color_size = intrinsics(msg), (msg.width, msg.height)

    def on_depth_info(self, msg):
        self.depth_k = intrinsics(msg)

    def on_depth(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        if self.depths:
            since = (stamp - self.depths[-1][0]).nanoseconds * 1e-9
            if 0 <= since < DEPTH_EVERY:
                return
            if since < 0:                   # the clock was set back (a simulation started again)
                self.depths.clear()
        while self.depths and (stamp - self.depths[0][0]).nanoseconds * 1e-9 > DEPTH_KEPT:
            self.depths.popleft()
        dtype = np.uint16 if msg.encoding in ('16UC1', 'mono16') else np.float32
        data = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // np.dtype(dtype).itemsize)
        self.depths.append((stamp, msg.header.frame_id,
                            depth_in_m(msg.encoding, data[:, :msg.width])))

    def on_target_class(self, msg):
        if msg.data.strip() != self.target_class:
            self.target_class = msg.data.strip()
            self.target.reset()

    def on_target_color(self, msg):
        if msg.data.strip() != self.target_color:
            self.target_color = msg.data.strip()
            self.target.reset()

    def on_tag(self, msg):
        try:
            t = json.loads(msg.data)
            o = self.objects.tag(str(t['class']), float(t['x']), float(t['y']), float(t.get('size') or 0.2),
                                 str(t.get('color') or ''))
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warn(f'/objects/tag ignored: {e!r}')
            return
        if not o.photo and self.frames:         # no box to cut out: the whole view, the robot looks at it
            image = self.decode(next(reversed(self.frames.values())))
            if image is not None:
                self.cut_out(o, image, (0, 0, image.shape[1], image.shape[0]), 0.05)
        self.get_logger().info(f'{o.id} tagged at ({o.x:.2f}, {o.y:.2f})')

    def on_localization(self, msg):
        placed = json.loads(msg.data).get('state') in ('localized', 'separate')
        if placed != self.placed:
            self.target.reset()
        self.placed = placed

    def on_map_event(self, msg):
        e = json.loads(msg.data)
        if e['event'] == 'joined':
            self.objects.move(e['transform'], lambda x: part_of(x) == e['part'])
            self.target.reset()
        elif e['event'] == 'dropped':
            self.objects.drop(lambda x: part_of(x) == e['part'])
        elif e['event'] == 'opened':
            self.objects.clear()
            self.target.reset()
            self.had_map = False            # slam_toolbox starts again: no reason to clear what is loaded
            if e['map']:
                self.load(e['map'] + '.objects.yaml')

    def on_clear(self, request, response):
        self.objects.clear()
        self.get_logger().info('object map cleared')
        return response

    # --- pictures of the objects ------------------------------------------------------------------
    def on_frame(self, msg):
        self.frames[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = msg
        self.take_photos()

    def take_photos(self):
        """Cut the objects out of the images that are there by now: an image and what was detected in it
        come as two messages, in either order."""
        for key in [k for k in self.views if k in self.frames]:
            views, image = self.views.pop(key), self.decode(self.frames[key])
            for o, box, quality in views if image is not None else ():
                self.cut_out(o, image, box, quality)
        for waiting in (self.frames, self.views):
            while len(waiting) > 5:
                waiting.pop(next(iter(waiting)))        # the oldest

    @staticmethod
    def decode(msg):
        return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)

    def cut_out(self, o, image, box, quality):
        x1, y1, x2, y2 = photo_box(box, (image.shape[1], image.shape[0]))
        if x2 <= x1 or y2 <= y1:
            return
        photo = image[y1:y2, x1:x2]
        scale = PHOTO_SIZE / max(photo.shape[:2])
        if scale < 1:
            photo = cv2.resize(photo, (max(1, round(scale * photo.shape[1])), max(1, round(scale * photo.shape[0]))),
                               interpolation=cv2.INTER_AREA)
        ok, jpeg = cv2.imencode('.jpg', photo, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            self.set_photo(o, jpeg.tobytes(), quality)

    def set_photo(self, o, jpeg, quality):
        o.photo, o.photo_quality, o.photo_key = jpeg, quality, hashlib.md5(jpeg).hexdigest()
        msg = CompressedImage(format='jpeg', data=jpeg)
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), o.photo_key
        self.photos_pub.publish(msg)
        self.objects.version += 1

    # --- per detection message --------------------------------------------------------------------
    def on_mask(self, msg):
        labels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
        self.masks.append(((msg.header.stamp.sec, msg.header.stamp.nanosec), labels))

    def mask_of(self, stamp):
        """The label image of exactly these detections, or None (no seg model, or it came late)."""
        key = (stamp.sec, stamp.nanosec)
        return next((m for s, m in reversed(self.masks) if s == key), None)

    def nearest_depth(self, stamp):
        best = min(self.depths, key=lambda d: abs((d[0] - stamp).nanoseconds), default=None)
        if best is None or abs((best[0] - stamp).nanoseconds) > 0.25e9:
            return None
        return best

    def lookup(self, target, source, stamp):
        for when in (stamp, Time()):           # at the image's time, else the latest
            try:
                return self.tf.lookup_transform(target, source, when, timeout=Duration(seconds=0.05))
            except TransformException:
                continue
        return None

    def on_detections(self, msg):
        if self.color_k is None or not self.placed:
            return
        stamp = Time.from_msg(msg.header.stamp)
        got = self.nearest_depth(stamp)
        if got is None:
            return
        d_stamp, d_frame, depth = got
        depth_k = self.depth_k or self.color_k
        to_map = self.lookup(self.map_frame, d_frame, d_stamp)
        to_base = self.lookup(self.base_frame, d_frame, d_stamp)
        now = time.monotonic()
        seen = []                              # (cls, map point) of this frame
        views = []                             # (object, box, quality): better pictures than there were
        labels = self.mask_of(msg.header.stamp)
        for i, det in enumerate(msg.detections):
            best = max(det.results, key=lambda r: r.hypothesis.score, default=None)
            cls = best.hypothesis.class_id if best else det.id
            score = best.hypothesis.score if best else 0.0
            if not self.mapped(cls) and cls != self.target_class:
                continue
            color = colors.of_detection(det)
            wanted = cls == self.target_class and (not self.target_color or colors.same(color, self.target_color))
            c = det.bbox.center.position
            box = (c.x - det.bbox.size_x / 2, c.y - det.bbox.size_y / 2,
                   c.x + det.bbox.size_x / 2, c.y + det.bbox.size_y / 2)
            dbox = box_to_depth(box, self.color_k, depth_k)
            got = None if labels is None or i > 253 else mask_depth(
                depth, labels, i + 1, self.color_k, depth_k, self.color_size[0], self.min_depth, self.max_depth)
            if got is not None:                # the object's own pixels, and how wide it really is
                z, u, v, size = got
            else:                              # no outline: the inner half of the box
                z = box_depth(depth, dbox, self.min_depth, self.max_depth)
                if z is None:
                    continue
                u, v = (dbox[0] + dbox[2]) / 2, (dbox[1] + dbox[3]) / 2
                size = det.bbox.size_x / self.color_k[0] * z
            p_cam = to_centre(back_project(u, v, z, depth_k), min(size, self.max_object_depth))
            if wanted and to_base is not None:
                bx, by, _ = transform_point(to_base, p_cam)
                self.dist_pub.publish(Float32(data=float(math.hypot(bx, by))))
                self.target_seen = now
            if to_map is None:
                continue
            p_map = transform_point(to_map, p_cam)
            if not -0.2 <= p_map[2] <= 2.0:   # under the floor or in the ceiling: a bad depth
                continue
            seen.append((cls, p_map))
            if self.mapped(cls):
                o = self.objects.add(cls, p_map[0], p_map[1], p_map[2], size, score, now, color)
                quality = view_quality(box, self.color_size, score)
                if quality > 1.2 * o.photo_quality:
                    views.append((o, box, quality))
            if wanted:
                self.publish_target(self.target.add(p_map[0], p_map[1], now), to_map, msg.header.stamp)
        if views:
            self.views[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = views
            self.take_photos()
        if to_map is not None:
            self.check_missing(to_map, depth, depth_k, seen)

    def check_missing(self, to_map, depth, depth_k, seen):
        """Count a miss for each mapped object the camera clearly looks at now but did not detect."""
        to_cam = invert(to_map)
        h, w = depth.shape
        for o in list(self.objects.objects):
            if any(cls == o.cls and math.hypot(p[0] - o.x, p[1] - o.y) <= max(self.objects.merge_dist, o.size)
                   for cls, p in seen):
                continue
            x, y, z = to_cam((o.x, o.y, o.z))
            if not self.min_depth + 0.2 < z < self.view_depth:
                continue
            u, v = depth_k[0] * x / z + depth_k[2], depth_k[1] * y / z + depth_k[3]
            if not (0.1 * w < u < 0.9 * w and 0.1 * h < v < 0.9 * h):
                continue
            r0, c0 = int(v) - 3, int(u) - 3
            patch = depth[max(0, r0):r0 + 7, max(0, c0):c0 + 7]
            valid = patch[np.isfinite(patch) & (patch > 0)]
            if len(valid) == 0 or float(np.median(valid)) < z - 0.4:
                continue                       # hidden behind something closer: not a miss
            self.objects.missed(o)

    def publish_target(self, xy, to_map, stamp):
        if xy is None:
            return
        rx, ry = to_map.transform.translation.x, to_map.transform.translation.y
        yaw = math.atan2(xy[1] - ry, xy[0] - rx)
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = stamp, self.map_frame
        msg.pose.position.x, msg.pose.position.y = xy
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pose_pub.publish(msg)

    # --- every 0.5 s ------------------------------------------------------------------------------
    def tick(self):
        now = time.monotonic()
        if self.target_class and self.target_seen and now - self.target_seen > 1.0:
            self.dist_pub.publish(Float32(data=float('nan')))
            self.target_seen = 0.0
        if self.tf.can_transform(self.map_frame, self.base_frame, Time()):
            try:
                t = self.tf.lookup_transform(self.map_frame, self.base_frame, Time())
                fresh = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds < 5e9
            except TransformException:
                fresh = False
        else:
            fresh = False
        if fresh:
            self.map_lost_since = None
            self.had_map = True
        elif self.objects.objects and self.had_map:
            self.map_lost_since = self.map_lost_since or now
            if now - self.map_lost_since > 5.0:
                self.objects.clear()
                self.get_logger().info(f'no {self.map_frame} for 5 s: object map cleared for the next map')
        self.objects.prune(now)
        if self.objects.version != self.published_version:
            self.published_version = self.objects.version
            self.publish_objects()
        self.publish_unsure()

    def publish_unsure(self):
        arr = Detection3DArray()
        arr.header.stamp, arr.header.frame_id = self.get_clock().now().to_msg(), self.map_frame
        for o, sure in self.objects.unsure():
            d = Detection3D(header=arr.header, id=o.id)
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id, h.hypothesis.score = o.cls, float(sure)
            h.pose.pose.position.x, h.pose.pose.position.y, h.pose.pose.position.z = o.x, o.y, o.z
            d.results.append(h)
            if o.color:
                c = ObjectHypothesisWithPose()
                c.hypothesis.class_id = colors.PREFIX + o.color
                d.results.append(c)
            d.bbox.center.position = h.pose.pose.position
            d.bbox.size.x = d.bbox.size.y = d.bbox.size.z = float(o.size)
            arr.detections.append(d)
        self.unsure_pub.publish(arr)

    def publish_objects(self):
        stamp = self.get_clock().now().to_msg()
        arr = Detection3DArray()
        arr.header.stamp, arr.header.frame_id = stamp, self.map_frame
        markers = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for i, o in enumerate(self.objects.confirmed()):
            d = Detection3D()
            d.header = arr.header
            d.id = o.id
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id, h.hypothesis.score = o.cls, float(o.score)
            h.pose.pose.position.x, h.pose.pose.position.y, h.pose.pose.position.z = o.x, o.y, o.z
            h.pose.pose.orientation.w = 1.0
            d.results.append(h)
            if o.color:
                c = ObjectHypothesisWithPose()
                c.hypothesis.class_id = colors.PREFIX + o.color
                d.results.append(c)
            if o.pinned:
                d.results.append(ObjectHypothesisWithPose())
                d.results[-1].hypothesis.class_id = 'pinned'
            if o.photo_key:
                d.results.append(ObjectHypothesisWithPose())
                d.results[-1].hypothesis.class_id = PHOTO + o.photo_key
            d.bbox.center.position = h.pose.pose.position
            d.bbox.center.orientation.w = 1.0
            d.bbox.size.x = d.bbox.size.y = d.bbox.size.z = float(o.size)
            arr.detections.append(d)
            r, g, b = COLORS.get(o.cls, (0.8, 0.8, 0.8))
            for kind, mid in ((Marker.CYLINDER, 2 * i), (Marker.TEXT_VIEW_FACING, 2 * i + 1)):
                m = Marker(type=kind, id=mid, ns='objects', action=Marker.ADD)
                m.header = arr.header
                m.pose.position.x, m.pose.position.y = o.x, o.y
                m.pose.position.z = 0.1 if kind == Marker.CYLINDER else 0.45
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = max(0.1, o.size) if kind == Marker.CYLINDER else 0.15
                m.scale.z = 0.2 if kind == Marker.CYLINDER else 0.15
                m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.8
                if kind == Marker.TEXT_VIEW_FACING:
                    m.text = f'{o.color} {o.id}'.strip()
                markers.markers.append(m)
        self.objects_pub.publish(arr)
        self.markers_pub.publish(markers)


def main():
    rclpy.init()
    node = ObjectLocalization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
