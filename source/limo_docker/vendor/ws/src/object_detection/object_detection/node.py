"""YOLO26 on the colour camera: /detections (vision_msgs/Detection2DArray) and /detections/image.

Detects everything the model knows (COCO: 80 classes; parameter `classes` narrows it down), each with
its colour (color.py). The class on /mission/target_class is
looked for more sensitively (target_conf instead of conf) until the mission ends (/mission/state
back to IDLE): a find searches harder for exactly the object asked for, without more false
detections of everything else. Each detection keeps the
image's stamp and frame, so object_localization can look up the camera pose at that moment; the image
itself goes out on /detections/frame (CompressedImage), for the pictures of the objects. Only the
newest image is processed: when inference is slower than the camera, old frames are skipped, not queued.
With a segmentation model it also publishes /detections/mask (mono8, a quarter of the camera's size, same
stamp): pixel value i + 1 where detection i is, 0 elsewhere.
"""
import json
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from object_detection import color, yolo


def to_bgr(msg, reduce=1):
    """sensor_msgs Image or CompressedImage -> BGR uint8 array (h, w, 3). reduce 2 (4, 8): a JPEG is decoded at
    half (a quarter, an eighth) the size, which is much quicker than decoding it whole and shrinking it."""
    import cv2
    if isinstance(msg, CompressedImage):
        flag = {2: cv2.IMREAD_REDUCED_COLOR_2, 4: cv2.IMREAD_REDUCED_COLOR_4,
                8: cv2.IMREAD_REDUCED_COLOR_8}.get(reduce, cv2.IMREAD_COLOR)
        return cv2.imdecode(np.frombuffer(msg.data, np.uint8), flag)
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(msg.encoding)
    if channels is None:
        raise ValueError(f'image encoding {msg.encoding} not supported')
    img = img[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    if msg.encoding == 'mono8':
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if msg.encoding.startswith('rgb'):
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR if channels == 4 else cv2.COLOR_RGB2BGR)
    return img[:, :, :3].copy()


def model_file(path):
    """A bare file name is looked for in $LIMO_MODELS (the robot image: /opt/limo/models). auto: $YOLO_MODEL
    (.env; a name such as yolo26n-seg, or a path to an .onnx file)."""
    if path in ('', 'auto'):
        path = os.environ.get('YOLO_MODEL') or 'yolo26n-seg'
        if not os.path.splitext(path)[1]:
            path += '.onnx'
    if os.path.isabs(path) or os.path.exists(path):
        return path
    return os.path.join(os.environ.get('LIMO_MODELS', '/opt/limo/models'), path)


def keep(boxes, classes, conf, target='', target_conf=None, focus=(), focus_conf=None):
    """The boxes worth publishing: the classes (empty: all) from conf up, the target class from target_conf,
    the focus classes (what the tests are about) from focus_conf."""
    out = []
    for b in boxes:
        limits = [conf] if not classes or b.cls in classes else []
        if target and b.cls == target:
            limits.append(conf if target_conf is None else target_conf)
        if b.cls in focus:
            limits.append(conf if focus_conf is None else focus_conf)
        if limits and b.score >= min(limits):
            out.append(b)
    return out


class ObjectDetection(Node):
    def __init__(self):
        super().__init__('object_detection')
        p = self.declare_parameter
        self.model_path = model_file(p('model_path', 'auto').value)
        self.conf = p('conf', 0.3).value                 # fewer wrong names on the map; the target still from 0.15
        self.target_conf = p('target_conf', 0.15).value   # the class a mission looks for
        # what the tests are about: looked for more sensitively all the time. COCO has no curling iron:
        # "hair drier" is what YOLO calls one (a find for "curling iron" asks the VLA)
        self.focus = {c for c in p('focus', ['bottle', 'mouse', 'hair drier']).value if c}
        self.focus_conf = p('focus_conf', 0.15).value
        imgsz = p('imgsz', 416).value
        # camera JPEGs decoded at half size (640 x 480 -> 320 x 240): the model sees 416 x 416 anyway. The boxes
        # are published in the camera's own pixels, for object_localization and the depth image
        self.reduce = p('reduce', 2).value
        self.classes = {c for c in p('classes', ['']).value if c}      # none: every class of the model
        self.max_rate = p('max_rate', 10.0).value
        threads = p('threads', 2).value
        image_topic = p('image_topic', '/camera/color/image_raw/compressed').value

        if not os.path.exists(self.model_path):
            raise SystemExit(f'model {self.model_path} not found: export it with '
                             '"yolo export model=yolo26n-seg.pt format=onnx imgsz=640" (README)')
        self.model = yolo.load(self.model_path, imgsz, threads)
        self.target = ''
        self.names_pub = self.create_publisher(String, '/detections/classes', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.names_pub.publish(String(data=json.dumps(sorted(self.classes or set(self.model.names)))))
        self.pub = self.create_publisher(Detection2DArray, '/detections', 10)
        self.image_pub = self.create_publisher(Image, '/detections/image', 1)
        self.frame_pub = self.create_publisher(CompressedImage, '/detections/frame', 5)
        self.mask_pub = self.create_publisher(Image, '/detections/mask', 5)
        self.create_subscription(String, '/mission/target_class', self.on_target, 10)
        self.mission_state = None
        self.create_subscription(String, '/mission/state', self.on_mission_state, 10)
        msg_type = CompressedImage if image_topic.endswith('/compressed') else Image
        self.create_subscription(msg_type, image_topic, self.on_image, qos_profile_sensor_data)

        self.latest = None
        self.wake = threading.Event()
        self.frames, self.busy, self.started = 0, 0.0, time.monotonic()
        threading.Thread(target=self.work, daemon=True).start()
        self.create_timer(30.0, self.report)
        self.get_logger().info(f'{self.model_path} (imgsz {self.model.imgsz}), conf {self.conf}, '
                               f'classes {sorted(self.classes) or "all"}, images from {image_topic}')

    def on_target(self, msg):
        target = msg.data.strip()
        if target != self.target:
            self.get_logger().info(f'looking for {target!r} more sensitively (conf {self.target_conf})'
                                   if target else 'no target class any more')
        self.target = target

    def on_mission_state(self, msg):
        """The mission is over (back to IDLE): its target is no longer looked for more sensitively."""
        if msg.data == 'IDLE' and self.mission_state not in (None, 'IDLE') and self.target:
            self.on_target(String(data=''))
        self.mission_state = msg.data

    def on_image(self, msg):
        self.latest = msg
        self.wake.set()

    def work(self):
        next_at = 0.0
        while rclpy.ok():
            if not self.wake.wait(1.0):
                continue
            self.wake.clear()
            wait = next_at - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            msg, self.latest = self.latest, None
            if msg is None:
                continue
            next_at = time.monotonic() + 1.0 / self.max_rate
            t0 = time.monotonic()
            try:
                self.detect(msg)
            except Exception as e:  # a bad frame must not stop detection
                self.get_logger().warn(f'frame skipped: {e}', throttle_duration_sec=5.0)
            self.busy += time.monotonic() - t0
            self.frames += 1

    def detect(self, msg):
        bgr = to_bgr(msg, self.reduce)
        if bgr is None:
            return
        s = self.reduce if isinstance(msg, CompressedImage) and self.reduce in (2, 4, 8) else 1
        boxes = keep(self.model(bgr, min(self.conf, self.target_conf, self.focus_conf)), self.classes,
                     self.conf, self.target, self.target_conf, self.focus, self.focus_conf)
        h_img, w_img = bgr.shape[:2]
        labels = self.model.labels(boxes, max(1, round(w_img * s / 4)), max(1, round(h_img * s / 4)))
        if labels is not None:      # before the detections, so object_localization has it when they come
            self.mask_pub.publish(Image(header=msg.header, height=labels.shape[0], width=labels.shape[1],
                                        encoding='mono8', step=labels.shape[1], data=labels.tobytes()))
        out = Detection2DArray(header=msg.header)
        for i, b in enumerate(boxes):
            d = Detection2D(header=msg.header, id=b.cls)
            d.bbox.center.position.x = s * (b.x1 + b.x2) / 2         # in the camera's pixels again
            d.bbox.center.position.y = s * (b.y1 + b.y2) / 2
            d.bbox.size_x, d.bbox.size_y = s * (b.x2 - b.x1), s * (b.y2 - b.y1)
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id, h.hypothesis.score = b.cls, b.score
            d.results.append(h)
            hue = (color.name_of_mask(bgr, labels, i + 1) if labels is not None and i < 254 else '') or \
                color.name_of(bgr, (b.x1, b.y1, b.x2, b.y2))
            if hue:
                c = ObjectHypothesisWithPose()
                c.hypothesis.class_id = color.PREFIX + hue
                d.results.append(c)
            out.detections.append(d)
        self.pub.publish(out)
        if self.frame_pub.get_subscription_count():
            self.frame_pub.publish(msg if isinstance(msg, CompressedImage) else self.compressed(bgr, msg.header))
        if self.image_pub.get_subscription_count():
            self.image_pub.publish(self.annotated(bgr, boxes, msg.header))

    @staticmethod
    def compressed(bgr, header):
        import cv2
        return CompressedImage(header=header, format='jpeg', data=cv2.imencode('.jpg', bgr)[1].tobytes())

    def annotated(self, bgr, boxes, header):
        import cv2
        img = bgr.copy()
        for b in boxes:
            p1, p2 = (int(b.x1), int(b.y1)), (int(b.x2), int(b.y2))
            cv2.rectangle(img, p1, p2, (0, 200, 255), 2)
            cv2.putText(img, f'{b.cls} {b.score:.2f}', (p1[0], max(12, p1[1] - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
        out = Image(header=header, height=img.shape[0], width=img.shape[1], encoding='bgr8',
                    step=img.shape[1] * 3)
        out.data = img.tobytes()
        return out

    def report(self):
        dt = time.monotonic() - self.started
        if self.frames:
            self.get_logger().info(f'{self.frames / dt:.1f} Hz, {1000 * self.busy / self.frames:.0f} ms per frame')
        else:
            self.get_logger().warn('no camera images yet')
        self.frames, self.busy, self.started = 0, 0.0, time.monotonic()


def main():
    rclpy.init()
    node = ObjectDetection()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
