"""How far behind is the user? (O5): YOLO26 person boxes + depth -> /user/distance.

The LIMO's LiDAR sees -110 deg .. +110 deg, not behind the robot (T2), so this is the turn-and-check
method: mission_control turns the robot round every few metres while guiding (turn_and_check), and
while the camera faces the user this node measures them.

- /detections (object_detection, class "person") with the depth image of the same moment
  (object_localization.core.box_depth: the nearest 10 cm band holding most of the box's pixels)
- the user: user_tracking.core.UserTrack (the person nearest to the last user position, else the
  largest box)
- /user/distance (std_msgs/Float32, m from the camera): every detection message, NaN after
  `timeout` s without the user (the issue's "NaN after 1 s")
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32
from vision_msgs.msg import Detection2DArray

from object_localization.core import box_depth, box_to_depth, depth_in_m
from user_tracking.core import Person, UserTrack, bearing_of


def intrinsics(info):
    return (info.k[0], info.k[4], info.k[2], info.k[5])


class UserTracking(Node):
    def __init__(self):
        super().__init__('user_tracking')
        p = self.declare_parameter
        self.timeout = p('timeout', 1.0).value
        self.min_depth, self.max_depth = p('min_depth', 0.3).value, p('max_depth', 5.0).value
        self.min_score = p('min_score', 0.5).value
        self.track = UserTrack(keep=p('keep', 1.0).value)
        self.color_k = self.depth_k = None
        self.depths = deque(maxlen=15)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_color_info, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/depth/camera_info', self.on_depth_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, '/detections', self.on_detections, 10)
        self.pub = self.create_publisher(Float32, '/user/distance', 10)
        self.create_timer(0.25, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_color_info(self, msg):
        self.color_k = intrinsics(msg)

    def on_depth_info(self, msg):
        self.depth_k = intrinsics(msg)

    def on_depth(self, msg):
        dtype = np.uint16 if msg.encoding in ('16UC1', 'mono16') else np.float32
        data = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // np.dtype(dtype).itemsize)
        self.depths.append((Time.from_msg(msg.header.stamp), depth_in_m(msg.encoding, data[:, :msg.width])))

    def on_detections(self, msg):
        if self.color_k is None or not self.depths:
            return
        stamp = Time.from_msg(msg.header.stamp)
        t_depth, depth = min(self.depths, key=lambda d: abs((d[0] - stamp).nanoseconds))
        if abs((t_depth - stamp).nanoseconds) > 0.25e9:
            return
        people = []
        for det in msg.detections:
            best = max(det.results, key=lambda r: r.hypothesis.score, default=None)
            if best is None or best.hypothesis.class_id != 'person' or best.hypothesis.score < self.min_score:
                continue
            c = det.bbox.center.position
            box = (c.x - det.bbox.size_x / 2, c.y - det.bbox.size_y / 2, c.x + det.bbox.size_x / 2, c.y + det.bbox.size_y / 2)
            z = box_depth(depth, box_to_depth(box, self.color_k, self.depth_k or self.color_k),
                          self.min_depth, self.max_depth)
            if z is None:
                continue
            b = bearing_of(c.x, self.color_k[0], self.color_k[2])
            people.append(Person(z / max(math.cos(b), 0.3), b, det.bbox.size_x * det.bbox.size_y))
        user = self.track.pick(self.now(), people)
        if user is not None:
            self.pub.publish(Float32(data=float(user.distance)))

    def tick(self):
        d = self.track.distance(self.now(), self.timeout)
        if math.isnan(d):
            self.pub.publish(Float32(data=float('nan')))


def main():
    rclpy.init()
    node = UserTracking()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
