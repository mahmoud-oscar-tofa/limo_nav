"""Stand-in for object detection (O3) and object localization (O4) in the simulation.

Publishes /detections like YOLO26 would, for objects from the objects file that are in the camera's
field of view and not hidden behind walls. Detections are imperfect on purpose: a confidence around
the threshold and missed frames, so the "target confirmed" rule is really exercised.
While a target class is set on /mission/target_class and the target is in view, publishes its
position on /mission/target_pose in the map frame, with some noise, like O4 would.
"""
import math
import random

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from limo_sim_tools.world import WorldView, load_objects

CAMERA_HEIGHT = 0.19


class FakePerception(Node):
    def __init__(self):
        super().__init__('fake_perception')
        self.declare_parameter('objects_file', '')
        self.declare_parameter('rate', 5.0)
        self.declare_parameter('max_range', 4.0)
        self.declare_parameter('hfov', 1.24)
        self.declare_parameter('confidence', 0.75)
        self.declare_parameter('confidence_noise', 0.1)
        self.declare_parameter('miss_rate', 0.15)
        self.declare_parameter('position_noise', 0.05)
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('map_frame', 'map')
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.objects = load_objects(p('objects_file'))
        self.hfov, self.max_range = p('hfov'), p('max_range')
        self.width, self.height = p('image_width'), p('image_height')
        self.fx = (self.width / 2) / math.tan(self.hfov / 2)

        self.world = WorldView(self)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.target_class = ''
        self.create_subscription(String, '/mission/target_class', self._on_target, 10)
        self.det_pub = self.create_publisher(Detection2DArray, '/detections', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/mission/target_pose', 10)
        self.create_timer(1.0 / p('rate'), self._tick)
        self.get_logger().info(f'{len(self.objects)} objects loaded')

    def _on_target(self, msg):
        self.target_class = msg.data.strip()

    def _tick(self):
        if self.world.pose is None:
            return
        out = Detection2DArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'camera_color_optical_frame'
        target_seen = None
        for obj in self.objects:
            view = self.world.camera_view(obj, self.hfov, self.max_range)
            if view is None:
                continue
            if obj.cls == self.target_class and (target_seen is None or view[1] < target_seen[1][1]):
                target_seen = (obj, view)
            if random.random() < self.get_parameter('miss_rate').value:
                continue
            out.detections.append(self._detection(obj, *view, out.header))
        self.det_pub.publish(out)
        if target_seen is not None:
            self._publish_target_pose(target_seen[0])

    def _detection(self, obj, bearing, dist, header):
        d = Detection2D()
        d.header = header
        d.id = obj.name
        d.bbox.center.position.x = self.width / 2 - self.fx * math.tan(bearing)
        d.bbox.center.position.y = self.height / 2 + self.fx * (CAMERA_HEIGHT - 0.2) / dist
        d.bbox.size_x = d.bbox.size_y = max(8.0, self.fx * 2 * obj.radius / dist)
        h = ObjectHypothesisWithPose()
        h.hypothesis.class_id = obj.cls
        conf = self.get_parameter('confidence').value + random.gauss(0, self.get_parameter('confidence_noise').value)
        h.hypothesis.score = min(1.0, max(0.0, conf))
        d.results.append(h)
        return d

    def _publish_target_pose(self, obj):
        # world -> base_link from the true pose, then base_link -> map from the robot's own TF,
        # so the pose is in the map the robot built, wherever that map's origin is
        fx, fy = self.world.to_robot(obj.x, obj.y)
        noise = self.get_parameter('position_noise').value
        fx, fy = fx + random.gauss(0, noise), fy + random.gauss(0, noise)
        map_frame = self.get_parameter('map_frame').value
        try:
            t = self.tf.lookup_transform(map_frame, 'base_link', Time(), Duration(seconds=0.1))
        except TransformException:
            return
        tr, q = t.transform.translation, t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = map_frame
        msg.pose.position.x = tr.x + math.cos(yaw) * fx - math.sin(yaw) * fy
        msg.pose.position.y = tr.y + math.sin(yaw) * fx + math.cos(yaw) * fy
        msg.pose.orientation.w = 1.0
        self.pose_pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(FakePerception())


if __name__ == '__main__':
    main()
