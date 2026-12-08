"""What the simulation knows that the robot does not: the true robot pose and where the objects are.

The stand-in nodes use this to decide what the robot's camera could see, so they behave like
perception that works most of the time, without running the real models.
"""
import math
from dataclasses import dataclass

import yaml
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

CAMERA_X = 0.17  # camera position ahead of base_link (m), as in limo.urdf.xacro
LASER_X = 0.103  # LiDAR position ahead of base_link (m)


@dataclass
class SimObject:
    name: str
    cls: str
    x: float
    y: float
    radius: float


def load_objects(path: str) -> list:
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return [SimObject(o['name'], o['class'], float(o['x']), float(o['y']), float(o.get('radius', 0.1)))
            for o in data['objects']]


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WorldView:
    """True robot pose and the latest scan.

    The pose comes from /sim/ground_truth (sim started with odom:=limo or wheels) or else from /odom,
    which is the true pose when the sim runs with odom:=exact.
    """

    def __init__(self, node):
        self.pose = None  # (x, y, yaw) in the Gazebo world
        self.scan = None
        self._ground_truth = False
        node.create_subscription(Odometry, '/sim/ground_truth', self._on_ground_truth, 10)
        node.create_subscription(Odometry, '/odom', self._on_odom, 10)
        node.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)

    def _on_ground_truth(self, msg):
        self._ground_truth = True
        self._set(msg)

    def _on_odom(self, msg):
        if not self._ground_truth:
            self._set(msg)

    def _set(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _on_scan(self, msg):
        self.scan = msg

    def to_robot(self, x: float, y: float):
        """World point -> (forward, left) in base_link."""
        rx, ry, ryaw = self.pose
        dx, dy = x - rx, y - ry
        c, s = math.cos(ryaw), math.sin(ryaw)
        return c * dx + s * dy, -s * dx + c * dy

    def line_of_sight(self, obj: SimObject) -> bool:
        """True if the LiDAR sees nothing between the robot and the object (walls, furniture)."""
        if self.scan is None:
            return False
        fx, fy = self.to_robot(obj.x, obj.y)
        bearing = math.atan2(fy, fx - LASER_X)
        dist = math.hypot(fx - LASER_X, fy)
        s = self.scan
        i = round((bearing - s.angle_min) / s.angle_increment)
        if i < 0 or i >= len(s.ranges):
            return False
        # 0.0 (or anything below range_min) means no return, like on the real LIMO: nothing in the way
        nearby = [r if r >= s.range_min else math.inf for r in s.ranges[max(0, i - 1):i + 2]
                  if not math.isnan(r)]
        if not nearby:
            return False
        r = max(nearby)
        return math.isinf(r) or r >= dist - obj.radius - 0.3

    def camera_view(self, obj: SimObject, hfov: float, max_range: float):
        """(bearing, distance) from the camera if the object is in its field of view, else None."""
        if self.pose is None:
            return None
        fx, fy = self.to_robot(obj.x, obj.y)
        bearing = math.atan2(fy, fx - CAMERA_X)
        dist = math.hypot(fx - CAMERA_X, fy)
        if abs(bearing) > hfov / 2 or not 0.3 <= dist <= max_range:
            return None
        if not self.line_of_sight(obj):
            return None
        return bearing, dist
