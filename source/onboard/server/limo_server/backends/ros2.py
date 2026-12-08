"""The real LIMO through ROS 2 (rclpy). Runs on the robot with ROS 2 sourced.

Topic names default to the draft interface in docs/project.md; override them with
``--topic key=/name`` once T2 has confirmed the real ones. With the safety layer (limo_safety)
running, drive through twist_mux: ``--topic cmd_vel=/nav/teleop_cmd_vel``.

E-stop: true on ``estop`` (a twist_mux lock of its own, see limo_safety), zero on ``base`` at 20 Hz,
cancel every Nav2 motion goal and the mission (``/mission/cancel``).
"""
import base64
import math
import threading
import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import Bool, Empty

from ..registry import Unavailable
from .base import Backend

DEFAULT_TOPICS = {
    "cmd_vel": "/cmd_vel",
    "base": "/cmd_vel",                   # what the base listens to; zero goes here during the e-stop
    "estop": "/safety/remote_estop",
    "odom": "/odom",
    "scan": "/scan",
    "image": "/camera/color/image_raw/compressed",
}
MAX_AGE = 1.0  # s; older sensor data counts as unavailable
# Nav2 actions that move the robot: the e-stop cancels their goals
MOTION_ACTIONS = ("navigate_to_pose", "navigate_through_poses", "follow_path", "spin", "drive_on_heading",
                  "backup", "assisted_teleop", "wait")


class Ros2Backend(Backend):
    name = "ros2"

    def __init__(self, topics: dict = None):
        unknown = set(topics or {}) - set(DEFAULT_TOPICS)
        if unknown:
            raise ValueError(f"unknown topic key(s) {', '.join(sorted(unknown))}; use {', '.join(DEFAULT_TOPICS)}")
        self.topic = {**DEFAULT_TOPICS, **(topics or {})}
        if not rclpy.ok():
            rclpy.init()
        self._node = Node("limo_server")
        self._cmd = self._node.create_publisher(Twist, self.topic["cmd_vel"], 10)
        self._base = (self._cmd if self.topic["base"] == self.topic["cmd_vel"]
                      else self._node.create_publisher(Twist, self.topic["base"], 10))
        # transient local: a twist_mux that starts later still gets the current state
        self._estop_pub = self._node.create_publisher(
            Bool, self.topic["estop"], QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._estop = False
        self._mission_cancel = self._node.create_publisher(Empty, "/mission/cancel", 10)
        self._cancel = [self._node.create_client(CancelGoal, f"/{a}/_action/cancel_goal") for a in MOTION_ACTIONS]
        # the only publisher on this topic: its state every second, for nodes that (re)start later
        self._node.create_timer(1.0, lambda: self._estop_pub.publish(Bool(data=self._estop)))
        self._last = {}
        for key, msg_type in (("odom", Odometry), ("scan", LaserScan), ("image", CompressedImage)):
            self._node.create_subscription(msg_type, self.topic[key], self._keeper(key), qos_profile_sensor_data)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def _keeper(self, key: str):
        def keep(msg):
            self._last[key] = (time.monotonic(), msg)
        return keep

    def _latest(self, key: str):
        got = self._last.get(key)
        if got is None:
            raise Unavailable(f"no message on {self.topic[key]} yet")
        age = time.monotonic() - got[0]
        if age > MAX_AGE:
            raise Unavailable(f"last message on {self.topic[key]} is {age:.1f} s old")
        return got[1]

    @property
    def connected(self) -> bool:
        got = self._last.get("odom")
        return got is not None and time.monotonic() - got[0] < MAX_AGE

    def set_velocity(self, linear: float, angular: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self._cmd.publish(msg)

    def hold_zero(self) -> None:
        self._base.publish(Twist())

    def set_estop(self, on: bool) -> None:
        self._estop = on
        self._estop_pub.publish(Bool(data=on))
        if not on:
            return
        self._mission_cancel.publish(Empty())
        for client in self._cancel:
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())  # empty goal id and stamp = cancel every goal

    def odom(self) -> dict:
        m = self._latest("odom")
        q = m.pose.pose.orientation
        return {"x": m.pose.pose.position.x, "y": m.pose.pose.position.y,
                "yaw": math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                "linear": m.twist.twist.linear.x, "angular": m.twist.twist.angular.z,
                "stamp": _stamp(m.header), "frame_id": m.header.frame_id}

    def scan(self) -> dict:
        m = self._latest("scan")
        # The real LIMO's LiDAR driver sends 0.0 for a beam without a return: make it inf like
        # every other "no return", so it is never read as an obstacle at 0 m
        ranges = [r if r >= m.range_min else math.inf for r in m.ranges]
        return {"angle_min": m.angle_min, "angle_increment": m.angle_increment, "range_min": m.range_min,
                "range_max": m.range_max, "ranges": ranges, "stamp": _stamp(m.header),
                "frame_id": m.header.frame_id}

    def image(self) -> tuple:
        m = self._latest("image")
        return ("png" if "png" in m.format else "jpeg"), bytes(m.data)

    def topics(self) -> list:
        return [{"name": n, "types": list(t)} for n, t in sorted(self._node.get_topic_names_and_types())]

    def echo(self, topic: str, timeout: float) -> dict:
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.utilities import get_message

        types = dict(self._node.get_topic_names_and_types()).get(topic)
        if not types:
            raise Unavailable(f"topic {topic} does not exist")
        got, ready = [], threading.Event()

        def first(msg):
            if not ready.is_set():
                got.append(msg)
                ready.set()

        sub = self._node.create_subscription(get_message(types[0]), topic, first, qos_profile_sensor_data)
        try:
            if not ready.wait(timeout):
                raise Unavailable(f"no message on {topic} within {timeout} s")
        finally:
            self._node.destroy_subscription(sub)
        return _plain(message_to_ordereddict(got[0], truncate_length=64))

    def close(self) -> None:
        self.set_velocity(0.0, 0.0)
        self._executor.shutdown()
        self._node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _stamp(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _plain(value):
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, (bytes, bytearray)):
        return base64.b64encode(value).decode()
    if hasattr(value, "tolist"):
        return value.tolist()
    return value
