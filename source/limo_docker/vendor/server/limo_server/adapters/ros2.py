"""The real LIMO through ROS 2 (rclpy). Runs on the robot with ROS 2 sourced.

Topic names default to the draft interface in docs/project.md; override them with
``--topic key=/name`` once T2 has confirmed the real ones. With the safety layer (limo_safety)
running, drive through twist_mux: ``--topic cmd_vel=/nav/teleop_cmd_vel``.

E-stop: true on ``estop`` (a twist_mux lock of its own, see limo_safety), zero on ``base`` at 20 Hz,
cancel every Nav2 motion goal and the mission (``/mission/cancel``).

Pause: true on ``pause`` (a twist_mux lock below teleop): Nav2, the VLA and recoveries are held, the
teleop input (``drive``) still works. Tests and the mission read it too and wait.

The map (``/map/clean``, the room without furniture, whenever it runs, else ``/map``), the robot pose
in it (TF map -> base_link) and ``/detections`` and ``/objects`` are kept for the clients' live view
while a stack provides them. Every new message is announced to the listeners (RobotAdapter.listen).
"""
import base64
import json
import math
import threading
import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import Bool, Empty, Float32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from ..registry import Unavailable
from .base import RobotAdapter

DEFAULT_TOPICS = {
    "cmd_vel": "/cmd_vel",
    "base": "/cmd_vel",                   # what the base listens to; zero goes here during the e-stop
    "estop": "/safety/remote_estop",
    "pause": "/safety/pause",
    "odom": "/odom",
    "scan": "/scan",
    "image": "/camera/color/image_raw/compressed",
}
MAX_AGE = 1.0  # s; older sensor data counts as unavailable
DETECTIONS_MAX_AGE = 2.0
# the first of them that runs. map: limo_nav2's map without furniture, else everything the LiDAR saw
MAP_TOPICS = {"map": ("/map/clean", "/map"), "obstacles": ("/map_live",)}
MOVED_SERVICES = ("/sessions/moved", "/relocalize/now")       # mapping; localization on a saved map
COLOR = "color:"                      # object_detection sends an object's colour as a hypothesis "color:red"
PHOTO, PHOTOS_KEPT = "photo:", 200    # object_localization names an object's picture on /objects/photos like this
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
# text topics kept for text(): key -> (topic, latched)
TEXT_IN = {
    "localization": ("/localization/status", True),    # limo_mapping relocalize, JSON
    "sessions": ("/map/sessions", True),               # limo_mapping sessions, JSON
    "vla_status": ("/vln/status", True),               # vln_client: IDLE, RUNNING or ERROR
    "vla_url": ("/vln/server_url_status", True),
    "vla_metrics": ("/vln/metrics", True),             # vln_client, JSON every 2 s: answers, latencies, the last ones
    "mission_state": ("/mission/state", True),
    "mission_result": ("/mission/result", True),       # JSON {"target", "result"[, "object"]}
    "home": ("/mission/home_pose", True),              # JSON {"x", "y", "yaw"} or null
    "objective": ("/mission/objective", True),         # JSON {"kind", "target", "color"}
    "path": ("/mission/path", True),                   # the answer to preview: {"key", "points", "length"} or {"key", "error"}
    "freeness": ("/depth/freeness", False),            # depth_obstacles, JSON {"bins"}: how free the way is, per image slice
}
# text topics send_text() publishes on
TEXT_OUT = {"goto": ("/mission/goto", False), "home": ("/mission/home", False),
            "preview": ("/mission/preview", False), "find": ("/mission/find", False),
            "target_class": ("/mission/target_class", False),
            "vla_url": ("/vln/server_url", True), "open_map": ("/map/open", False),
            "set_home": ("/mission/set_home", False), "explore_style": ("/explore/style", True)}
# Nav2 actions that move the robot: the e-stop cancels their goals
MOTION_ACTIONS = ("navigate_to_pose", "navigate_through_poses", "follow_path", "spin", "drive_on_heading",
                  "backup", "assisted_teleop", "wait")


class Ros2Adapter(RobotAdapter):
    name = "ros2"

    def __init__(self, topics: dict = None):
        super().__init__()
        self._images = 0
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
        self._pause_pub = self._node.create_publisher(Bool, self.topic["pause"], LATCHED)
        self._pause = False
        self._mission_cancel = self._node.create_publisher(Empty, "/mission/cancel", 10)
        self._cancel = [self._node.create_client(CancelGoal, f"/{a}/_action/cancel_goal") for a in MOTION_ACTIONS]
        # the only publisher on this topic: its state every second, for nodes that (re)start later
        self._node.create_timer(1.0, self._republish_locks)
        self._last = {}
        for key, msg_type in (("odom", Odometry), ("scan", LaserScan), ("image", CompressedImage)):
            self._node.create_subscription(msg_type, self.topic[key], self._keeper(key), qos_profile_sensor_data)
        self._photos = {}          # key -> JPEG
        self._node.create_subscription(CompressedImage, "/objects/photos", self._keep_photo, QoSProfile(
            depth=PHOTOS_KEPT, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self._maps = {}            # topic -> (receive order, OccupancyGrid)
        self._map_count = 0
        self._grid_cache = {}      # layer -> (version, dict)
        self._route = None
        self._node.create_subscription(Path, "/plan", self._keep_route, 1)      # Nav2's planner
        for topic in (t for topics in MAP_TOPICS.values() for t in topics):
            self._node.create_subscription(OccupancyGrid, topic, self._map_keeper(topic), LATCHED)
        try:
            from vision_msgs.msg import Detection2DArray, Detection3DArray
            self._node.create_subscription(Detection2DArray, "/detections", self._keeper("detections"), 10)
            self._node.create_subscription(Detection3DArray, "/objects", self._keeper("objects"), LATCHED)
            self._node.create_subscription(Detection3DArray, "/objects/unsure", self._keeper("unsure"), LATCHED)
        except ImportError:        # vision_msgs not installed: no detector can publish either
            pass
        for key, (topic, latched) in TEXT_IN.items():
            self._node.create_subscription(String, topic, self._keeper("text:" + key), LATCHED if latched else 10)
        self._text_out = {k: self._node.create_publisher(String, t, LATCHED if latched else 10)
                          for k, (t, latched) in TEXT_OUT.items()}
        self._padding_pub = self._node.create_publisher(Float32, "/nav/padding", LATCHED)
        self._min_gap_pub = self._node.create_publisher(Float32, "/nav/min_gap", LATCHED)
        self._moved = [self._node.create_client(Trigger, name) for name in MOVED_SERVICES]
        self._clear_marks = self._node.create_client(Trigger, "/live_map/clear_virtual")
        self._param_clients = {}   # (service type, node) -> client
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self._node)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def _keeper(self, key: str):
        kind = key.removeprefix("text:")

        def keep(msg):
            self._last[key] = (time.monotonic(), msg)
            if key == "image":
                self._images += 1
            self._emit(kind)
        return keep

    def image_version(self) -> int:
        return self._images

    def _map_keeper(self, topic: str):
        def keep(msg):
            self._map_count += 1
            self._maps[topic] = (self._map_count, msg)
            self._emit("map")
        return keep

    def _keep_photo(self, msg) -> None:
        self._photos.pop(msg.header.frame_id, None)
        self._photos[msg.header.frame_id] = bytes(msg.data)
        while len(self._photos) > PHOTOS_KEPT:
            self._photos.pop(next(iter(self._photos)))          # the oldest

    def photo(self, key: str) -> tuple:
        data = self._photos.get(key)
        if data is None:
            raise Unavailable("no such picture")
        return "jpeg", data

    def _keep_route(self, msg) -> None:
        poses = [*msg.poses[:-1:3], *msg.poses[-1:]]            # every 15 cm is enough to draw it
        self._route = {"received": time.monotonic(),
                       "points": [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)] for p in poses]}

    def route(self) -> dict:
        if self._route is None:
            raise Unavailable("no path planned yet")
        return self._route

    def _republish_locks(self) -> None:
        """Their state every second, for nodes that (re)start later: this is the only publisher."""
        self._estop_pub.publish(Bool(data=self._estop))
        self._pause_pub.publish(Bool(data=self._pause))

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

    def set_pause(self, on: bool) -> None:
        self._pause = on
        self._pause_pub.publish(Bool(data=on))

    def pose(self) -> dict:
        try:
            t = self._tf.lookup_transform("map", "base_link", Time())
        except TransformException as e:
            raise Unavailable(f"no map -> base_link: {e}") from None
        q, p = t.transform.rotation, t.transform.translation
        return {"x": p.x, "y": p.y, "yaw": math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                "frame_id": "map"}

    def laser_pose(self, frame: str, sensor_frame: str, stamp: float) -> dict:
        # at the scan's own time, so the scan lines up with the map even while the robot turns;
        # that transform comes a few ms after the scan: wait for it. The latest one (a little turned
        # against the scan) only when it does not come
        t = None
        for when, wait in ((Time(nanoseconds=int(stamp * 1e9)), 0.15), (Time(), 0.0)):
            try:
                t = self._tf.lookup_transform(frame, sensor_frame, when, timeout=Duration(seconds=wait))
                break
            except TransformException as e:
                err = e
        if t is None:
            raise Unavailable(f"no {frame} -> {sensor_frame}: {err}")
        q, p = t.transform.rotation, t.transform.translation
        return {"x": p.x, "y": p.y, "yaw": math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))}

    def grid(self, layer: str = "map") -> dict:
        topic = next((t for t in MAP_TOPICS[layer] if t in self._maps), None)
        if topic is None:
            raise Unavailable("no map: start mapping or localization")
        # /map/clean is rebuilt from every /map: whenever it runs it is the map (taking whichever came
        # last made the view jump to the raw map and back)
        version, m = self._maps[topic]
        if self._grid_cache.get(layer, (None,))[0] != version:
            info = m.info
            self._grid_cache[layer] = (version, {
                "version": version, "source": topic, "width": info.width, "height": info.height,
                "resolution": info.resolution, "origin_x": info.origin.position.x,
                "origin_y": info.origin.position.y,
                "cells": bytes(m.data.tobytes() if hasattr(m.data, "tobytes") else bytes(v & 0xFF for v in m.data))})
        return self._grid_cache[layer][1]

    def detections(self) -> dict:
        got = self._last.get("detections")
        if got is None:
            raise Unavailable("no detector running (nothing on /detections)")
        age = time.monotonic() - got[0]
        if age > DETECTIONS_MAX_AGE:
            raise Unavailable(f"last detections are {age:.1f} s old")
        m = got[1]
        boxes = []
        for d in m.detections:
            best = max(d.results, key=lambda r: r.hypothesis.score, default=None)
            boxes.append({"class_id": best.hypothesis.class_id if best else d.id,
                          "score": round(best.hypothesis.score, 3) if best else None,
                          "cx": d.bbox.center.position.x, "cy": d.bbox.center.position.y,
                          "w": d.bbox.size_x, "h": d.bbox.size_y})
        return {"stamp": _stamp(m.header), "frame_id": m.header.frame_id, "boxes": boxes}

    def objects(self) -> dict:
        got = self._last.get("objects")
        if got is None:
            raise Unavailable("no object map (object_localization is not running)")
        m = got[1]
        out = [{**self._object(d), "sure": True} for d in m.detections]
        unsure = self._last.get("unsure")       # seen, not confirmed yet; score = how sure (the page's slider)
        if unsure is not None:
            out += [{**self._object(d), "sure": False} for d in unsure[1].detections]
        return {"stamp": _stamp(m.header), "frame_id": m.header.frame_id, "objects": out}

    def _object(self, d) -> dict:
        best = max(d.results, key=lambda r: r.hypothesis.score, default=None)
        c = d.bbox.center.position
        photo = next((r.hypothesis.class_id[len(PHOTO):] for r in d.results
                      if r.hypothesis.class_id.startswith(PHOTO)), "")
        return {"id": d.id, "photo": photo if photo in self._photos else "",
                "class_id": best.hypothesis.class_id if best else d.id,
                "color": next((r.hypothesis.class_id[len(COLOR):] for r in d.results
                               if r.hypothesis.class_id.startswith(COLOR)), ""),
                "score": round(best.hypothesis.score, 3) if best else None,
                "x": round(c.x, 3), "y": round(c.y, 3), "z": round(c.z, 3),
                "size": round(d.bbox.size.x, 3)}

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

    def _param_call(self, srv_type, node: str, request, timeout: float = 2.0):
        """One call to a node's parameter service; Unavailable if the node does not answer."""
        key = (srv_type.__name__, node)
        if key not in self._param_clients:
            suffix = "get_parameters" if srv_type is GetParameters else "set_parameters"
            self._param_clients[key] = self._node.create_client(srv_type, f"{node}/{suffix}")
        client = self._param_clients[key]
        if not client.service_is_ready():
            raise Unavailable(f"{node} does not run")
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            client.remove_pending_request(future)
            raise Unavailable(f"{node} did not answer")
        return future.result()

    def get_param(self, node: str, name: str) -> float | bool:
        values = self._param_call(GetParameters, node, GetParameters.Request(names=[name])).values
        if values and values[0].type == ParameterType.PARAMETER_BOOL:
            return values[0].bool_value
        if not values or values[0].type != ParameterType.PARAMETER_DOUBLE:
            raise Unavailable(f"{node} has no number or on/off parameter {name}")
        return values[0].double_value

    def set_param(self, node: str, name: str, value: float | bool) -> None:
        if isinstance(value, bool):
            v = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
        else:
            v = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
        p = Parameter(name=name, value=v)
        result = self._param_call(SetParameters, node, SetParameters.Request(parameters=[p])).results[0]
        if not result.successful:
            raise ValueError(f"{node} refused {name}={value}: {result.reason}")

    def cancel_mission(self) -> None:
        self._mission_cancel.publish(Empty())

    def set_padding(self, distance: float) -> None:
        self._padding_pub.publish(Float32(data=float(distance)))

    def set_min_gap(self, width: float) -> None:
        self._min_gap_pub.publish(Float32(data=float(width)))

    def open_map(self, path: str) -> None:
        if not self._text_out["open_map"].get_subscription_count():
            raise Unavailable("the running stack cannot change its map")
        self.send_text("open_map", json.dumps({"map": path}))

    def moved_by_hand(self) -> str:
        for client in self._moved:
            if client.service_is_ready():
                client.call_async(Trigger.Request())
                return "looking up where the robot is now"
        raise Unavailable("neither mapping nor localization runs")

    def clear_marks(self) -> str:
        if not self._clear_marks.service_is_ready():
            raise Unavailable("live_map does not run")
        self._clear_marks.call_async(Trigger.Request())
        return "removed the marked walls, trouble zones and low obstacles"

    def text(self, key: str, max_age: float = None) -> str:
        if key not in TEXT_IN:
            raise ValueError(f"unknown text topic {key!r}")
        got = self._last.get("text:" + key)
        if got is None:
            raise Unavailable(f"nothing on {TEXT_IN[key][0]} yet")
        if max_age is not None and time.monotonic() - got[0] > max_age:
            raise Unavailable(f"nothing on {TEXT_IN[key][0]} for {max_age:.0f} s: what sends it has stopped")
        return got[1].data

    def send_text(self, key: str, text: str) -> None:
        if key not in TEXT_OUT:
            raise ValueError(f"unknown text topic {key!r}")
        self._text_out[key].publish(String(data=text))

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

        sub = self._node.create_subscription(get_message(types[0]), topic, first, self._echo_qos(topic))
        try:
            if not ready.wait(timeout):
                raise Unavailable(f"no message on {topic} within {timeout} s")
        finally:
            self._node.destroy_subscription(sub)
        return _plain(message_to_ordereddict(got[0], truncate_length=64))

    def _echo_qos(self, topic: str):
        """QoS that hears every publisher of topic: latched topics (transient local, e.g. /map/clean,
        /localization/status) need a transient local reliable subscriber to get their last message;
        everything else is read best effort so sensor publishers match too."""
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        infos = self._node.get_publishers_info_by_topic(topic)
        if infos and all(i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for i in infos):
            return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        if infos and all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE for i in infos):
            return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        return qos_profile_sensor_data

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
