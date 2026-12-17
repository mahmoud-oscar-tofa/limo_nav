"""Simulated LIMO for working without the robot.

A point robot in a 6 x 4 m empty room: velocity commands move it (unicycle model),
the scan is ray-cast to the walls and the camera returns a generated PNG. The map is the room
(already known, in the map frame = odom), and a "detector" sees the marker in the camera image.
"""
import json
import math
import random
import struct
import threading
import time
import zlib

from ..registry import Unavailable
from .base import RobotAdapter

ROOM = (-1.0, 5.0, -2.0, 2.0)  # x_min, x_max, y_min, y_max of the walls (m); robot starts at 0, 0
# The real LIMO's LiDAR as its driver publishes it: -110° to +110°, 263 beams, 0.03-12 m
BEAMS = 263
ANGLE_MIN = -1.919862
RANGE_MIN, RANGE_MAX = 0.03, 12.0
MAP_RES, MAP_MARGIN = 0.05, 0.5            # m per cell; unknown border around the room
CAMERA_W, CAMERA_H = 160, 120

# Planned interface from docs/project.md, so clients can explore names and types before the robot is connected
TOPICS = [
    ("/camera/color/image_raw", "sensor_msgs/msg/Image"),
    ("/camera/color/image_raw/compressed", "sensor_msgs/msg/CompressedImage"),
    ("/camera/depth/image_raw", "sensor_msgs/msg/Image"),
    ("/camera/color/camera_info", "sensor_msgs/msg/CameraInfo"),
    ("/scan", "sensor_msgs/msg/LaserScan"),
    ("/odom", "nav_msgs/msg/Odometry"),
    ("/cmd_vel", "geometry_msgs/msg/Twist"),
    ("/tf", "tf2_msgs/msg/TFMessage"),
    ("/tf_static", "tf2_msgs/msg/TFMessage"),
]


class MockAdapter(RobotAdapter):
    name = "mock"
    RATES = {"scan": 10.0, "image": 10.0, "odom": 20.0}      # Hz, about as the real robot

    def __init__(self, seed: int = 0):
        super().__init__()
        self._lock = threading.Lock()
        self._rng = random.Random(seed)
        self._x = self._y = self._yaw = 0.0
        self._v = self._w = 0.0
        self.estop = False
        self.paused = False
        self.params = {}           # (node, name) -> value: pretend nodes that always run
        self._t = time.monotonic()
        self._grid = None
        self.sent = []             # (key, text) of send_text, for tests
        self.mission_state = "IDLE"
        self._answers = {}         # text key -> what mission control would publish
        self._route = None
        self.padding = None
        self._images = 0
        self._closed = threading.Event()
        threading.Thread(target=self._tick, daemon=True).start()

    def _tick(self) -> None:
        """Pretend sensors: say that new data is there at their rates."""
        due = {k: 0.0 for k in self.RATES}
        while not self._closed.wait(0.02):
            now = time.monotonic()
            for kind, rate in self.RATES.items():
                if now >= due[kind]:
                    due[kind] = now + 1.0 / rate
                    self._images += kind == "image"
                    self._emit(kind)

    def image_version(self) -> int:
        return self._images

    def set_padding(self, distance: float) -> None:
        self.padding = distance

    def set_min_gap(self, width: float) -> None:
        self.min_gap = width

    def moved_by_hand(self) -> str:
        return "looking up where the robot is now"

    def clear_marks(self) -> str:
        self.cleared = True
        return "removed the marks"

    def open_map(self, path: str) -> None:
        self.opened = path

    def close(self) -> None:
        self._closed.set()

    @property
    def connected(self) -> bool:
        return False

    def _advance(self) -> None:
        now = time.monotonic()
        dt, self._t = now - self._t, now
        v, w, yaw = self._v, self._w, self._yaw
        if abs(w) < 1e-9:
            self._x += v * math.cos(yaw) * dt
            self._y += v * math.sin(yaw) * dt
        else:
            self._x += v / w * (math.sin(yaw + w * dt) - math.sin(yaw))
            self._y -= v / w * (math.cos(yaw + w * dt) - math.cos(yaw))
        self._yaw = math.atan2(math.sin(yaw + w * dt), math.cos(yaw + w * dt))

    def set_velocity(self, linear: float, angular: float) -> None:
        with self._lock:
            self._advance()
            self._v, self._w = linear, angular

    def set_estop(self, on: bool) -> None:
        self.estop = on

    def get_param(self, node: str, name: str) -> float | bool:
        return self.params.get((node, name), 0.01)

    def set_param(self, node: str, name: str, value: float | bool) -> None:
        self.params[(node, name)] = value

    def set_pause(self, on: bool) -> None:
        self.paused = on

    def pose(self) -> dict:
        o = self.odom()
        return {"x": o["x"], "y": o["y"], "yaw": o["yaw"], "frame_id": "map"}

    def laser_pose(self, frame: str, sensor_frame: str, stamp: float) -> dict:
        o = self.odom()       # the mock's scan is traced from the robot's centre, in both frames
        return {"x": o["x"], "y": o["y"], "yaw": o["yaw"]}

    def grid(self, layer: str = "map") -> dict:
        if self._grid is None:
            x0, x1, y0, y1 = ROOM
            ox, oy = x0 - MAP_MARGIN, y0 - MAP_MARGIN
            w = round((x1 - x0 + 2 * MAP_MARGIN) / MAP_RES)
            h = round((y1 - y0 + 2 * MAP_MARGIN) / MAP_RES)
            cells = bytearray()
            for j in range(h):
                y = oy + (j + 0.5) * MAP_RES
                for i in range(w):
                    x = ox + (i + 0.5) * MAP_RES
                    inside = x0 < x < x1 and y0 < y < y1
                    wall = (x0 - MAP_RES <= x <= x1 + MAP_RES and y0 - MAP_RES <= y <= y1 + MAP_RES) and not inside
                    cells.append(100 if wall else (0 if inside else 255))
            self._grid = {"version": 1, "source": "/map", "width": w, "height": h, "resolution": MAP_RES,
                          "origin_x": ox, "origin_y": oy, "cells": bytes(cells)}
        return self._grid

    def detections(self) -> dict:
        with self._lock:
            self._advance()
            stripe = _stripe(self._yaw)
        return {"stamp": time.time(), "frame_id": "camera_color_optical_frame",
                "boxes": [{"class_id": "marker", "score": 0.9, "cx": stripe, "cy": CAMERA_H / 2, "w": 14, "h": 40}]}

    def objects(self) -> dict:
        return {"stamp": time.time(), "frame_id": "map",
                "objects": [{"id": "chair_1", "class_id": "chair", "color": "red", "score": 0.8, "x": 1.0, "y": 0.5,
                             "z": 0.4, "size": 0.45, "photo": "chair"},
                            {"id": "bottle_1", "class_id": "bottle", "color": "blue", "score": 0.7, "x": -0.8,
                             "y": 1.2, "z": 0.1, "size": 0.08, "photo": ""}]}

    def photo(self, key: str) -> tuple:
        if key != "chair":
            raise Unavailable("no such picture")
        return self.image()

    def text(self, key: str, max_age: float = None) -> str:
        if key == "localization":
            return json.dumps({"state": "localized", "score": 0.9, "corrections": 0, "text": "mock: map = odom"})
        if key == "mission_state":
            return self.mission_state
        if key == "home":
            return json.dumps({"x": 0.0, "y": 0.0, "yaw": 0.0})
        if key in self._answers:
            return json.dumps(self._answers[key])
        raise Unavailable(f"the mock robot has no {key}")

    def send_text(self, key: str, text: str) -> None:
        self.sent.append((key, text))
        if key in ("goto", "preview"):                          # a straight line: the room is empty
            goal, here = json.loads(text), self.pose()
        if key == "preview":
            self._answers["path"] = {"key": goal["key"], "points": [[here["x"], here["y"]], [goal["x"], goal["y"]]],
                                     "length": round(math.dist((here["x"], here["y"]), (goal["x"], goal["y"])), 2)}
        if key in ("goto", "find"):
            said = json.loads(text)
            self._answers["objective"] = {"kind": key, "target": said.get("class") or "", "color": said.get("color") or ""}
        if key == "home":
            self._answers["objective"] = {"kind": "home", "target": "start", "color": ""}
        if key in ("goto", "find", "target_class", "home"):
            self.mission_state = {"goto": "DRIVE", "home": "HOME"}.get(key, "COMMAND")
        if key == "goto" and "x" in goal:
            self._route = {"received": time.monotonic(), "points": [[here["x"], here["y"]], [goal["x"], goal["y"]]]}
        self._emit("mission_state")

    def route(self) -> dict:
        if self._route is None:
            raise Unavailable("no path planned yet")
        return self._route

    def cancel_mission(self) -> None:
        self.mission_state = "IDLE"

    def odom(self) -> dict:
        with self._lock:
            self._advance()
            return {"x": self._x, "y": self._y, "yaw": self._yaw, "linear": self._v, "angular": self._w,
                    "stamp": time.time(), "frame_id": "odom"}

    def scan(self) -> dict:
        with self._lock:
            self._advance()
            x, y, yaw = self._x, self._y, self._yaw
        inc = -2 * ANGLE_MIN / (BEAMS - 1)
        ranges = []
        for i in range(BEAMS):
            r = _ray_to_walls(x, y, yaw + ANGLE_MIN + i * inc)
            ranges.append(r + self._rng.gauss(0, 0.01) if RANGE_MIN <= r <= RANGE_MAX else math.inf)
        return {"angle_min": ANGLE_MIN, "angle_increment": inc, "range_min": RANGE_MIN, "range_max": RANGE_MAX,
                "ranges": ranges, "stamp": time.time(), "frame_id": "laser_link"}

    def image(self) -> tuple:
        with self._lock:
            self._advance()
            yaw = self._yaw
        w, h = CAMERA_W, CAMERA_H
        stripe = _stripe(yaw)                               # a marker that moves as the robot turns
        rows = []
        for r in range(h):
            row = bytearray()
            for c in range(w):
                if abs(c - stripe) < 6:
                    row += b"\xe0\x40\x30"
                elif r < h // 2:
                    row += bytes((200, 210, 225))
                else:
                    row += bytes((120, 100, 80))
            rows.append(bytes(row))
        return "png", _png(w, h, rows)

    def topics(self) -> list:
        return [{"name": n, "types": [t]} for n, t in TOPICS]

    def echo(self, topic: str, timeout: float) -> dict:
        if topic == "/odom":
            return self.odom()
        if topic == "/scan":
            return self.scan()
        raise Unavailable(f"the mock robot has no data for {topic}")


def _stripe(yaw: float) -> int:
    return int((yaw + math.pi) / (2 * math.pi) * CAMERA_W)


def _ray_to_walls(x: float, y: float, angle: float) -> float:
    x0, x1, y0, y1 = ROOM
    if not (x0 < x < x1 and y0 < y < y1):
        return math.inf
    dx, dy = math.cos(angle), math.sin(angle)
    hits = []
    if dx > 1e-9:
        hits.append((x1 - x) / dx)
    elif dx < -1e-9:
        hits.append((x0 - x) / dx)
    if dy > 1e-9:
        hits.append((y1 - y) / dy)
    elif dy < -1e-9:
        hits.append((y0 - y) / dy)
    return min(hits)


def _png(w: int, h: int, rows: list) -> bytes:
    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)
    raw = b"".join(b"\x00" + row for row in rows)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))
