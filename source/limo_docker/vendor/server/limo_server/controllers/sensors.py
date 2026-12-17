"""What the robot sees and where it is."""
import base64
import json
import math

from ..adapters.base import RobotAdapter
from ..registry import Unavailable, expose


class Sensors:
    def __init__(self, adapter: RobotAdapter):
        self._adapter = adapter

    @expose("sensors", readonly=True)
    def odom(self) -> dict:
        """Pose (x, y in m, yaw in rad) in the odom frame and current speed (linear m/s, angular rad/s)."""
        return self._adapter.odom()

    @expose("sensors", readonly=True)
    def scan(self, step: int = 1) -> dict:
        """Latest LiDAR scan. step keeps every step-th beam; ranges without a return are null."""
        if step < 1:
            raise ValueError("step must be >= 1")
        s = self._adapter.scan()
        s["ranges"] = [r if math.isfinite(r) else None for r in s["ranges"][::step]]
        s["angle_increment"] *= step
        return s

    @expose("sensors", readonly=True)
    def live(self, step: int = 1) -> dict:
        """odom, the latest scan, and where the LiDAR was when it took it (scan.pose_map while
        something localizes, scan.pose_odom), the robot's pose in the map and the objects on the map
        (see objects; None without object localization): one call for a live view in which scan,
        robot and objects line up. (The streams /ws/lidar and /ws/state do the same, faster.)"""
        o = self._adapter.odom()
        s = self.scan(step)
        for key, frame in (("pose_map", "map"), ("pose_odom", o.get("frame_id") or "odom")):
            try:
                s[key] = self._adapter.laser_pose(frame, s["frame_id"], s["stamp"])
            except Unavailable:
                s[key] = None
        return {"odom": o, "scan": s, "pose": self.pose_or_none(), "objects": self.objects_or_none()}

    @expose("sensors", readonly=True)
    def pose(self) -> dict:
        """Robot pose in the map (x, y in m, yaw in rad) while mapping or localization runs."""
        return self._adapter.pose()

    @expose("sensors", readonly=True)
    def detections(self) -> dict:
        """Latest object detections in camera image pixels: boxes [{class_id, score, cx, cy, w, h}]."""
        return self._adapter.detections()

    @expose("sensors", readonly=True)
    def objects(self) -> dict:
        """Objects found so far on the map (each seen at least 3 times): objects [{id, class_id, color,
        score, x, y, z, size, photo}] in m in the map frame. GET /photo/<photo> is a picture of it."""
        return self._adapter.objects()

    def photo(self, key: str) -> tuple:
        return self._adapter.photo(key)

    @expose("sensors", readonly=True)
    def snapshot(self) -> dict:
        """Latest color camera image as base64 in data, with its format (jpeg or png). For video use
        the stream /ws/video."""
        fmt, data = self._adapter.image()
        return {"format": fmt, "data": base64.b64encode(data).decode()}

    # the same for the state stream, None instead of an error

    def pose_or_none(self):
        try:
            p = self._adapter.pose()
        except Unavailable:
            return None
        return {**p, "x": round(p["x"], 3), "y": round(p["y"], 3), "yaw": round(p["yaw"], 3)}

    def freeness_or_none(self):
        """How free the way ahead is in slices of the camera image, left to right (0: blocked right in front,
        1: free for 1.5 m, None: no depth there); None while the depth camera sends nothing."""
        try:
            return json.loads(self._adapter.text("freeness", max_age=2.0))["bins"]
        except (Unavailable, ValueError, KeyError, TypeError):
            return None

    def objects_or_none(self):
        try:
            return self._adapter.objects()["objects"]
        except Unavailable:
            return None

    def speed(self):
        try:
            o = self._adapter.odom()
        except Unavailable:
            return None
        return {"linear": round(o["linear"], 2), "angular": round(o["angular"], 2)}

    def boxes(self):
        try:
            boxes = self._adapter.detections()["boxes"]
        except Unavailable:
            return None
        return [{k: round(v) if k in ("cx", "cy", "w", "h") else v for k, v in b.items()} for b in boxes]
