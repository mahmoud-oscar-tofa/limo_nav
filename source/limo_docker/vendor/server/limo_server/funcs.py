"""The functions clients can call on the LIMO.

Add a function by writing a method with type-hinted parameters and a docstring and
marking it ``@expose(category)``. It then shows up in ``GET /funcs`` and in the client.
"""
import base64
import json
import math
import os
import threading
import time
import zlib

from . import __version__
from .backends.base import Backend
from .registry import Unavailable, expose
from .targets import target_class

STOP_REPEATS = 3
# clearance(): Nav2's costmaps, whose footprint_padding makes the robot this much bigger on every side
CLEARANCE_NODES = ("/local_costmap/local_costmap", "/global_costmap/global_costmap")
MAX_CLEARANCE = 0.3     # m: more and the LIMO no longer fits through a 1 m door
CLEARANCE_CHECK = 3.0   # s between checks that Nav2 (restarted since) still has it


class MotionGuard:
    """Sends the current velocity at a fixed rate until its deadline, then stops.

    The robot never keeps driving on a stale command: if the client goes quiet
    the command expires. After stopping it publishes zero a few times and then
    stays silent, so other velocity sources (teleop, Nav2 via twist_mux) can take over.
    While held (e-stop) it also calls ``hold`` every period: zero straight to the base.
    """

    def __init__(self, send, rate: float = 20.0, hold=None):
        self._send = send
        self._hold_send = hold
        self._holding = False
        self._period = 1.0 / rate
        self._lock = threading.Lock()
        self._cmd = (0.0, 0.0)
        self._deadline = 0.0
        self._stops_left = 0
        self._closed = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def command(self, linear: float, angular: float, duration: float) -> None:
        with self._lock:
            self._cmd = (linear, angular)
            self._deadline = time.monotonic() + duration
            self._stops_left = STOP_REPEATS
            self._send(linear, angular)

    def stop(self) -> None:
        with self._lock:
            self._deadline = 0.0
            self._stops_left = STOP_REPEATS - 1
            self._send(0.0, 0.0)

    def hold(self, on: bool) -> None:
        with self._lock:
            self._holding = on
            if on:
                self._deadline = 0.0
                self._stops_left = STOP_REPEATS - 1
                self._send(0.0, 0.0)

    @property
    def active(self) -> bool:
        return time.monotonic() < self._deadline

    def _run(self) -> None:
        while not self._closed.wait(self._period):
            with self._lock:
                if time.monotonic() < self._deadline:
                    self._send(*self._cmd)
                elif self._stops_left > 0:
                    self._send(0.0, 0.0)
                    self._stops_left -= 1
                if self._holding and self._hold_send:
                    self._hold_send()

    def close(self) -> None:
        self.stop()
        self._closed.set()
        self._thread.join(timeout=1.0)


class LimoFuncs:
    def __init__(self, backend: Backend, max_linear: float = 0.5, max_angular: float = 1.0,
                 max_duration: float = 5.0):
        self._backend = backend
        self._max_linear = max_linear
        self._max_angular = max_angular
        self._max_duration = max_duration
        self._estop = False
        self._paused = False
        self._motion = MotionGuard(backend.set_velocity, hold=backend.hold_zero)
        self._clearance = None     # m, set by clearance(); None: Nav2 keeps its own config
        self._closed = threading.Event()
        threading.Thread(target=self._keep_clearance, daemon=True).start()

    def close(self) -> None:
        self._closed.set()
        self._motion.close()
        self._backend.close()

    def _apply_clearance(self) -> dict:
        """Each costmap's footprint_padding, set to the chosen clearance where it differs; None for
        a costmap that does not run (Nav2 not started)."""
        out = {}
        for node in CLEARANCE_NODES:
            try:
                now = self._backend.get_param(node, "footprint_padding")
                if self._clearance is not None and abs(now - self._clearance) > 1e-4:
                    self._backend.set_param(node, "footprint_padding", self._clearance)
                    now = self._clearance
                out[node] = round(now, 3)
            except (Unavailable, ValueError):
                out[node] = None
        return out

    def _keep_clearance(self) -> None:
        """Nav2 restarts with its own config (every mapping / localization / mission start): give it
        the chosen clearance again."""
        while not self._closed.wait(CLEARANCE_CHECK):
            if self._clearance is not None:
                self._apply_clearance()

    def state(self) -> dict:
        """Short state for the job monitor and discovery (not a client function)."""
        return {"estop": self._estop, "paused": self._paused, "driving": self._motion.active,
                "connected": self._backend.connected}

    # system

    @expose("system", readonly=True)
    def info(self) -> dict:
        """Server version, backend, whether a real robot is connected, speed limits and whether it is driving."""
        return {"version": __version__, "backend": self._backend.name, "connected": self._backend.connected,
                "driving": self._motion.active, "estop": self._estop,
                "limits": {"linear": self._max_linear, "angular": self._max_angular, "duration": self._max_duration}}

    @expose("system", readonly=True)
    def topics(self) -> list:
        """ROS 2 topics on the robot with their message types (the planned ones on the mock backend)."""
        return self._backend.topics()

    @expose("system", readonly=True)
    def echo(self, topic: str, timeout: float = 2.0) -> dict:
        """Wait up to timeout s for one message on any ROS 2 topic and return it as a dict (long arrays cut to 64)."""
        return self._backend.echo(topic, min(max(timeout, 0.1), 10.0))

    # motion

    @expose("motion")
    def drive(self, linear: float = 0.0, angular: float = 0.0, duration: float = 0.5) -> dict:
        """Drive at linear m/s (forward +) and angular rad/s (left +) for duration s, then stop.

        Speeds are clamped to the server limits. Call again before duration ends to keep driving.
        """
        if not duration > 0:
            raise ValueError("duration must be > 0")
        if self._estop:
            raise ValueError("the e-stop is on; release it first with estop(on=false)")
        v = _clamp(linear, self._max_linear)
        w = _clamp(angular, self._max_angular)
        d = min(duration, self._max_duration)
        self._motion.command(v, w, d)
        return {"linear": v, "angular": w, "duration": d}

    @expose("motion")
    def stop(self) -> dict:
        """Stop the robot now."""
        self._motion.stop()
        return {"stopped": True}

    # safety

    @expose("safety")
    def estop(self, on: bool = True) -> dict:
        """Emergency stop. on: block every velocity source (gamepad, Nav2, missions, drive), cancel
        the Nav2 goals and the mission, and keep sending zero to the base. on=false releases it.

        Separate from the gamepad e-stop: each one is released only by itself.
        """
        self._estop = on
        self._motion.hold(on)
        self._backend.set_estop(on)
        return {"estop": on}

    @expose("safety")
    def pause(self, on: bool = True) -> dict:
        """Pause: hold Nav2, the VLA and recoveries (the robot stops where it is) while drive and the
        gamepad still work. Tests and the mission wait and go on where they were after on=false."""
        self._paused = on
        self._backend.set_pause(on)
        if on:      # twist_mux holds Nav2 from now on; a few zeros on the teleop input (which the pause
            self._motion.stop()     # lets through) stop the base now instead of after its 0.5 s watchdog
        return {"paused": on}

    # sensors

    # navigation

    @expose("navigation")
    def clearance(self, distance: float = -1.0) -> dict:
        """Smallest gap in m that Nav2 keeps between the robot and obstacles, 0 to 0.3.

        Nav2 plans and drives as if the robot were this much bigger on every side (footprint_padding
        of both costmaps). The value is kept and given to Nav2 again whenever it restarts. Without
        distance (or negative) it only reports: distance is the chosen value (None: Nav2's own config),
        nav2 what each costmap has now (None: not running). The safety layer's stop zone (0.20 m
        ahead) is separate and always on.
        """
        if distance >= 0:
            self._clearance = round(min(distance, MAX_CLEARANCE), 3)
        return {"distance": self._clearance, "nav2": self._apply_clearance()}

    @expose("sensors", readonly=True)
    def odom(self) -> dict:
        """Pose (x, y in m, yaw in rad) in the odom frame and current speed (linear m/s, angular rad/s)."""
        return self._backend.odom()

    @expose("sensors", readonly=True)
    def scan(self, step: int = 1) -> dict:
        """Latest LiDAR scan. step keeps every step-th beam; ranges without a return are null."""
        if step < 1:
            raise ValueError("step must be >= 1")
        s = self._backend.scan()
        s["ranges"] = [r if math.isfinite(r) else None for r in s["ranges"][::step]]
        s["angle_increment"] *= step
        return s

    @expose("sensors", readonly=True)
    def live(self, step: int = 1) -> dict:
        """odom, the latest scan, and where the LiDAR was when it took it (scan.pose_map while
        something localizes, scan.pose_odom), the robot's pose in the map and the objects on the map
        (see objects; None without object localization): one call for a live view in which scan,
        robot and objects line up."""
        o = self._backend.odom()
        s = self.scan(step)
        for key, frame in (("pose_map", "map"), ("pose_odom", o.get("frame_id") or "odom")):
            try:
                s[key] = self._backend.laser_pose(frame, s["frame_id"], s["stamp"])
            except Unavailable:
                s[key] = None
        try:
            pose = self._backend.pose()
        except Unavailable:
            pose = None
        try:
            objects = self._backend.objects()["objects"]
        except Unavailable:
            objects = None
        return {"odom": o, "scan": s, "pose": pose, "objects": objects}

    @expose("sensors", readonly=True)
    def pose(self) -> dict:
        """Robot pose in the map (x, y in m, yaw in rad) while mapping or localization runs."""
        return self._backend.pose()

    @expose("sensors", readonly=True)
    def map(self, since: int = 0) -> dict:
        """The current map. Pass the version you have as since: while it is the same, only
        {"version", "unchanged": true} comes back. cells: zlib + base64 of one byte per cell, row by
        row from (origin_x, origin_y): 0-100 occupied percentage, 255 unknown."""
        g = self._backend.grid()
        if since and since == g["version"]:
            return {"version": g["version"], "unchanged": True}
        out = {k: v for k, v in g.items() if k != "cells"}
        out["cells"] = base64.b64encode(zlib.compress(g["cells"], 6)).decode()
        return out

    @expose("sensors", readonly=True)
    def detections(self) -> dict:
        """Latest object detections in camera image pixels: boxes [{class_id, score, cx, cy, w, h}]."""
        return self._backend.detections()

    @expose("sensors", readonly=True)
    def objects(self) -> dict:
        """Objects found so far on the map (each seen at least 3 times): objects [{id, class_id,
        score, x, y, z, size}] in m in the map frame."""
        return self._backend.objects()

    @expose("sensors", readonly=True)
    def snapshot(self) -> dict:
        """Latest color camera image as base64 in data, with its format (jpeg or png)."""
        fmt, data = self._backend.image()
        return {"format": fmt, "data": base64.b64encode(data).decode()}


    @expose("sensors", readonly=True)
    def maps(self) -> dict:
        """Saved maps (save_map): maps [{name, saved (unix time), objects (count)}], newest first."""
        folder = os.path.join(os.environ.get("LIMO_DATA", "/data"), "maps")
        out = []
        if os.path.isdir(folder):
            for f in os.listdir(folder):
                if not f.endswith(".posegraph"):
                    continue
                name = f[: -len(".posegraph")]
                objects = 0
                try:
                    with open(os.path.join(folder, name + ".objects.yaml"), encoding="utf-8") as y:
                        objects = sum(1 for line in y if line.lstrip().startswith("- "))
                except OSError:
                    pass
                out.append({"name": name, "saved": os.path.getmtime(os.path.join(folder, f)), "objects": objects})
        out.sort(key=lambda m: -m["saved"])
        return {"maps": out}

    @expose("sensors", readonly=True)
    def walls(self) -> dict:
        """The map's walls as straight segments (limo_nav2 straightens slam_toolbox's map):
        walls [[x1, y1, x2, y2]] in m in the map frame, for a clean vector map."""
        return json.loads(self._backend.text("walls"))

    @expose("sensors", readonly=True)
    def localization(self) -> dict:
        """Whether the robot knows where it is: state (searching, turning, localized, lost,
        ambiguous), score, corrections so far and a text. The pose is checked against the map all
        the time and corrected when it clearly does not fit."""
        return json.loads(self._backend.text("localization"))

    # mission

    @expose("mission", readonly=True)
    def mission(self) -> dict:
        """Mission state (IDLE, COMMAND, SEARCH, ..., ARRIVED, FAILED), how the last mission ended
        (result) and the last spoken command (heard); None for what is not running."""
        out = {}
        for key, name, parse in (("state", "mission_state", False), ("result", "mission_result", True),
                                 ("heard", "heard", True)):
            try:
                text = self._backend.text(name)
                out[key] = json.loads(text) if parse else text
            except (Unavailable, ValueError):
                out[key] = None
        return out

    @expose("mission")
    def goto(self, object_id: str) -> dict:
        """Drive next to an object of objects(), as close as is safe, facing it. LightNav-0 drives the
        last metres; Nav2 when it does not answer."""
        found = [o for o in self._backend.objects()["objects"] if str(o["id"]) == str(object_id)]
        if not found:
            raise ValueError(f"no object {object_id!r} on the map")
        o = found[0]
        return self._send_goto({"id": str(o["id"]), "class": o["class_id"], "x": o["x"], "y": o["y"],
                                "z": o.get("z"), "size": o.get("size")})

    @expose("mission")
    def goto_point(self, x: float, y: float) -> dict:
        """Drive next to the point x, y (m, map frame), as close as is safe, facing it."""
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("x and y must be numbers")
        return self._send_goto({"x": x, "y": y})

    def _send_goto(self, goal: dict) -> dict:
        if self._estop:
            raise ValueError("the e-stop is on; release it first with estop(on=false)")
        self._backend.send_text("goto", json.dumps(goal))
        return {"sent": goal}

    @expose("mission", readonly=True)
    def target(self, text: str) -> dict:
        """The detector class typed words mean ("the black box" -> suitcase), without starting
        anything; 422 with suggestions for words that name no class."""
        return {"class": target_class(text)}

    @expose("mission")
    def find(self, target: str) -> dict:
        """Start a "find the <target>" mission. target is a COCO class (chair, bottle, suitcase) or
        everyday words for one ("the black box" -> suitcase). The robot first goes to the ones it
        has seen before (objects()) and checks them with the camera; with none (or none still
        there) it searches, with the detector more sensitive to that class."""
        if self._estop:
            raise ValueError("the e-stop is on; release it first with estop(on=false)")
        target = target_class(target)      # "find the black box" -> suitcase; unknown words refused
        self._backend.send_text("find", target)
        return {"sent": target}

    @expose("mission")
    def say(self, text: str) -> dict:
        """A typed command, handled like a spoken one ("find the chair")."""
        self._backend.send_text("speech", text)
        return {"sent": text}

    @expose("mission")
    def cancel(self) -> dict:
        """Cancel the running mission (the robot stops; Nav2 goals are cancelled)."""
        self._backend.cancel_mission()
        return {"cancelled": True}


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))
