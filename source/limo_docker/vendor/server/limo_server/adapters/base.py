"""What every robot adapter (mock or the real robot) has to provide."""
import threading
from abc import ABC, abstractmethod

from ..registry import Unavailable


class RobotAdapter(ABC):
    name = "base"

    def __init__(self):
        self._listeners = []
        self._listeners_lock = threading.Lock()

    # New data is pushed instead of asked for: the video and LiDAR streams wake up on it.

    def listen(self, listener) -> None:
        """listener(kind) is called, on the adapter's own thread, whenever new data came in: kind is
        "image", "scan", "odom", "map", "objects", "detections" or a text key. It must return at once."""
        with self._listeners_lock:
            self._listeners = self._listeners + [listener]

    def unlisten(self, listener) -> None:
        with self._listeners_lock:
            self._listeners = [x for x in self._listeners if x is not listener]

    def _emit(self, kind: str) -> None:
        for listener in self._listeners:
            listener(kind)

    def image_version(self) -> int:
        """Changes with every new camera image."""
        return 0

    @property
    @abstractmethod
    def connected(self) -> bool:
        """True while a real robot is sending data."""

    @abstractmethod
    def set_velocity(self, linear: float, angular: float) -> None:
        """Send one velocity command (m/s, rad/s)."""

    @abstractmethod
    def odom(self) -> dict:
        """Latest odometry: x, y, yaw, linear, angular, stamp, frame_id."""

    @abstractmethod
    def scan(self) -> dict:
        """Latest LiDAR scan: angle_min, angle_increment, range_min, range_max, ranges, stamp, frame_id."""

    @abstractmethod
    def image(self) -> tuple:
        """Latest color image as (format, encoded bytes), format 'jpeg' or 'png'."""

    @abstractmethod
    def topics(self) -> list:
        """Topics as [{"name": ..., "types": [...]}]."""

    @abstractmethod
    def echo(self, topic: str, timeout: float) -> dict:
        """One message from any topic, converted to a dict."""

    # Optional: what a stack running on the robot provides (localization, a map, a detector). A
    # backend without it raises Unavailable, which clients show as "not running".

    def pose(self) -> dict:
        """Robot pose in the map frame: x, y, yaw, frame_id. Unavailable while nothing localizes."""
        raise Unavailable("no map -> base_link: nothing localizes the robot")

    def laser_pose(self, frame: str, sensor_frame: str, stamp: float) -> dict:
        """Where sensor_frame was in frame at stamp (x, y, yaw). Unavailable without that transform."""
        raise Unavailable(f"no {frame} -> {sensor_frame}")

    def grid(self, layer: str = "map") -> dict:
        """The map (layer obstacles: the one Nav2 plans on, with furniture and closed gaps): version
        (changes with every new map), source, width, height, resolution, origin_x, origin_y and cells
        (bytes, row by row from origin_x/origin_y: 0-100 occupied
        percentage, 255 unknown)."""
        raise Unavailable("no map")

    def detections(self) -> dict:
        """Latest object detections: stamp, frame_id and boxes [{class_id, score, cx, cy, w, h}] in
        image pixels. Unavailable while no detector publishes."""
        raise Unavailable("no detector running")

    def objects(self) -> dict:
        """Objects on the map: stamp, frame_id and objects [{id, class_id, color, score, x, y, z, size,
        photo}] in the map frame; photo is the key of its picture, "" without one. Unavailable while no object localization publishes."""
        raise Unavailable("no object map")

    def photo(self, key: str) -> tuple:
        """The picture of an object (its photo in objects()) as (format, encoded bytes), like image()."""
        raise Unavailable("no such picture")

    def route(self) -> dict:
        """The last path Nav2 planned: points [[x, y]] in m in the map frame, and received (time.monotonic())."""
        raise Unavailable("no path planned")

    # Text topics (std_msgs/String, mostly JSON) of the stack, by key (see TEXT_IN / TEXT_OUT).

    def text(self, key: str, max_age: float = None) -> str:
        """Latest message of the text topic key (localization, sessions, mission_state,
        mission_result, objective, home, path, vla_status, vla_url, vla_metrics). Unavailable while nothing publishes
        it, or when the last one is older than max_age s: the node that sent it is gone."""
        raise Unavailable(f"no {key}: the stack that publishes it does not run")

    def send_text(self, key: str, text: str) -> None:
        """Publish text on the text topic key (goto, home, preview, find, target_class, vla_url)."""
        raise Unavailable(f"cannot send {key} without ROS 2")

    def cancel_mission(self) -> None:
        """Cancel the running mission."""

    def set_padding(self, distance: float) -> None:
        """Tell explore and the missions which distance to obstacles (m) Nav2 keeps."""

    def set_min_gap(self, width: float) -> None:
        """Tell the map Nav2 plans on, explore and the missions which gaps (m) are too narrow."""

    def moved_by_hand(self) -> str:
        """Someone has just put the robot down elsewhere: look up where it is now."""
        raise Unavailable("no localization running")

    def clear_marks(self) -> str:
        """Forget the walls it marked itself (bumps), the trouble zones and what only the depth camera saw."""
        raise Unavailable("no live map running")

    def open_map(self, path: str) -> None:
        """Change to the saved map at path (no extension; "": an empty one) with everything running."""
        raise Unavailable("no mapping running")

    def set_pause(self, on: bool) -> None:
        """on: hold the autonomous velocity sources (Nav2, VLA, recovery) but not teleop; off: release."""

    def set_estop(self, on: bool) -> None:
        """on: block every other velocity source and cancel goals; off: release. Default: nothing
        beyond the zero commands that the motion controller sends while the e-stop is on."""

    def hold_zero(self) -> None:
        """Called at 20 Hz while the e-stop is on: zero velocity straight to the base."""
        self.set_velocity(0.0, 0.0)

    def get_param(self, node: str, name: str) -> float | bool:
        """A number or on/off parameter of a running ROS 2 node. Unavailable while the node does not run."""
        raise Unavailable(f"{node} does not run")

    def set_param(self, node: str, name: str, value: float | bool) -> None:
        """Set a number or on/off parameter of a running ROS 2 node. Unavailable while the node does not run."""
        raise Unavailable(f"{node} does not run")

    def close(self) -> None:
        pass
