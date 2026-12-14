"""What every backend (mock or real robot) has to provide."""
from abc import ABC, abstractmethod

from ..registry import Unavailable


class Backend(ABC):
    name = "base"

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

    def grid(self) -> dict:
        """The map: version (changes with every new map), source, width, height, resolution,
        origin_x, origin_y and cells (bytes, row by row from origin_x/origin_y: 0-100 occupied
        percentage, 255 unknown)."""
        raise Unavailable("no map")

    def detections(self) -> dict:
        """Latest object detections: stamp, frame_id and boxes [{class_id, score, cx, cy, w, h}] in
        image pixels. Unavailable while no detector publishes."""
        raise Unavailable("no detector running")

    def objects(self) -> dict:
        """Objects on the map: stamp, frame_id and objects [{id, class_id, score, x, y, z, size}] in
        the map frame. Unavailable while no object localization publishes."""
        raise Unavailable("no object map")

    # Text topics (std_msgs/String, mostly JSON) of the stack, by key (see TEXT_IN / TEXT_OUT).

    def text(self, key: str) -> str:
        """Latest message of the text topic key (walls, localization, mission_state, mission_result,
        heard). Unavailable while nothing publishes it."""
        raise Unavailable(f"no {key}: the stack that publishes it does not run")

    def send_text(self, key: str, text: str) -> None:
        """Publish text on the text topic key (goto, find, speech)."""
        raise Unavailable(f"cannot send {key} without ROS 2")

    def cancel_mission(self) -> None:
        """Cancel the running mission."""

    def set_pause(self, on: bool) -> None:
        """on: hold the autonomous velocity sources (Nav2, VLA, recovery) but not teleop; off: release."""

    def set_estop(self, on: bool) -> None:
        """on: block every other velocity source and cancel goals; off: release. Default: nothing
        beyond the zero commands that LimoFuncs sends while the e-stop is on."""

    def hold_zero(self) -> None:
        """Called at 20 Hz while the e-stop is on: zero velocity straight to the base."""
        self.set_velocity(0.0, 0.0)

    def get_param(self, node: str, name: str) -> float:
        """A number parameter of a running ROS 2 node. Unavailable while the node does not run."""
        raise Unavailable(f"{node} does not run")

    def set_param(self, node: str, name: str, value: float) -> None:
        """Set a number parameter of a running ROS 2 node. Unavailable while the node does not run."""
        raise Unavailable(f"{node} does not run")

    def close(self) -> None:
        pass
