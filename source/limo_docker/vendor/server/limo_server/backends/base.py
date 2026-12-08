"""What every backend (mock or real robot) has to provide."""
from abc import ABC, abstractmethod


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

    def set_estop(self, on: bool) -> None:
        """on: block every other velocity source and cancel goals; off: release. Default: nothing
        beyond the zero commands that LimoFuncs sends while the e-stop is on."""

    def hold_zero(self) -> None:
        """Called at 20 Hz while the e-stop is on: zero velocity straight to the base."""
        self.set_velocity(0.0, 0.0)

    def close(self) -> None:
        pass
