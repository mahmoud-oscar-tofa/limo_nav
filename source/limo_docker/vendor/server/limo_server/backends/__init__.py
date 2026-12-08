"""Backends: ``mock`` (no robot needed) and ``ros2`` (the real LIMO over ROS 2)."""
from .base import Backend

NAMES = ("mock", "ros2")


def make_backend(name: str, topics: dict = None) -> Backend:
    if name == "mock":
        if topics:
            raise ValueError("--topic only applies to the ros2 backend")
        from .mock import MockBackend
        return MockBackend()
    if name == "ros2":
        from .ros2 import Ros2Backend  # imports rclpy, only available on the robot
        return Ros2Backend(topics)
    raise ValueError(f"unknown backend {name!r}, choose from {', '.join(NAMES)}")
