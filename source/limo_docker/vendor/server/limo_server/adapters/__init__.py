"""Robot adapters: the only code that knows how to talk to a robot. ``mock`` (no robot needed) and
``ros2`` (the real LIMO over ROS 2). Controllers and the API only know base.RobotAdapter."""
from .base import RobotAdapter

NAMES = ("mock", "ros2")


def make_adapter(name: str, topics: dict = None) -> RobotAdapter:
    if name == "mock":
        if topics:
            raise ValueError("--topic only applies to the ros2 backend")
        from .mock import MockAdapter
        return MockAdapter()
    if name == "ros2":
        from .ros2 import Ros2Adapter  # imports rclpy, only available on the robot
        return Ros2Adapter(topics)
    raise ValueError(f"unknown backend {name!r}, choose from {', '.join(NAMES)}")
