"""What this server and robot are."""
from .. import __version__
from ..adapters.base import RobotAdapter
from ..registry import expose


class System:
    def __init__(self, adapter: RobotAdapter, motion):
        self._adapter = adapter
        self._motion = motion

    @expose("system", readonly=True)
    def info(self) -> dict:
        """Server version, adapter, whether a real robot is connected, speed limits and whether it is driving."""
        s = self._motion.state()
        return {"version": __version__, "backend": self._adapter.name, "connected": s["connected"],
                "driving": s["driving"], "estop": s["estop"], "limits": self._motion.limits}

    @expose("system", readonly=True)
    def topics(self) -> list:
        """ROS 2 topics on the robot with their message types (the planned ones on the mock robot)."""
        return self._adapter.topics()

    @expose("system", readonly=True)
    def echo(self, topic: str, timeout: float = 2.0) -> dict:
        """Wait up to timeout s for one message on any ROS 2 topic and return it as a dict (long arrays cut to 64)."""
        return self._adapter.echo(topic, min(max(timeout, 0.1), 10.0))
