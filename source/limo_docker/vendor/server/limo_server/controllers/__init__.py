"""Controllers: what the robot can be asked to do, independent of HTTP (api/) and of ROS 2 (adapters/).

One class per subject. A method marked ``@expose(category)`` is a function clients can call: it shows
up in ``GET /funcs`` and is called with ``POST /call/<name>``.
"""
from ..adapters.base import RobotAdapter
from ..settings import Settings
from .maps import Maps
from .missions import Missions
from .motion import Motion
from .navigation import EXPLORE_STYLE, Navigation
from .results import Results
from .sensors import Sensors
from .system import System

DEFAULTS = {"padding": 0.05, "min_gap": 0.5, "lightnav_url": "",      # of the settings
            "explore_style": dict(EXPLORE_STYLE)}


class Controllers:
    """All controllers of one robot, wired together."""

    def __init__(self, adapter: RobotAdapter, settings: Settings = None, max_linear: float = 0.5,
                 max_angular: float = 1.0):
        settings = settings or Settings(**DEFAULTS)
        self.adapter = adapter
        self.motion = Motion(adapter, max_linear, max_angular)
        self.system = System(adapter, self.motion)
        self.sensors = Sensors(adapter)
        self.maps = Maps(adapter)
        self.navigation = Navigation(adapter, settings)
        self.missions = Missions(adapter, self.motion, self.navigation, self.maps)
        self.results = Results()
        self.motion.on_estop = self.missions.forget_pending
        self.jobs = None

    def use_jobs(self, jobs) -> None:
        """find() may then start what it needs itself (jobs.Jobs)."""
        self.jobs = self.missions.jobs = jobs

    def providers(self) -> list:
        """The objects whose @expose methods clients can call."""
        out = [self.system, self.motion, self.sensors, self.maps, self.navigation, self.missions, self.results]
        return out + ([self.jobs] if self.jobs else [])

    def state(self) -> dict:
        """Short state for /health, the job monitor and discovery."""
        return self.motion.state()

    def live_state(self) -> dict:
        """Everything that changes slowly, for the state stream; None for what does not run."""
        out = {**self.motion.state(), "pose": self.sensors.pose_or_none(), "speed": self.sensors.speed(),
               "objects": self.sensors.objects_or_none(), "detections": self.sensors.boxes(),
               "freeness": self.sensors.freeness_or_none(),
               "mission": self.missions.mission(), "route": self.missions.route(), **self.maps.status(), **self.navigation.status()}
        if self.jobs:
            out["jobs"] = self.jobs.states()
        return out

    def close(self) -> None:
        self.missions.forget_pending()
        self.navigation.close()
        self.motion.close()
        self.adapter.close()
