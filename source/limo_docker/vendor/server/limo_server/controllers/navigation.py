"""How Nav2 drives (the padding around the robot, the narrowest gap) and where the VLA (LightNav-0) runs."""
import json
import re
import threading

from ..adapters.base import RobotAdapter
from ..registry import Unavailable, expose
from ..settings import Settings

COSTMAPS = ("/local_costmap/local_costmap", "/global_costmap/global_costmap")
# Off while the padding is 0, so the robot can touch things and push them. The slowdown zone stays on.
CONTACT_GUARDS = (("/collision_monitor", "stop_zone.enabled"), ("/collision_monitor", "low_stop_zone.enabled"),
                  *((node, "obstacle_layer.enabled") for node in COSTMAPS))
MAX_PADDING = 0.3       # m: more and the LIMO no longer fits through a 1 m door
EXPLORE_STYLE = {"open": True, "big": True, "views": False, "wide": False, "straight": False, "tables": False}   # the page's tickboxes, see explore_style()
# The plan keeps to the middle of free space: the global costmap's cost falls off slowly over CENTRE_RADIUS
# (the controller's local costmap stays at the padding's 0.45 m, so it still fits through doors), and the
# planner weighs that cost, so a path between chair rows runs down the middle instead of along one side.
# "wide" (keep to open space): wider still, and weighed more
CENTRE_RADIUS, CENTRE_SCALING, WIDE_RADIUS, WIDE_SCALING, NORMAL_SCALING = 0.8, 2.0, 1.2, 1.0, 3.0
PLANNER, WIDE_PENALTY, NORMAL_PENALTY = "/planner_server", 4.0, 3.0
# "straight" (go straight): the planner pays more for curves and for changing direction (limo_nav2: 1.2, 0.3)
TURNS = {False: {"GridBased.non_straight_penalty": 1.2, "GridBased.change_penalty": 0.3},
         True: {"GridBased.non_straight_penalty": 2.0, "GridBased.change_penalty": 1.0}}
MAX_MIN_GAP = 0.65      # m: more and doorways (0.7 m) close as well
CHECK_PERIOD = 3.0      # s between checks that Nav2 (restarted since) still has the padding
URL = re.compile(r"^(wss?://)?[A-Za-z0-9.-]+(:\d{1,5})?(/[\w./-]*)?$")


def inflation_for(padding: float) -> float:
    """m: the costmaps' inflation radius. The planner needs it to reach past the padded corners of
    the robot; limo_nav2's 0.45 m does up to 5 cm of padding, then it grows along."""
    return round(max(0.45, 0.40 + padding), 3)


class Navigation:
    def __init__(self, adapter: RobotAdapter, settings: Settings):
        self._adapter = adapter
        self._settings = settings
        self._closed = threading.Event()
        if settings.get("lightnav_url"):
            adapter.send_text("vla_url", settings.get("lightnav_url"))
        adapter.set_padding(settings.get("padding"))
        adapter.set_min_gap(settings.get("min_gap"))
        try:
            adapter.send_text("explore_style", json.dumps(self._style()))
        except Unavailable:
            pass                                    # no ROS 2 (mock): nothing explores
        threading.Thread(target=self._keep_padding, daemon=True).start()

    def close(self) -> None:
        self._closed.set()

    def _apply(self) -> dict:
        """Each costmap's footprint_padding, set to the chosen one where it differs; None for a costmap
        that does not run (Nav2 not started)."""
        chosen, out = self._settings.get("padding"), {}
        wide = self._style()["wide"]
        for node in COSTMAPS:
            radius, scaling = inflation_for(chosen), NORMAL_SCALING
            if node.startswith("/global"):              # only the plan; the controller still passes close
                radius, scaling = (max(radius, WIDE_RADIUS), WIDE_SCALING) if wide else \
                    (max(radius, CENTRE_RADIUS), CENTRE_SCALING)
            try:            # the inflation first: it must reach past the padded robot
                for name, value in (("inflation_layer.inflation_radius", radius),
                                    ("inflation_layer.cost_scaling_factor", scaling), ("footprint_padding", chosen)):
                    if abs(self._adapter.get_param(node, name) - value) > 1e-4:
                        self._adapter.set_param(node, name, value)
                out[node] = round(chosen, 3)
            except (Unavailable, ValueError):
                out[node] = None
        planner = {"GridBased.cost_penalty": WIDE_PENALTY if wide else NORMAL_PENALTY, **TURNS[self._style()["straight"]]}
        for name, value in planner.items():
            try:
                if abs(self._adapter.get_param(PLANNER, name) - value) > 1e-4:
                    self._adapter.set_param(PLANNER, name, value)
            except (Unavailable, ValueError):
                pass                        # it does not run (yet): _keep_padding tries again
        for node, name in CONTACT_GUARDS:
            try:
                if self._adapter.get_param(node, name) is not (chosen > 0):
                    self._adapter.set_param(node, name, chosen > 0)
            except (Unavailable, ValueError):
                pass                        # it does not run (yet): _keep_padding tries again
        return out

    def _keep_padding(self) -> None:
        """Nav2 restarts with its own config (every mapping / localization / mission start): give it
        the chosen padding again."""
        while not self._closed.wait(CHECK_PERIOD):
            self._apply()

    @expose("navigation")
    def padding(self, distance: float = -1.0) -> dict:
        """The distance in m the robot keeps from walls and everything else, 0 to 0.3 (default 0.05).

        Nav2 plans and drives as if the robot were this much bigger on every side; explore and the
        missions choose their goals accordingly. It is remembered across restarts. Without distance (or
        negative) it only reports. LightNav-0 does not know it; the collision monitor's stop zone
        (0.20 m ahead) is separate.

        0 = the robot may push things: both stop zones are off, only walls block the way, and it drives
        at 40 % speed near anything. What does not move when pushed counts as a wall from then on. It
        does not stop for people either.
        """
        if distance >= 0:
            self._settings.set("padding", round(min(distance, MAX_PADDING), 3))
            self._adapter.set_padding(self._settings.get("padding"))
        return {"distance": self._settings.get("padding"), "push": self._settings.get("padding") <= 0,
                "nav2": self._apply()}

    @expose("navigation")
    def min_gap(self, width: float = -1.0) -> dict:
        """The narrowest opening in m Nav2 may plan through, 0 (any it fits) to 0.65 (default 0.5). Between
        obstacles closer together, such as the legs of a chair, the map counts as occupied. It is
        remembered across restarts. Without width (or negative) it only reports. LightNav-0 does not know it.
        """
        if width >= 0:
            self._settings.set("min_gap", round(min(width, MAX_MIN_GAP), 2))
            self._adapter.set_min_gap(self._settings.get("min_gap"))
        return {"width": self._settings.get("min_gap")}

    def _style(self) -> dict:
        return {**EXPLORE_STYLE, **(self._settings.get("explore_style") or {})}

    @expose("navigation")
    def explore_style(self, open: int = -1, big: int = -1, views: int = -1, wide: int = -1,
                      straight: int = -1, tables: int = -1) -> dict:
        """How mapping and searches pick where to go next, remembered across restarts. 1 on, 0 off, -1 (or
        left out) unchanged. open: the way with the most room behind it first. big: the biggest openings
        first, else the nearest. views: Map the room also drives to look at floor the camera has not seen
        (a search always does). wide: Nav2 plans through the middle of open space, well away from chairs
        and tables, even when that is longer. straight: as few turns as possible, goals ahead first and
        straighter paths (every turn adds a little error to the map). tables: never under a table: the depth
        camera sees its top's edge with nothing below it, live_map makes that a wall."""
        style = self._style()
        for key, value in (("open", open), ("big", big), ("views", views), ("wide", wide), ("straight", straight),
                           ("tables", tables)):
            if value >= 0:
                style[key] = bool(value)
        self._settings.set("explore_style", style)
        self._adapter.send_text("explore_style", json.dumps(style))
        self._apply()                               # wide: Nav2 at once, not only on the next check
        return style

    @expose("navigation")
    def clearance(self, distance: float = -1.0) -> dict:
        """The old name of padding (the Flutter app uses it)."""
        return self.padding(distance)

    @expose("navigation")
    def vla(self, url: str = "") -> dict:
        """Where LightNav-0 (the VLA) runs: ws://<gpu host>:8051. url "" only reports, "off" forgets it.
        status: OFF (no address), IDLE, RUNNING, ERROR (not reachable), None (the stack does not run)."""
        if url:
            url = "" if url.strip().lower() == "off" else url.strip()
            if url and not URL.match(url):
                raise ValueError("give an address like ws://192.168.1.20:8051")
            self._settings.set("lightnav_url", url)
            self._adapter.send_text("vla_url", url)
        return self.status()["vla"]

    def vla_url(self) -> str:
        return self._settings.get("lightnav_url")

    def status(self) -> dict:
        """For the state stream."""
        url = self.vla_url()
        try:
            status = self._adapter.text("vla_status", max_age=5.0)
        except Unavailable:
            status = None
        try:
            metrics = json.loads(self._adapter.text("vla_metrics", max_age=10.0)) if url else None
        except (Unavailable, ValueError):
            metrics = None
        return {"padding": self._settings.get("padding"), "min_gap": self._settings.get("min_gap"),
                "explore_style": self._style(),
                "vla": {"url": url, "status": status if url else "OFF", "metrics": metrics}}
