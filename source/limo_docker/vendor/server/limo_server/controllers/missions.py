"""Missions in words: find something and come back, go to something that was found."""
import json
import math
import threading
import time
import uuid

from ..adapters.base import RobotAdapter
from ..registry import Unavailable, expose
from ..targets import describe, intent, target_class

OPEN = ("IDLE", "ARRIVED", "FAILED")        # mission control takes a new command
STARTING = (None, "STARTING")               # not there yet: a command waits until it is
START_TIMEOUT = 240.0                       # s for SLAM, Nav2 and mission control to come up


class Missions:
    def __init__(self, adapter: RobotAdapter, motion, navigation, maps):
        self._adapter = adapter
        self._motion = motion
        self._navigation = navigation
        self._maps = maps
        self.jobs = None                    # jobs.Jobs, or None: then nothing can be started from here
        self._lock = threading.Lock()
        self._pending = None                # {"text"}: the command waiting for the robot to start up
        self._problem = None                # why the last one was never sent
        self._asked = None                  # key of the path asked for with plan()
        self._driving_since = None          # the robot drives on its own since then; paths from before are old

    # -------------------------------------------------- what runs

    def _state(self):
        """Mission control's state, or None while it does not run (it says so every second)."""
        try:
            return self._adapter.text("mission_state", max_age=3.0)
        except Unavailable:
            return None

    def forget_pending(self) -> None:
        with self._lock:
            self._pending = None

    def _send(self, key: str, text: str, said: str) -> dict:
        """Give mission control a command; when it does not run yet, start what is missing and send the
        command once it is there."""
        self._motion.check_free()
        self._problem = self._asked = None
        state = self._state()
        if state not in STARTING:
            if state not in OPEN:
                raise ValueError(f"busy ({state}): cancel that first")
            self._halt_explore()
            self._adapter.send_text(key, text)
            return {"sent": said, "starting": False}
        if self.jobs is None:
            raise Unavailable("mission control does not run")
        pending = {"text": said}
        with self._lock:
            if self._pending:
                raise ValueError(f'still starting for "{self._pending["text"]}": cancel that first')
            self._pending = pending
        threading.Thread(target=self._start_and_send, args=(pending, key, text), daemon=True).start()
        return {"sent": said, "starting": True}

    def _halt_explore(self) -> None:
        """explore (or collect_point) and a mission would send Nav2 goals against each other."""
        for name in self._driving_jobs():
            self.jobs.halt(name)

    def _driving_jobs(self) -> list:
        """The running jobs that send Nav2 goals themselves."""
        states = self.jobs.states() if self.jobs else {}
        return [n for n in ("explore", "collect_point") if states.get(n) == "running"]

    def _start_and_send(self, pending: dict, key: str, text: str) -> None:
        try:
            running = {n for n, s in self.jobs.states().items() if s == "running"}
            if running & {"mapping", "localization"}:
                self._halt_explore()
                if "brain" not in running:
                    self.jobs.run("brain")          # only what missions need, on top of the map that is there
                if "objects" not in running:
                    self.jobs.run("objects")
            elif not running & {"robot", "mission"}:
                self.jobs.run("robot", "map=new")   # no map yet: the mission maps while it searches
            end = time.monotonic() + START_TIMEOUT
            while self._state() not in OPEN:
                if self._pending is not pending:
                    return                          # cancelled meanwhile
                if time.monotonic() > end:
                    raise ValueError(f"the robot's software did not start within {START_TIMEOUT:.0f} s: see the log")
                time.sleep(0.5)
            time.sleep(1.0)                         # its subscriptions need a moment to find this publisher
            if self._pending is pending and not self._motion.estopped:
                self._adapter.send_text(key, text)
        except (ValueError, Unavailable) as e:
            self._problem = str(e)
        finally:
            with self._lock:
                if self._pending is pending:
                    self._pending = None

    # -------------------------------------------------- client functions

    @expose("mission", readonly=True)
    def mission(self) -> dict:
        """Mission state (STARTING, IDLE: ready, COMMAND, SEARCH, ..., ARRIVED, FAILED), what the last command
        was about (objective: {kind: find, goto or home, target, color}), how the last mission ended
        (result; FOUND: tagged on the map and back at the start), where go_home drives to (home: x, y, yaw on
        the map), the command that waits for the robot to start up (starting) and why one was not sent
        (problem). None for what is not running. heard is always None: there is no speech recognition any more
        (kept for the app, which shows it)."""
        pending = self._pending
        out = {"state": self._state(), "starting": pending["text"] if pending else None, "problem": self._problem,
               "heard": None}
        for key, name in (("objective", "objective"), ("home", "home"), ("result", "mission_result")):
            try:
                out[key] = json.loads(self._adapter.text(name))
            except (Unavailable, ValueError):
                out[key] = None
        return out

    @expose("mission")
    def command(self, text: str, vla: bool = False) -> dict:
        """What you want, in words. "find the red backpack": look for the first object that fits, tag it
        on the map, come back here. "go to the red backpack": drive to one on the map. "take me to the
        chair": find it, come back to you and lead you there at walking pace. "stop": cancel.
        Works without a map: the robot then maps while it looks. vla: LightNav-0 does the looking."""
        what = intent(text)
        if what == "stop":
            return self.cancel()
        if what == "lead":
            return self.find(text, vla, home=False, lead=True)
        return self.go_to(text) if what == "goto" else self.find(text, vla)

    @expose("mission")
    def find(self, target: str, vla: bool = False, home: bool = True, lead: bool = False,
             revisit: bool = False) -> dict:
        """Find the first object that fits target ("chair", "the red backpack"), tag it on the map and
        return to where the robot is now. Everything that is needed starts by itself; a map is not needed.

        Ones on the map already are checked first. Words the detector has no class for need the VLA;
        vla=true lets LightNav-0 look in any case. home=false: end next to the object instead.
        lead=true: once found, back to the person (who stays where the command was given) and lead them
        there at walking pace, waiting whenever they fall behind.
        revisit=true: after coming back, drive to it again and park with the front about 5 cm from it.
        """
        d = describe(target)
        if not d["known"] and not self._navigation.vla_url():
            target_class(target)             # raises with suggestions
        payload = {"class": d["class"], "color": d["color"], "home": home and not lead, "vla": vla, "guide": lead,
                   "revisit": revisit and not lead}
        said = f'take me to {d["name"]}' if lead else f'find {d["name"]}'
        return {**self._send("find", json.dumps(payload), said),
                "class": d["class"], "color": d["color"], "vla": vla or not d["known"], "lead": lead,
                "revisit": revisit and not lead}

    @expose("mission")
    def go_to(self, target: str) -> dict:
        """Drive to the nearest object on the map that fits target ("the red backpack"), LightNav-0 for
        the last metres (Nav2 without it)."""
        try:
            objects = [o for o in self._adapter.objects()["objects"] if o.get("sure", True)]
        except Unavailable:
            objects = []
        d = describe(target, {o["class_id"] for o in objects})
        if not any(o["class_id"] == d["class"] for o in objects):
            raise ValueError(f'no {d["class"]} on the map yet: say "find the {d["name"]}" first')
        return self._send("goto", json.dumps({"class": d["class"], "color": d["color"]}), f'go to {d["name"]}')

    @expose("mission")
    def goto(self, object_id: str, vla: bool = False) -> dict:
        """Drive next to an object of objects(), as close as is safe, facing it. LightNav-0 drives the
        last metres; Nav2 when it does not answer. vla=true: LightNav-0 drives the whole way (Nav2 takes
        over when it does not answer or gets stuck)."""
        goal = self._with_vla(self._object_goal(object_id), vla)
        return self._send("goto", json.dumps(goal), f"go to {goal['id']}")

    @expose("mission")
    def goto_point(self, x: float, y: float, vla: bool = False) -> dict:
        """Drive next to the point x, y (m, map frame), as close as is safe, facing it. vla: see goto."""
        return self._send("goto", json.dumps(self._with_vla(self._point_goal(x, y), vla)), f"go to ({x:.2f}, {y:.2f})")

    def _with_vla(self, goal: dict, vla: bool) -> dict:
        if vla and not self._navigation.vla_url():
            raise ValueError("the VLA is not set up: set its address under Driving first")
        return {**goal, "vla": True} if vla else goal

    @expose("mission")
    def go_home(self) -> dict:
        """Drive back to the start: where the robot was when this map began (on a saved map: where it first
        found itself)."""
        return self._send("home", "{}", "go back to the start")

    @expose("mission")
    def set_home(self) -> dict:
        """The start (where Back to start and find go back to) is where the robot is now. The map stays."""
        state = self._state()
        if state not in OPEN:
            raise ValueError(f"busy ({state}): cancel that first" if state else "mission control does not run")
        self._adapter.send_text("set_home", "{}")
        return {"home": "here"}

    def _object_goal(self, object_id: str) -> dict:
        found = [o for o in self._adapter.objects()["objects"]
                 if str(o["id"]) == str(object_id) and o.get("sure", True)]
        if not found:
            raise ValueError(f"no object {object_id!r} on the map")
        o = found[0]
        return {"id": str(o["id"]), "class": o["class_id"], "color": o.get("color") or "", "x": o["x"], "y": o["y"],
                "z": o.get("z"), "size": o.get("size") or 0.2}

    @staticmethod
    def _point_goal(x: float, y: float) -> dict:
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("x and y must be numbers")
        return {"x": x, "y": y}

    # -------------------------------------------------- the path

    @expose("mission")
    def plan(self, object_id: str) -> dict:
        """The path goto(object_id) would take from where the robot is now; nothing moves. Returns its key;
        the path follows in the state stream as route, or ask route()."""
        return self._plan(self._object_goal(object_id))

    @expose("mission")
    def plan_point(self, x: float, y: float) -> dict:
        """The path goto_point(x, y) would take from where the robot is now. See plan."""
        return self._plan(self._point_goal(x, y))

    def _plan(self, goal: dict) -> dict:
        state = self._state()
        if state in STARTING:
            raise Unavailable("the robot is still starting up")
        if state not in OPEN:
            raise ValueError("it is busy: the path can be worked out when it is done, or cancel that first")
        self._asked = key = uuid.uuid4().hex
        self._adapter.send_text("preview", json.dumps({**goal, "key": key}))
        return {"key": key}

    @expose("mission", readonly=True)
    def route(self) -> dict:
        """The path on the map. While the robot drives on its own: live true and points [[x, y]] (m, map frame)
        of the way it is taking. Else the one asked for with plan: key, and points and length (m), or
        error, or pending true until it is there. None for no path."""
        state = self._state()
        driving = (state not in STARTING and state not in OPEN) or \
            bool(self._driving_jobs())
        if driving:
            self._driving_since = self._driving_since or time.monotonic()
            try:
                r = self._adapter.route()
            except Unavailable:
                return None
            return {"live": True, "points": r["points"]} if r["received"] >= self._driving_since - 1.0 else None
        self._driving_since = None
        asked = self._asked
        if asked is None:
            return None
        try:
            answer = json.loads(self._adapter.text("path"))
        except (Unavailable, ValueError):
            answer = {}
        return {"live": False, **answer} if answer.get("key") == asked else {"live": False, "key": asked, "pending": True}

    @expose("map")
    def open_map(self, name: str = "new") -> dict:
        """Change to the saved map name (with its objects), or "new": an empty one. Nothing restarts.
        What was mapped and not saved is gone. 503 when the running stack cannot do it (the job
        localization, or nothing runs): start the job robot with map=<name> instead."""
        if name != "new" and name not in {m["name"] for m in self._maps.maps()["maps"]}:
            raise ValueError(f"no map {name!r}")
        state = self._state()
        if state not in STARTING and state not in OPEN:
            raise ValueError(f"busy ({state}): cancel that first")
        self._halt_explore()
        self._adapter.open_map("" if name == "new" else self._maps.path(name))
        return {"map": name}

    @expose("mission", readonly=True)
    def target(self, text: str) -> dict:
        """What typed words mean ("the black box" -> class suitcase, color black), without starting
        anything; 422 with suggestions for words that name nothing the detector knows."""
        return {"class": target_class(text), "color": describe(text)["color"]}


    @expose("mission")
    def cancel(self) -> dict:
        """Cancel the running mission (the robot stops; Nav2 goals are cancelled)."""
        self.forget_pending()
        self._adapter.cancel_mission()
        return {"cancelled": True}
