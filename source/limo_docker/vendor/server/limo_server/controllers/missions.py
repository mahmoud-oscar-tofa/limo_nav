"""Missions in words: find something and come back, go to something that was found."""
import json
import math
import threading
import time

from ..adapters.base import RobotAdapter
from ..registry import Unavailable, expose
from ..targets import describe, intent, target_class

OPEN = ("IDLE", "ARRIVED", "FAILED")        # mission control takes a new command
START_TIMEOUT = 120.0                       # s for SLAM, Nav2 and mission control to come up


class Missions:
    def __init__(self, adapter: RobotAdapter, motion, navigation):
        self._adapter = adapter
        self._motion = motion
        self._navigation = navigation
        self.jobs = None                    # jobs.Jobs, or None: then nothing can be started from here
        self._lock = threading.Lock()
        self._pending = None                # {"text"}: the command waiting for the robot to start up
        self._problem = None                # why the last one was never sent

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
        self._problem = None
        state = self._state()
        if state is not None:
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
        """explore and a mission would send Nav2 goals against each other."""
        if self.jobs and self.jobs.states().get("explore") == "running":
            self.jobs.halt("explore")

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
        """Mission state (IDLE, COMMAND, SEARCH, ..., ARRIVED, FAILED), how the last mission ended
        (result; FOUND: tagged on the map and back at the start), the last spoken command (heard), the
        command that waits for the robot to start up (starting) and why one was not sent (problem).
        None for what is not running."""
        pending = self._pending
        out = {"state": self._state(), "starting": pending["text"] if pending else None, "problem": self._problem}
        for key, name in (("result", "mission_result"), ("heard", "heard")):
            try:
                out[key] = json.loads(self._adapter.text(name))
            except (Unavailable, ValueError):
                out[key] = None
        return out

    @expose("mission")
    def command(self, text: str, vla: bool = False) -> dict:
        """What you want, in words. "find the red backpack": look for the first object that fits, tag it
        on the map, come back here. "go to the red backpack": drive to one on the map. "stop": cancel.
        Works without a map: the robot then maps while it looks. vla: LightNav-0 does the looking."""
        what = intent(text)
        if what == "stop":
            return self.cancel()
        return self.go_to(text) if what == "goto" else self.find(text, vla)

    @expose("mission")
    def find(self, target: str, vla: bool = False, home: bool = True) -> dict:
        """Find the first object that fits target ("chair", "the red backpack"), tag it on the map and
        return to where the robot is now. Everything that is needed starts by itself; a map is not needed.

        Ones on the map already are checked first. Words the detector has no class for need the VLA;
        vla=true lets LightNav-0 look in any case. home=false: end next to the object instead.
        """
        d = describe(target)
        if not d["known"] and not self._navigation.vla_url():
            target_class(target)             # raises with suggestions
        payload = {"class": d["class"], "color": d["color"], "home": home, "vla": vla}
        return {**self._send("find", json.dumps(payload), f'find {d["name"]}'),
                "class": d["class"], "color": d["color"], "vla": vla or not d["known"]}

    @expose("mission")
    def go_to(self, target: str) -> dict:
        """Drive to the nearest object on the map that fits target ("the red backpack"), LightNav-0 for
        the last metres (Nav2 without it)."""
        try:
            objects = self._adapter.objects()["objects"]
        except Unavailable:
            objects = []
        d = describe(target, {o["class_id"] for o in objects})
        if not any(o["class_id"] == d["class"] for o in objects):
            raise ValueError(f'no {d["class"]} on the map yet: say "find the {d["name"]}" first')
        return self._send("goto", json.dumps({"class": d["class"], "color": d["color"]}), f'go to {d["name"]}')

    @expose("mission")
    def goto(self, object_id: str) -> dict:
        """Drive next to an object of objects(), as close as is safe, facing it. LightNav-0 drives the
        last metres; Nav2 when it does not answer."""
        found = [o for o in self._adapter.objects()["objects"] if str(o["id"]) == str(object_id)]
        if not found:
            raise ValueError(f"no object {object_id!r} on the map")
        o = found[0]
        goal = {"id": str(o["id"]), "class": o["class_id"], "color": o.get("color") or "", "x": o["x"], "y": o["y"],
                "z": o.get("z"), "size": o.get("size") or 0.2}
        return self._send("goto", json.dumps(goal), f"go to {o['id']}")

    @expose("mission")
    def goto_point(self, x: float, y: float) -> dict:
        """Drive next to the point x, y (m, map frame), as close as is safe, facing it."""
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("x and y must be numbers")
        return self._send("goto", json.dumps({"x": x, "y": y}), f"go to ({x:.2f}, {y:.2f})")

    @expose("mission", readonly=True)
    def target(self, text: str) -> dict:
        """What typed words mean ("the black box" -> class suitcase, color black), without starting
        anything; 422 with suggestions for words that name nothing the detector knows."""
        return {"class": target_class(text), "color": describe(text)["color"]}

    @expose("mission")
    def say(self, text: str) -> dict:
        """A typed command for the speech node, handled like a spoken one ("find the chair")."""
        self._adapter.send_text("speech", text)
        return {"sent": text}

    @expose("mission")
    def cancel(self) -> dict:
        """Cancel the running mission (the robot stops; Nav2 goals are cancelled)."""
        self.forget_pending()
        self._adapter.cancel_mission()
        return {"cancelled": True}
