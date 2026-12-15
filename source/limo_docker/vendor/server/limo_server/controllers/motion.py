"""Driving by hand, the e-stop and the pause."""
import threading
import time

from ..adapters.base import RobotAdapter
from ..registry import expose

STOP_REPEATS = 3


class MotionGuard:
    """Sends the current velocity at a fixed rate until its deadline, then stops.

    The robot never keeps driving on a stale command: if the client goes quiet
    the command expires. After stopping it publishes zero a few times and then
    stays silent, so other velocity sources (teleop, Nav2 via twist_mux) can take over.
    While held (e-stop) it also calls ``hold`` every period: zero straight to the base.
    """

    def __init__(self, send, rate: float = 20.0, hold=None):
        self._send = send
        self._hold_send = hold
        self._holding = False
        self._period = 1.0 / rate
        self._lock = threading.Lock()
        self._cmd = (0.0, 0.0)
        self._deadline = 0.0
        self._stops_left = 0
        self._closed = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def command(self, linear: float, angular: float, duration: float) -> None:
        with self._lock:
            self._cmd = (linear, angular)
            self._deadline = time.monotonic() + duration
            self._stops_left = STOP_REPEATS
            self._send(linear, angular)

    def stop(self) -> None:
        with self._lock:
            self._deadline = 0.0
            self._stops_left = STOP_REPEATS - 1
            self._send(0.0, 0.0)

    def hold(self, on: bool) -> None:
        with self._lock:
            self._holding = on
            if on:
                self._deadline = 0.0
                self._stops_left = STOP_REPEATS - 1
                self._send(0.0, 0.0)

    @property
    def active(self) -> bool:
        return time.monotonic() < self._deadline

    def _run(self) -> None:
        while not self._closed.wait(self._period):
            with self._lock:
                if time.monotonic() < self._deadline:
                    self._send(*self._cmd)
                elif self._stops_left > 0:
                    self._send(0.0, 0.0)
                    self._stops_left -= 1
                if self._holding and self._hold_send:
                    self._hold_send()

    def close(self) -> None:
        self.stop()
        self._closed.set()
        self._thread.join(timeout=1.0)


class Motion:
    def __init__(self, adapter: RobotAdapter, max_linear: float = 0.5, max_angular: float = 1.0,
                 max_duration: float = 5.0):
        self._adapter = adapter
        self.limits = {"linear": max_linear, "angular": max_angular, "duration": max_duration}
        self.estopped = False
        self.paused = False
        self.on_estop = None            # called when the e-stop goes on
        self._guard = MotionGuard(adapter.set_velocity, hold=adapter.hold_zero)

    def close(self) -> None:
        self._guard.close()

    def state(self) -> dict:
        return {"estop": self.estopped, "paused": self.paused, "driving": self._guard.active,
                "connected": self._adapter.connected}

    def check_free(self) -> None:
        """ValueError while the e-stop is on."""
        if self.estopped:
            raise ValueError("the e-stop is on; release it first with estop(on=false)")

    @expose("motion")
    def drive(self, linear: float = 0.0, angular: float = 0.0, duration: float = 0.5) -> dict:
        """Drive at linear m/s (forward +) and angular rad/s (left +) for duration s, then stop.

        Speeds are clamped to the server limits. Call again before duration ends to keep driving.
        """
        if not duration > 0:
            raise ValueError("duration must be > 0")
        self.check_free()
        v = _clamp(linear, self.limits["linear"])
        w = _clamp(angular, self.limits["angular"])
        d = min(duration, self.limits["duration"])
        self._guard.command(v, w, d)
        return {"linear": v, "angular": w, "duration": d}

    @expose("motion")
    def stop(self) -> dict:
        """Stop the robot now."""
        self._guard.stop()
        return {"stopped": True}

    @expose("safety")
    def estop(self, on: bool = True) -> dict:
        """Emergency stop. on: block every velocity source (gamepad, Nav2, missions, drive), cancel
        the Nav2 goals and the mission, and keep sending zero to the base. on=false releases it.

        Separate from the gamepad e-stop: each one is released only by itself.
        """
        self.estopped = on
        self._guard.hold(on)
        self._adapter.set_estop(on)
        if on and self.on_estop:
            self.on_estop()
        return {"estop": on}

    @expose("safety")
    def pause(self, on: bool = True) -> dict:
        """Pause: hold Nav2, the VLA and recoveries (the robot stops where it is) while drive and the
        gamepad still work. Tests and the mission wait and go on where they were after on=false."""
        self.paused = on
        self._adapter.set_pause(on)
        if on:      # twist_mux holds Nav2 from now on; a few zeros on the teleop input (which the pause
            self._guard.stop()      # lets through) stop the base now instead of after its 0.5 s watchdog
        return {"paused": on}


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))
