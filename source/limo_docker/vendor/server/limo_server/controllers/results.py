"""The runs the robot recorded (limo_mapping.runlog): mapping, finding an object, leading someone to it."""
import json
import os
import re

from ..registry import expose

NAME = re.compile(r"^[0-9]{8}_[0-9]{6}_[a-z]+\.json$")


def folder() -> str:
    """$LIMO_DATA/results/runs (the simulation), else next to the settings file (the robot: /data)."""
    data = os.environ.get("LIMO_DATA") or os.path.dirname(os.environ.get("LIMO_SETTINGS") or "/data/settings.json")
    return os.path.join(data, "results", "runs")


class Results:
    def __init__(self, where: str = None):
        self._folder = where or folder()

    def _read(self, name: str) -> dict:
        with open(os.path.join(self._folder, name), encoding="utf-8") as f:
            return json.load(f)

    @expose("results", readonly=True)
    def runs(self) -> list:
        """Every recorded run, newest first, without its samples: name, kind (mapping, find, lead, goto),
        target, start, duration_s, result, reason, distance_m, extra."""
        try:
            names = sorted((n for n in os.listdir(self._folder) if NAME.match(n)), reverse=True)
        except OSError:
            return []
        out = []
        for name in names:
            try:
                d = self._read(name)
            except (OSError, ValueError):
                continue
            d.pop("samples", None)
            out.append({"name": name, **d})
        return out

    @expose("results", readonly=True)
    def run(self, name: str) -> dict:
        """One run with its samples ([t, x, y, value]) and events ([t, state])."""
        if not NAME.match(name):
            raise ValueError("no such run")
        try:
            return {"name": name, **self._read(name)}
        except OSError:
            raise ValueError("no such run") from None
