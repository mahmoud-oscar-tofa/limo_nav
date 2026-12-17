"""The map being built or used, the saved maps, and whether the robot knows where it is on it."""
import base64
import json
import os
import threading
import zlib

from ..adapters.base import RobotAdapter
from ..registry import Unavailable, expose

MAP_FILES = (".posegraph", ".raw.npz", ".pgm")      # any of them makes a saved map


class Maps:
    def __init__(self, adapter: RobotAdapter):
        self._adapter = adapter
        self._packed = {}               # layer -> (version, compressed cells): packed once for every client
        self._lock = threading.Lock()

    def packed(self, since: int = 0, layer: str = "map"):
        """(description, zlib-compressed cells) of the map (layer map or obstacles), or None while it is
        still version since."""
        g = self._adapter.grid(layer)
        if since and since == g["version"]:
            return None
        with self._lock:
            if self._packed.get(layer, (None,))[0] != g["version"]:
                self._packed[layer] = (g["version"], zlib.compress(g["cells"], 3))
            return {k: v for k, v in g.items() if k != "cells"}, self._packed[layer][1]

    @expose("map", readonly=True)
    def map(self, since: int = 0) -> dict:
        """The current map, walls only (no furniture). Pass the version you have as since: while it is
        the same, only {"version", "unchanged": true} comes back. cells: zlib + base64 of one byte per
        cell, row by row from (origin_x, origin_y): 0-100 occupied percentage, 255 unknown. (GET /map
        gives the same without base64.)"""
        got = self.packed(since)
        if got is None:
            return {"version": since, "unchanged": True}
        return {**got[0], "cells": base64.b64encode(got[1]).decode()}

    @expose("map", readonly=True)
    def walls(self) -> dict:
        """Always empty: the map (map()) consists of the points the LiDAR measured, no lines are made of
        them. Still here for the Android app, which draws these on top of the map."""
        return {"frame": "map", "walls": []}

    @staticmethod
    def path(name: str = "") -> str:
        """The folder of the saved maps, or the map name in it (no extension)."""
        return os.path.join(os.environ.get("LIMO_DATA", "/data"), "maps", name)

    @expose("map", readonly=True)
    def maps(self) -> dict:
        """Saved maps (save_map, join_maps): maps [{name, saved (unix time), objects (count), kind}],
        newest first. kind graph: made in one go; grid: joined from several."""
        folder = self.path()
        found = {}
        for f in os.listdir(folder) if os.path.isdir(folder) else []:
            for ending in MAP_FILES:
                if f.endswith(ending):
                    m = found.setdefault(f[: -len(ending)], {"saved": 0.0, "kind": "grid"})
                    m["saved"] = max(m["saved"], os.path.getmtime(os.path.join(folder, f)))
                    if ending == ".posegraph":
                        m["kind"] = "graph"
        out = []
        for name, m in found.items():
            objects = 0
            try:
                with open(os.path.join(folder, name + ".objects.yaml"), encoding="utf-8") as y:
                    objects = sum(1 for line in y if line.lstrip().startswith("- "))
            except OSError:
                pass
            out.append({"name": name, "objects": objects, **m})
        out.sort(key=lambda m: -m["saved"])
        return {"maps": out}

    @expose("map", readonly=True)
    def localization(self) -> dict:
        """Whether the robot knows where it is: state (searching, turning, localized, lost, ambiguous;
        separate: mapping a part that is not joined to the map yet), score, corrections so far and a
        text. The pose is checked against the map all the time and corrected when it does not fit."""
        return json.loads(self._adapter.text("localization"))

    @expose("map")
    def moved(self) -> dict:
        """I picked the robot up and put it down somewhere else: look up where it is now. It usually
        notices by itself; this is for when it did not."""
        return {"text": self._adapter.moved_by_hand()}

    @expose("map")
    def clear_marks(self) -> dict:
        """Forget the walls the robot marked where it bumped into something, the trouble zones (where it got
        stuck: it never plans into them) and what only the depth camera saw. For when they are wrong."""
        return {"text": self._adapter.clear_marks()}

    def status(self) -> dict:
        """For the state stream."""
        out = {"localization": None, "sessions": None, "map_version": None, "obstacles_version": None}
        for key in ("localization", "sessions"):
            try:
                out[key] = json.loads(self._adapter.text(key))
            except (Unavailable, ValueError):
                pass
        for key, layer in (("map_version", "map"), ("obstacles_version", "obstacles")):
            try:
                out[key] = self._adapter.grid(layer)["version"]
            except Unavailable:
                pass
        return out
