"""What the operator set in the app and the robot should still know after a restart: one JSON file."""
import json
import os
import threading


class Settings:
    def __init__(self, path: str = None, **defaults):
        """path: the file (None: only in memory, e.g. in tests)."""
        self._path = path
        self._lock = threading.Lock()
        self._values = dict(defaults)
        self._saved = {}                    # only what was set here: the defaults may change (.env)
        if path:
            try:
                with open(path, encoding="utf-8") as f:
                    saved = json.load(f)
                self._saved = {k: v for k, v in saved.items() if k in defaults}
                self._values.update(self._saved)
            except (OSError, ValueError, AttributeError):
                pass                        # no file yet, or not ours: the defaults

    def get(self, key: str):
        return self._values[key]

    def set(self, key: str, value) -> None:
        with self._lock:
            if self._values.get(key) == value:
                return
            self._values[key] = self._saved[key] = value
            if self._path:
                os.makedirs(os.path.dirname(self._path) or ".", exist_ok=True)
                tmp = self._path + ".tmp"
                with open(tmp, "w", encoding="utf-8") as f:
                    json.dump(self._saved, f, indent=1)
                os.replace(tmp, self._path)     # never a half-written file
