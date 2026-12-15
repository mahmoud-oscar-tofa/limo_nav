"""Commands the robot can run, started and stopped by clients: the stack, tests and missions.

Only the jobs in the jobs file can run. A client picks one by name and may fill in the params the
job declares (letters, digits and ``_ . , / -`` only), so it can never run a command of its own.

Jobs file (YAML)::

    watchdog: 3.0               # s, see below; 0 = off
    jobs:
      safety:
        kind: stack             # stack: keeps running (safety, SLAM, Nav2); task: a test or a mission
        doc: twist_mux + collision monitor
        cmd: ros2 launch limo_safety safety.launch.py
        autostart: true         # start together with the server
      localization:
        kind: stack
        cmd:                    # a list: the parts run side by side; when one ends, the rest is stopped
          - ros2 launch limo_mapping localization.launch.py map:=/data/maps/{map}
          - ros2 launch limo_nav2 nav2.launch.py
        params: {map: test_area}   # {map} in cmd; the client may change it
      test_return:
        kind: task
        needs: [localization]   # refused unless these are running
        replaces: []            # stopped first (e.g. a launch file that already includes them);
                                # the autostart ones among them start again when this job ends
        provides: []            # jobs whose work this one does as well: they count as running for
                                # `needs`, and do not start with the server when this one does
        cwd: /data
        cmd: python3 -u /opt/limo/testing/scripts/nav_goals.py return --runs 5

Each part runs as ``bash -c part`` in a process group of its own. halt sends SIGINT to the group
(like Ctrl+C), then SIGTERM after 10 s and SIGKILL after 5 more. (Not ``a & b`` in one part:
bash makes background commands ignore SIGINT.) The output of every job goes into one numbered
log, which ``monitor(since)`` hands out piece by piece.

Watchdog: while a task runs, some client has to call ``monitor`` at least every ``watchdog`` s
(run_irl.py does it twice a second). If none does (laptop crashed, Wi-Fi gone), the server turns
the e-stop on and halts every task: the robot never keeps driving without someone watching.
"""
import os
import re
import signal
import subprocess
import threading
import time
from collections import deque
from dataclasses import dataclass, field

from .registry import expose

KINDS = ("stack", "task")
NAME = re.compile(r"^[a-z][a-z0-9_]*$")
VALUE = re.compile(r"^[A-Za-z0-9_.,/-]{1,200}$")
PLACEHOLDER = re.compile(r"\{([a-z][a-z0-9_]*)\}")
LOG_LINES = 5000          # kept in memory
MAX_LINES_PER_CALL = 500
SIGINT_WAIT, SIGTERM_WAIT = 10.0, 5.0


@dataclass
class JobSpec:
    name: str
    cmd: list                     # one or more commands, run side by side
    kind: str = "task"
    doc: str = ""
    needs: list = field(default_factory=list)
    replaces: list = field(default_factory=list)
    provides: list = field(default_factory=list)
    params: dict = field(default_factory=dict)
    cwd: str = None
    autostart: bool = False

    def __post_init__(self):
        if isinstance(self.cmd, str):
            self.cmd = [self.cmd]

    def commands(self, values: dict) -> list:
        """cmd with {param} filled in; other braces (e.g. bash ${VAR}) stay as they are."""
        return [PLACEHOLDER.sub(lambda m: values.get(m[1], m[0]), c) for c in self.cmd]


def load_jobs(path: str) -> tuple:
    """Read a jobs file: ``({name: JobSpec}, watchdog seconds)``. Raises ValueError on mistakes."""
    import yaml

    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    specs = {}
    for name, raw in (data.get("jobs") or {}).items():
        if not NAME.match(str(name)):
            raise ValueError(f"job name {name!r}: lowercase letters, digits and _ only")
        if not isinstance(raw, dict) or not raw.get("cmd"):
            raise ValueError(f"job {name}: needs a cmd")
        unknown = set(raw) - {f for f in JobSpec.__dataclass_fields__ if f != "name"}
        if unknown:
            raise ValueError(f"job {name}: unknown key(s) {', '.join(sorted(unknown))}")
        spec = JobSpec(name=name, **raw)
        if not all(isinstance(c, str) and c.strip() for c in spec.cmd):
            raise ValueError(f"job {name}: cmd must be a command or a list of commands")
        spec.params = {str(k): str(v) for k, v in (spec.params or {}).items()}
        spec.needs, spec.replaces = list(spec.needs or []), list(spec.replaces or [])
        spec.provides = list(spec.provides or [])
        if spec.kind not in KINDS:
            raise ValueError(f"job {name}: kind must be one of {', '.join(KINDS)}")
        for value in spec.params.values():
            if not VALUE.match(value):
                raise ValueError(f"job {name}: default {value!r} has characters that are not allowed")
        specs[name] = spec
    for spec in specs.values():
        for other in spec.needs + spec.replaces + spec.provides:
            if other not in specs:
                raise ValueError(f"job {spec.name}: no job {other!r} (in needs / replaces / provides)")
    return specs, float(data.get("watchdog", 3.0))


class _Run:
    def __init__(self, procs, params):
        self.procs = procs
        self.params = params
        self.started = time.time()
        self.halted = False       # stopped by halt / watchdog / replaces, not by itself
        self.stopping = False
        self.by = None            # the job it was stopped for (replaces)
        self.codes = []           # exit codes of the parts that ended, in that order
        self.code = None          # the job's exit code once every part has ended

    @property
    def ended(self) -> bool:
        return self.code is not None


class Jobs:
    def __init__(self, specs: dict, state=None, on_lost=None, watchdog: float = 3.0):
        """state(): extra fields for monitor (e-stop, ...); on_lost(): called when the watchdog fires."""
        self._specs = specs
        self._state = state
        self._on_lost = on_lost
        self._watchdog = watchdog
        self._runs = {}
        self._lock = threading.RLock()
        self._log = deque(maxlen=LOG_LINES)     # (number, text)
        self._next = 0
        self._seen = time.monotonic()
        self._closed = threading.Event()
        self._watcher = threading.Thread(target=self._watch, daemon=True)
        self._watcher.start()
        _catch_sigint()
        included = {p for s in specs.values() if s.autostart for p in s.provides}
        for name, spec in specs.items():
            if spec.autostart and name not in included:
                self.run(name)

    # ------------------------------------------------------------------ client functions

    @expose("jobs", readonly=True)
    def jobs(self) -> list:
        """Jobs this robot can run: name, kind, doc, params (defaults), needs, replaces and state."""
        with self._lock:
            return [{"name": s.name, "kind": s.kind, "doc": s.doc, "params": s.params, "needs": s.needs,
                     "replaces": s.replaces, "state": self._state_of(s.name)} for s in self._specs.values()]

    @expose("jobs")
    def run(self, name: str, params: str = "") -> dict:
        """Start a job. params: KEY=VALUE pairs separated by spaces, e.g. "runs=3"; only the job's own."""
        spec = self._spec(name)
        values = dict(spec.params)
        for item in params.split():
            key, sep, value = item.partition("=")
            if not sep or key not in spec.params:
                raise ValueError(f"{name} takes params {', '.join(spec.params) or '(none)'}, got {item!r}")
            if not VALUE.match(value):
                raise ValueError(f"{key}: only letters, digits and _ . , / - are allowed")
            values[key] = value
        with self._lock:
            again = self._running(name)
            if again and self._runs[name].params == values:
                raise ValueError(f"{name} is already running")
            # what a job that is about to be replaced had replaced itself comes back by itself
            back = {n for o in spec.replaces if self._running(o) for n in self._specs[o].replaces
                    if self._specs[n].autostart}
            self._check_needs(spec, also=back)
        if again:                               # other params: start it again with those
            self._halt_and_wait(name, by=name)
        for other in spec.replaces:
            self._halt_and_wait(other, by=name)
        end = time.monotonic() + 10.0
        while self._missing(spec) and time.monotonic() < end:
            time.sleep(0.1)
        self._check_needs(spec)
        commands = spec.commands(values)
        with self._lock:
            if spec.kind == "task":
                self._seen = time.monotonic()   # the watchdog counts from the start
            run = self._runs[name] = _Run([_spawn(c, spec.cwd) for c in commands], values)
            self._add(f"[{name}] started: {' | '.join(commands)}")
        for part in run.procs:
            threading.Thread(target=self._read, args=(name, run, part), daemon=True).start()
        return {"name": name, "params": values, "state": "running"}

    @expose("jobs")
    def halt(self, name: str = "", kind: str = "") -> dict:
        """Stop a job; name "" = every job, or every job of kind ("stack" / "task"). Returns at once."""
        if name:
            self._spec(name)
        if kind and kind not in KINDS:
            raise ValueError(f"kind must be one of {', '.join(KINDS)}")
        names = [n for n, s in self._specs.items() if (not name or n == name) and (not kind or s.kind == kind)]
        return {"halting": [n for n in names if self._stop(n, halted=True)]}

    def watching(self) -> None:
        """Someone is watching (a monitor call, or an app on the state stream): the watchdog rests."""
        self._seen = time.monotonic()

    def states(self) -> dict:
        """The state of every job: idle, running, stopping, stopped, done or failed (code)."""
        with self._lock:
            return {n: self._state_of(n) for n in self._specs}

    @expose("jobs", readonly=True)
    def monitor(self, since: int = 0) -> dict:
        """Log lines numbered since and up, the state of every job and the e-stop.

        Calling it tells the watchdog that someone is watching. Pass the returned next as since.
        """
        self.watching()
        out = self.log(since)
        if self._state:
            out.update(self._state())
        return out

    def log(self, since: int = 0) -> dict:
        with self._lock:
            if since > self._next:
                since = 0           # the server restarted since the client last asked
            lines = [text for n, text in self._log if n >= since]
            first = self._log[0][0] if self._log else self._next
            if since < first and self._log:
                lines.insert(0, f"({first - since} older lines are gone)")
            return {"next": self._next, "lines": lines[-MAX_LINES_PER_CALL:], "jobs": self.states()}

    # ------------------------------------------------------------------ internals

    def close(self) -> None:
        """Halt every job and wait for them (server shutdown)."""
        self._closed.set()
        names = [n for n in self._specs if self._stop(n, halted=True)]
        end = time.monotonic() + SIGINT_WAIT + SIGTERM_WAIT + 1.0
        for n in names:
            for proc in self._runs[n].procs:
                try:
                    proc.wait(timeout=max(0.1, end - time.monotonic()))
                except subprocess.TimeoutExpired:
                    pass

    def _spec(self, name: str) -> JobSpec:
        spec = self._specs.get(name)
        if spec is None:
            raise ValueError(f"no job {name!r}; jobs: {', '.join(self._specs)}")
        return spec

    def _missing(self, spec: JobSpec) -> list:
        """What spec needs and neither runs nor is provided by a running job."""
        with self._lock:
            there = {n for n in self._specs if self._running(n) and not self._runs[n].stopping}
        return [n for n in spec.needs if n not in there and not any(n in self._specs[t].provides for t in there)]

    def _check_needs(self, spec: JobSpec, also=()) -> None:
        missing = [n for n in self._missing(spec) if n not in also]
        if missing:
            raise ValueError(f"{spec.name} needs {', '.join(missing)}: start that first")

    def _gives_back(self, name: str, run: _Run, other: str) -> bool:
        """Should other, which name had replaced, start again now that run (of name) has ended? Not when
        name had to make way for a job that does not go together with other, nor when a job that
        includes other comes back as well."""
        if not self._specs[other].autostart or self._running(other) or self._closed.is_set():
            return False
        if any(self._specs[o].autostart and other in self._specs[o].provides for o in self._specs[name].replaces):
            return False
        return not run.by or (other != run.by and run.by != name and other not in self._specs[run.by].replaces
                              and run.by not in self._specs[other].replaces)

    def _running(self, name: str) -> bool:
        run = self._runs.get(name)
        return run is not None and not run.ended

    def _state_of(self, name: str) -> str:
        run = self._runs.get(name)
        if run is None:
            return "idle"
        if not run.ended:
            return "stopping" if run.stopping else "running"
        if run.halted:
            return "stopped"
        return "done" if run.code == 0 else f"failed ({run.code})"

    def _add(self, text: str) -> None:
        with self._lock:
            self._log.append((self._next, f"{time.strftime('%H:%M:%S')} {text}"))
            self._next += 1

    def _read(self, name: str, run: _Run, proc: subprocess.Popen) -> None:
        for line in proc.stdout:
            line = line.rstrip()
            if line:
                self._add(f"[{name}] {line}")
        code = proc.wait()
        with self._lock:
            run.codes.append(code)
            if len(run.codes) < len(run.procs):
                if not run.stopping:     # one part ended by itself: the job is incomplete, end it
                    self._add(f"[{name}] a part ended with code {code}: stopping the rest")
                    self._stop(name, halted=False)
                return
            # every part has ended; the job's code is that of the part that ended first
            run.code = 0 if run.halted else run.codes[0]
            self._add(f"[{name}] " + ("stopped" if run.halted else f"ended with code {run.code}"))
        for other in self._specs[name].replaces:   # give back what this job had replaced
            if self._gives_back(name, run, other):
                try:
                    self.run(other)
                except ValueError as e:
                    self._add(f"[{other}] could not restart: {e}")

    def _stop(self, name: str, halted: bool, by: str = None) -> bool:
        with self._lock:
            run = self._runs.get(name)
            if run is None or run.ended or run.stopping:
                return False
            run.stopping = True
            run.halted, run.by = halted, by
            if halted:
                self._add(f"[{name}] stopping")
        for proc in run.procs:
            threading.Thread(target=_terminate, args=(proc,), daemon=True).start()
        return True

    def _halt_and_wait(self, name: str, by: str = None) -> None:
        self._stop(name, halted=True, by=by)
        run = self._runs.get(name)
        if run is not None:
            end = time.monotonic() + SIGINT_WAIT + SIGTERM_WAIT + 1.0
            for proc in run.procs:
                try:
                    proc.wait(timeout=max(0.1, end - time.monotonic()))
                except subprocess.TimeoutExpired:
                    pass

    def _watch(self) -> None:
        while not self._closed.wait(0.25):
            if self._watchdog <= 0:
                continue
            with self._lock:
                tasks = [n for n, s in self._specs.items()
                         if s.kind == "task" and self._running(n) and not self._runs[n].stopping]
            quiet = time.monotonic() - self._seen
            if tasks and quiet > self._watchdog:
                self._add(f"[watchdog] no client for {quiet:.1f} s: e-stop on, halting {', '.join(tasks)}")
                if self._on_lost:
                    try:
                        self._on_lost()
                    except Exception as e:  # noqa: BLE001 - the halt below must still happen
                        self._add(f"[watchdog] e-stop failed: {e}")
                for n in tasks:
                    self._stop(n, halted=True)


def _catch_sigint() -> None:
    """A server started in the background (``&``, nohup) ignores SIGINT, and its jobs would inherit
    that: halt could not stop them with SIGINT. A handled signal goes back to default in a child."""
    try:
        if signal.getsignal(signal.SIGINT) == signal.SIG_IGN:
            signal.signal(signal.SIGINT, signal.default_int_handler)
    except ValueError:
        pass  # not the main thread (tests): leave it


def _spawn(cmd: str, cwd: str) -> subprocess.Popen:
    env = {**os.environ, "PYTHONUNBUFFERED": "1", "RCUTILS_COLORIZED_OUTPUT": "0"}
    if cwd:
        os.makedirs(cwd, exist_ok=True)
    posix = os.name == "posix"
    return subprocess.Popen(["bash", "-c", cmd] if posix else cmd, shell=not posix, cwd=cwd, env=env,
                            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, encoding="utf-8", errors="replace", bufsize=1,
                            start_new_session=posix)


def _terminate(proc: subprocess.Popen) -> None:
    """SIGINT to the part's process group (like Ctrl+C), then SIGTERM, then SIGKILL."""
    steps = ((signal.SIGINT, SIGINT_WAIT), (signal.SIGTERM, SIGTERM_WAIT), (getattr(signal, "SIGKILL", None), 0))
    for sig, wait in steps:
        try:
            if os.name == "posix":
                os.killpg(proc.pid, sig)
            else:
                proc.kill()           # Windows (tests only): no process groups to signal
        except (ProcessLookupError, PermissionError, OSError):
            return
        try:
            proc.wait(timeout=wait)
            return
        except subprocess.TimeoutExpired:
            continue
