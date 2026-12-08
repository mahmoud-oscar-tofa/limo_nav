"""E-stop, jobs and watchdog, discovery: with the mock backend and harmless python commands as jobs."""
import os
import shlex
import subprocess
import sys
import time

import pytest
from fastapi.testclient import TestClient

from limo_server import discovery
from limo_server.api import create_app
from limo_server.backends.mock import MockBackend
from limo_server.funcs import LimoFuncs
from limo_server.jobs import Jobs, JobSpec, load_jobs
from limo_server.registry import Registry


def py(code: str) -> str:
    """A shell command that runs this python code."""
    argv = [sys.executable, "-u", "-c", code]
    return shlex.join(argv) if os.name == "posix" else subprocess.list2cmdline(argv)


TICKER = py("import time\nfor i in range(1000):\n    print('tick', i, flush=True)\n    time.sleep(0.05)")


def make(specs, watchdog=0.0):
    backend = MockBackend()
    funcs = LimoFuncs(backend)
    jobs = Jobs({s.name: s for s in specs}, state=funcs.state, on_lost=lambda: funcs.estop(True), watchdog=watchdog)

    def close():
        jobs.close()
        funcs.close()

    app = create_app(Registry(funcs, jobs), on_shutdown=close, public=lambda: {"name": "test", **funcs.state()})
    return TestClient(app), backend


def call(client, func, status=200, **kwargs):
    r = client.post(f"/call/{func}", json=kwargs)
    assert r.status_code == status, r.text
    return r.json().get("result", r.json())


def wait_for(check, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if check():
            return True
        time.sleep(0.05)
    return False


def all_lines(client):
    return call(client, "monitor")["lines"]


# ---------------------------------------------------------------- e-stop

def test_estop_blocks_drive_until_released():
    client, backend = make([])
    with client:
        call(client, "drive", linear=0.3, duration=5)
        assert call(client, "estop") == {"estop": True}
        assert backend.estop is True
        time.sleep(0.1)
        assert call(client, "odom")["linear"] == 0.0           # stopped at once
        assert "e-stop is on" in call(client, "drive", status=422, linear=0.3)["detail"]
        assert client.get("/health").json()["estop"] is True   # visible without a token
        call(client, "estop", on=False)
        assert call(client, "drive", linear=0.3, duration=0.2)["linear"] == 0.3


def test_stop_page_is_served():
    client, _ = make([])
    with client:
        r = client.get("/stop")
        assert r.status_code == 200 and "/call/estop" in r.text


# ---------------------------------------------------------------- jobs

def test_job_runs_logs_and_halts():
    client, _ = make([JobSpec("ticker", TICKER, kind="stack")])
    with client:
        assert call(client, "jobs")[0]["state"] == "idle"
        call(client, "run", name="ticker")
        assert wait_for(lambda: any("tick 3" in line for line in all_lines(client)))
        first = call(client, "monitor")
        later = call(client, "monitor", since=first["next"])
        assert all(line not in first["lines"] for line in later["lines"])   # only new lines
        assert "already running" in call(client, "run", status=422, name="ticker")["detail"]
        assert call(client, "halt", name="ticker") == {"halting": ["ticker"]}
        assert wait_for(lambda: call(client, "monitor")["jobs"]["ticker"] == "stopped")


def test_job_ends_by_itself_with_its_code():
    client, _ = make([JobSpec("ok", py("print('hi')")), JobSpec("bad", py("import sys; sys.exit(3)"))])
    with client:
        call(client, "run", name="ok")
        call(client, "run", name="bad")
        assert wait_for(lambda: call(client, "monitor")["jobs"] == {"ok": "done", "bad": "failed (3)"})
        assert any(line.endswith("[ok] hi") for line in all_lines(client))


def test_params_are_checked_and_filled_in():
    echo = JobSpec("echo", py("import sys; print('got', sys.argv[1])") + " {what}", params={"what": "bottle"})
    client, _ = make([echo])
    with client:
        call(client, "run", name="echo", params="what=cup")
        assert wait_for(lambda: any(line.endswith("got cup") for line in all_lines(client)))
        for bad in ("what=cup;reboot", "what=$(id)", "what=a b", "other=1"):
            assert call(client, "run", status=422, name="echo", params=bad)
        assert call(client, "run", status=422, name="nope")


def test_needs_and_replaces():
    specs = [JobSpec("safety", TICKER, kind="stack"), JobSpec("test", TICKER, needs=["safety"]),
             JobSpec("mission", TICKER, replaces=["safety"])]
    client, _ = make(specs)
    with client:
        assert "needs safety" in call(client, "run", status=422, name="test")["detail"]
        call(client, "run", name="safety")
        call(client, "run", name="test")
        call(client, "halt", name="test")
        call(client, "run", name="mission")   # stops safety first
        states = call(client, "monitor")["jobs"]
        assert states["safety"] == "stopped" and states["mission"] == "running"
        call(client, "halt", name="mission")  # safety is not autostart: stays stopped
        assert wait_for(lambda: call(client, "monitor")["jobs"]["mission"] == "stopped")
        time.sleep(0.2)
        assert call(client, "monitor")["jobs"]["safety"] == "stopped"


def test_autostart_jobs_come_back_after_the_job_that_replaced_them():
    specs = [JobSpec("safety", TICKER, kind="stack", autostart=True),
             JobSpec("mission", py("import time; time.sleep(0.3)"), replaces=["safety"])]
    client, _ = make(specs)
    with client:
        assert call(client, "monitor")["jobs"]["safety"] == "running"
        call(client, "run", name="mission")
        assert call(client, "monitor")["jobs"]["safety"] == "stopped"
        assert wait_for(lambda: call(client, "monitor")["jobs"] == {"safety": "running", "mission": "done"})


def test_parts_stop_together_and_quickly():
    client, _ = make([JobSpec("two", [TICKER, TICKER], kind="stack"),
                      JobSpec("short", [TICKER, py("print('bye')")], kind="stack")])
    with client:
        call(client, "run", name="two")
        assert wait_for(lambda: sum("tick 2" in line for line in all_lines(client)) == 2)
        start = time.monotonic()
        call(client, "halt", name="two")
        assert wait_for(lambda: call(client, "monitor")["jobs"]["two"] == "stopped")
        assert time.monotonic() - start < 3.0           # SIGINT reached both parts
        call(client, "run", name="short")               # one part ends by itself: the other is stopped
        assert wait_for(lambda: call(client, "monitor")["jobs"]["short"] == "done")
        assert any("a part ended with code 0: stopping the rest" in line for line in all_lines(client))


def test_halt_by_kind():
    client, _ = make([JobSpec("stack", TICKER, kind="stack"), JobSpec("task", TICKER, kind="task")])
    with client:
        call(client, "run", name="stack")
        call(client, "run", name="task")
        assert call(client, "halt", kind="task") == {"halting": ["task"]}
        assert call(client, "monitor")["jobs"]["stack"] == "running"


def test_watchdog_stops_tasks_and_estops_when_nobody_watches():
    client, backend = make([JobSpec("stack", TICKER, kind="stack"), JobSpec("task", TICKER, kind="task")],
                           watchdog=0.6)
    with client:
        call(client, "run", name="stack")
        call(client, "run", name="task")
        for _ in range(6):                     # someone watching: nothing happens
            time.sleep(0.25)
            call(client, "monitor")
        assert backend.estop is False
        time.sleep(1.2)                        # nobody watching
        assert backend.estop is True
        states = call(client, "monitor")["jobs"]
        assert states["task"] in ("stopping", "stopped") and states["stack"] == "running"
        assert any("[watchdog]" in line for line in all_lines(client))


def test_load_jobs_file(tmp_path):
    path = tmp_path / "jobs.yaml"
    path.write_text("watchdog: 2\njobs:\n  a: {cmd: echo a, kind: stack, autostart: true}\n"
                    "  b:\n    cmd: echo {n}\n    needs: [a]\n    params: {n: 3}\n")
    specs, watchdog = load_jobs(str(path))
    assert watchdog == 2.0 and specs["a"].autostart and specs["b"].params == {"n": "3"}
    assert specs["b"].commands({"n": "5"}) == ["echo 5"]
    assert JobSpec("x", "echo ${HOME} {n}").commands({"n": "1"}) == ["echo ${HOME} 1"]   # bash braces stay
    for bad in ("jobs:\n  a: {cmd: x, kind: other}\n", "jobs:\n  a: {cmd: x, needs: [b]}\n",
                "jobs:\n  A: {cmd: x}\n", "jobs:\n  a: {cmd: x, colour: red}\n", "jobs:\n  a: {kind: task}\n"):
        path.write_text(bad)
        with pytest.raises(ValueError):
            load_jobs(str(path))


# ---------------------------------------------------------------- discovery

def test_discovery_finds_the_server():
    responder = discovery.Responder(lambda: {"name": "limo-test", "port": 8123}, port=0, host="127.0.0.1")
    try:
        found = discovery.discover(timeout=0.5, port=responder.port, targets=("127.0.0.1",))
    finally:
        responder.close()
    assert found == [("127.0.0.1", {"limo": 1, "name": "limo-test", "port": 8123})]
