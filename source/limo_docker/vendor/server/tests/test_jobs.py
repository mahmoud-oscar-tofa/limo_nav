"""Which jobs start, stop and come back when one replaces another."""
import os
import time

import pytest

from limo_server.jobs import Jobs, JobSpec

pytestmark = pytest.mark.skipif(os.name != "posix", reason="the jobs run in bash")


def job(name, **more):
    return JobSpec(name=name, cmd="exec sleep 60", kind="stack", **more)


@pytest.fixture
def jobs():
    specs = [job("safety", autostart=True), job("mapping", needs=["safety"], replaces=["localization", "robot"]),
             job("localization", needs=["safety"], replaces=["mapping", "robot"]), job("drive", needs=["safety"]),
             job("robot", autostart=True, replaces=["safety", "mapping", "localization"], provides=["safety"],
                 params={"map": "new"})]
    j = Jobs({s.name: s for s in specs})
    yield j
    j.close()


def running(jobs, *names):
    """Wait until exactly these run."""
    end = time.monotonic() + 5
    while time.monotonic() < end:
        now = {n for n, s in jobs.states().items() if s != "idle" and s in ("running", "stopping")}
        if now == set(names):
            return True
        time.sleep(0.05)
    return False


def test_robot_is_up_from_the_start_and_provides_safety(jobs):
    assert running(jobs, "robot")
    jobs.run("drive")
    assert running(jobs, "robot", "drive")


def test_replacing_robot_and_back(jobs):
    jobs.run("mapping")
    assert running(jobs, "mapping", "safety")
    jobs.run("localization")                    # robot must not come back in between
    assert running(jobs, "localization", "safety")
    time.sleep(0.5)
    assert running(jobs, "localization", "safety")
    jobs.halt("localization")
    assert running(jobs, "robot")


def test_other_params_restart_it(jobs):
    with pytest.raises(ValueError, match="already running"):
        jobs.run("robot", "map=new")
    jobs.run("robot", "map=room")
    assert running(jobs, "robot")
