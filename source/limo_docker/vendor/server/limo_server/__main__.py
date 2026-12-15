"""Start the server: ``python -m limo_server --backend mock`` (laptop) or ``--backend ros2`` (robot)."""
import argparse
import os
import socket
import sys

import uvicorn

from . import __version__, discovery
from .adapters import NAMES, make_adapter
from .api import create_app
from .controllers import DEFAULTS, Controllers
from .registry import Registry
from .settings import Settings


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="limo-server", description=__doc__)
    p.add_argument("--backend", choices=NAMES, default="mock", help="mock = no robot needed (default)")
    p.add_argument("--host", default="127.0.0.1", help="use 0.0.0.0 on the robot to accept clients on the network")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--token", default=os.environ.get("LIMO_TOKEN"), help="require this token (env LIMO_TOKEN)")
    p.add_argument("--max-linear", type=float, default=0.5, help="m/s")
    p.add_argument("--max-angular", type=float, default=1.0, help="rad/s")
    p.add_argument("--topic", action="append", default=[], metavar="KEY=NAME",
                   help="ros2 topic override, KEY in cmd_vel, base, estop, odom, scan, image; repeatable")
    p.add_argument("--name", default=os.environ.get("LIMO_NAME") or socket.gethostname(),
                   help="name laptops see when they look for robots (env LIMO_NAME, default the hostname)")
    p.add_argument("--jobs", metavar="FILE", help="jobs file: commands clients may start (see limo_server/jobs.py)")
    p.add_argument("--watchdog", type=float, help="s without a client watching before running tasks are "
                   "stopped and the e-stop goes on (default: from the jobs file, 3); 0 = off")
    p.add_argument("--app", default=os.environ.get("LIMO_APP_DIR"), metavar="DIR",
                   help="serve the app's web build from DIR at /app/ (env LIMO_APP_DIR)")
    p.add_argument("--ui", default=os.environ.get("LIMO_UI_DIR"), metavar="DIR",
                   help="serve the operator's web page from DIR at /ui/ (env LIMO_UI_DIR)")
    p.add_argument("--settings", default=os.environ.get("LIMO_SETTINGS"), metavar="FILE",
                   help="remember the padding and the VLA address in FILE (env LIMO_SETTINGS)")
    p.add_argument("--discovery-port", type=int, default=discovery.PORT, help="UDP port that answers 'limo?'")
    p.add_argument("--no-discovery", action="store_true", help="do not answer discovery probes")
    a = p.parse_args(argv)

    try:
        topics = dict(t.split("=", 1) for t in a.topic)
    except ValueError:
        p.error("--topic must look like KEY=NAME")
    try:
        adapter = make_adapter(a.backend, topics)
    except ValueError as e:
        p.error(str(e))
    if a.host not in ("127.0.0.1", "localhost") and not a.token:
        print("warning: anyone on the network can drive the robot; set --token or LIMO_TOKEN", file=sys.stderr)

    jobs = None
    if a.jobs:
        from .jobs import Jobs, load_jobs  # needs pyyaml
        try:
            specs, watchdog = load_jobs(a.jobs)
        except (OSError, ValueError) as e:
            p.error(f"--jobs {a.jobs}: {e}")
    defaults = {**DEFAULTS, "lightnav_url": os.environ.get("LIGHTNAV_URL") or os.environ.get("LIGHTNAV_BACKUP", "")}
    robot = Controllers(adapter, Settings(a.settings, **defaults), a.max_linear, a.max_angular)
    if a.jobs:
        jobs = Jobs(specs, state=robot.state, on_lost=lambda: robot.motion.estop(True),
                    watchdog=watchdog if a.watchdog is None else a.watchdog)
        robot.use_jobs(jobs)

    def public() -> dict:
        return {"name": a.name, "port": a.port, "version": __version__, "backend": adapter.name,
                "auth": bool(a.token), "jobs": jobs is not None, **robot.state()}

    responder = None
    if not a.no_discovery:
        try:
            responder = discovery.Responder(public, port=a.discovery_port)
        except OSError as e:
            print(f"warning: discovery off, UDP port {a.discovery_port}: {e}", file=sys.stderr)

    def shutdown() -> None:
        if responder:
            responder.close()
        if jobs:
            jobs.close()
        robot.close()

    uvicorn.run(create_app(Registry(*robot.providers()), robot, on_shutdown=shutdown, token=a.token, public=public,
                           app_dir=a.app, ui_dir=a.ui),
                host=a.host, port=a.port,
                access_log=False,               # a stream's URL holds the token
                ws_per_message_deflate=False)   # JPEG and ranges do not get smaller, only later
    return 0


if __name__ == "__main__":
    sys.exit(main())
