"""Start the server: ``python -m limo_server --backend mock`` (laptop) or ``--backend ros2`` (robot)."""
import argparse
import os
import sys

import uvicorn

from .api import create_app
from .backends import NAMES, make_backend
from .funcs import LimoFuncs
from .registry import Registry


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="limo-server", description=__doc__)
    p.add_argument("--backend", choices=NAMES, default="mock", help="mock = no robot needed (default)")
    p.add_argument("--host", default="127.0.0.1", help="use 0.0.0.0 on the robot to accept clients on the network")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--token", default=os.environ.get("LIMO_TOKEN"), help="require this token (env LIMO_TOKEN)")
    p.add_argument("--max-linear", type=float, default=0.5, help="m/s")
    p.add_argument("--max-angular", type=float, default=1.0, help="rad/s")
    p.add_argument("--topic", action="append", default=[], metavar="KEY=NAME",
                   help="ros2 topic override, KEY in cmd_vel, odom, scan, image; repeatable")
    a = p.parse_args(argv)

    try:
        topics = dict(t.split("=", 1) for t in a.topic)
    except ValueError:
        p.error("--topic must look like KEY=NAME")
    try:
        backend = make_backend(a.backend, topics)
    except ValueError as e:
        p.error(str(e))
    if a.host not in ("127.0.0.1", "localhost") and not a.token:
        print("warning: anyone on the network can drive the robot; set --token or LIMO_TOKEN", file=sys.stderr)

    funcs = LimoFuncs(backend, a.max_linear, a.max_angular)
    uvicorn.run(create_app(Registry(funcs), on_shutdown=funcs.close, token=a.token), host=a.host, port=a.port)
    return 0


if __name__ == "__main__":
    sys.exit(main())
