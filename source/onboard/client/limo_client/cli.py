"""Command line for the LIMO server.

limo funcs                                  list what the robot offers
limo call drive linear=0.2 duration=1       call a function
limo stream odom --rate 5                   print a readonly function repeatedly
limo snapshot -o frame.jpg                  save a camera image
"""
import argparse
import base64
import json
import sys

from .client import DEFAULT_URL, LimoClient, LimoError


def parse_kv(items: list) -> dict:
    """``["linear=0.2", "topic=/odom", "on=true"]`` -> ``{"linear": 0.2, "topic": "/odom", "on": True}``."""
    out = {}
    for item in items:
        key, sep, value = item.partition("=")
        if not sep or not key:
            raise ValueError(f"expected KEY=VALUE, got {item!r}")
        try:
            out[key] = json.loads(value)
        except ValueError:
            out[key] = value
    return out


def show_funcs(limo: LimoClient) -> None:
    funcs = limo.funcs()
    for category in dict.fromkeys(f["category"] for f in funcs.values()):
        print(category)
        for name, f in funcs.items():
            if f["category"] == category:
                tag = "  [streamable]" if f["readonly"] else ""
                print(f"  {limo.signature(name)}{tag}")
                for line in f["doc"].splitlines():
                    print(f"      {line}".rstrip())
        print()


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="limo", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--url", help=f"server URL (env LIMO_URL, default {DEFAULT_URL})")
    p.add_argument("--token", help="access token (env LIMO_TOKEN)")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("funcs", help="list the functions the robot offers")
    c = sub.add_parser("call", help="call a function")
    c.add_argument("name")
    c.add_argument("args", nargs="*", metavar="KEY=VALUE")
    s = sub.add_parser("stream", help="call a readonly function repeatedly")
    s.add_argument("name")
    s.add_argument("args", nargs="*", metavar="KEY=VALUE")
    s.add_argument("--rate", type=float, default=5.0, help="Hz")
    s.add_argument("--count", type=int, help="stop after this many messages")
    i = sub.add_parser("snapshot", help="save the latest camera image")
    i.add_argument("-o", "--out", help="file name (default snapshot.<format>)")
    a = p.parse_args(argv)

    try:
        kwargs = parse_kv(getattr(a, "args", []))
    except ValueError as e:
        p.error(str(e))

    with LimoClient(a.url, a.token) as limo:
        try:
            if a.cmd == "funcs":
                show_funcs(limo)
            elif a.cmd == "call":
                print(json.dumps(limo.call(a.name, **kwargs), indent=2))
            elif a.cmd == "stream":
                for n, msg in enumerate(limo.stream(a.name, rate=a.rate, **kwargs), 1):
                    print(json.dumps(msg), flush=True)
                    if a.count and n >= a.count:
                        break
            elif a.cmd == "snapshot":
                snap = limo.snapshot()
                out = a.out or f"snapshot.{snap['format']}"
                with open(out, "wb") as f:
                    f.write(base64.b64decode(snap["data"]))
                print(out)
        except LimoError as e:
            print(f"error: {e}", file=sys.stderr)
            return 1
        except KeyboardInterrupt:
            return 130
    return 0
