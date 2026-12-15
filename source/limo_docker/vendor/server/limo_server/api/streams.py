"""Pushed streams: a client gets new data the moment the robot has it, instead of asking for it.

WS /ws/video   binary: uint32 number of the frame, then the image as the camera sent it (JPEG)
WS /ws/lidar   binary: LIDAR header (below), then one uint16 per beam: the range in mm, 0 = nothing
WS /ws/state   JSON: what changed since the last message (the first one has everything)

Video and LiDAR are never queued. The client answers every message with a short one ("k"); with
IN_FLIGHT messages unanswered nothing more is sent, and the next one is then the newest there is. So
a slow Wi-Fi gives fewer frames, not older ones. An empty message: still there, but no new data.

State: the client sends something every second; that also tells the job watchdog that someone is
watching (jobs.py).
"""
import array
import asyncio
import json
import math
import struct
import sys
import time

from fastapi import WebSocket, WebSocketDisconnect

from ..registry import Unavailable

IN_FLIGHT = 2
KEEPALIVE = 2.0         # s without data before an empty message
STATE_PERIOD = 0.1      # s
# stamp (s); LiDAR x, y, yaw on the map; robot x, y, yaw on the map (NaN: not on a map); angle of the
# first beam and between beams (rad); number of beams
LIDAR = struct.Struct("<d8fI")


class Feed:
    """Wakes a coroutine when the adapter, on its own thread, gets new data of `kind`."""

    def __init__(self, adapter, kind: str):
        self._adapter, self._kind = adapter, kind
        self._event = asyncio.Event()
        self._loop = asyncio.get_running_loop()

    def _on_data(self, kind: str) -> None:
        if kind == self._kind:
            try:
                self._loop.call_soon_threadsafe(self._event.set)
            except RuntimeError:            # the server is closing
                pass

    def __enter__(self):
        self._adapter.listen(self._on_data)
        return self

    def __exit__(self, *_):
        self._adapter.unlisten(self._on_data)

    async def wait(self, timeout: float) -> bool:
        try:
            await asyncio.wait_for(self._event.wait(), timeout)
        except asyncio.TimeoutError:
            return False
        self._event.clear()
        return True


async def _both(ws: WebSocket, sender, on_message) -> None:
    """Run sender() and on_message() for everything the client says until either side is gone."""
    async def listen():
        while True:
            message = await ws.receive()
            if message["type"] == "websocket.disconnect":
                return
            on_message()

    tasks = {asyncio.create_task(sender()), asyncio.create_task(listen())}
    try:
        await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
    finally:
        for t in tasks:
            t.cancel()
        for r in await asyncio.gather(*tasks, return_exceptions=True):
            if isinstance(r, Exception) and not isinstance(r, (WebSocketDisconnect, RuntimeError)):
                print(f"stream ended: {r!r}", file=sys.stderr)


async def _push(ws: WebSocket, adapter, kind: str, make) -> None:
    """Send make() (bytes, or None: nothing new) whenever the adapter has new data of kind."""
    credits = asyncio.Semaphore(IN_FLIGHT)

    async def send():
        with Feed(adapter, kind) as feed:
            while True:
                await credits.acquire()
                data = None
                while not data:
                    if await feed.wait(KEEPALIVE):
                        try:
                            data = await asyncio.to_thread(make)
                        except Unavailable:
                            data = None
                    else:
                        await ws.send_bytes(b"")
                await ws.send_bytes(data)

    await _both(ws, send, credits.release)


async def video(ws: WebSocket, adapter) -> None:
    def frame():
        number = adapter.image_version()
        _, data = adapter.image()
        return struct.pack("<I", number & 0xFFFFFFFF) + data

    await _push(ws, adapter, "image", frame)


def pack_scan(scan: dict, laser: dict, robot: dict) -> bytes:
    nowhere = {"x": math.nan, "y": math.nan, "yaw": math.nan}
    a, b = laser or nowhere, robot or nowhere
    ranges = array.array("H", (min(65535, int(r * 1000)) if math.isfinite(r) and r > 0 else 0
                               for r in scan["ranges"]))
    if sys.byteorder == "big":
        ranges.byteswap()
    return LIDAR.pack(scan["stamp"], a["x"], a["y"], a["yaw"], b["x"], b["y"], b["yaw"], scan["angle_min"],
                      scan["angle_increment"], len(ranges)) + ranges.tobytes()


async def lidar(ws: WebSocket, adapter) -> None:
    def scan():
        s = adapter.scan()
        try:
            return pack_scan(s, adapter.laser_pose("map", s["frame_id"], s["stamp"]), adapter.pose())
        except Unavailable:
            return pack_scan(s, None, None)

    await _push(ws, adapter, "scan", scan)


async def state(ws: WebSocket, robot, jsonable) -> None:
    """robot: the Controllers."""
    jobs = robot.jobs

    async def send():
        before, line = {}, 0
        while True:
            started = time.monotonic()
            now = await asyncio.to_thread(robot.live_state)
            changed = {}
            for key, value in now.items():
                text = json.dumps(jsonable(value))
                if before.get(key) != text:
                    before[key], changed[key] = text, jsonable(value)
            if jobs:
                log = jobs.log(line)
                if log["lines"]:
                    changed["log"] = log["lines"]
                line = log["next"]
            if changed:
                await ws.send_text(json.dumps(changed))
            await asyncio.sleep(max(0.02, STATE_PERIOD - (time.monotonic() - started)))

    await _both(ws, send, jobs.watching if jobs else lambda: None)
