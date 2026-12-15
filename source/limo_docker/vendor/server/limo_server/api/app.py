"""HTTP and WebSocket API over the function registry.

GET  /health             reachability check and public state (name, e-stop), no token needed
GET  /stop               a page with a big STOP button (phone or laptop browser)
GET  /funcs              every function: name, category, doc, params, readonly
POST /call/{name}        JSON body = keyword arguments, returns {"result": ...}
WS   /stream/{name}      ?rate=Hz&args=<json>; readonly functions only, sends {"t", "result"|"error"}
GET  /map                ?since=<version>: the map, cells zlib-compressed, the rest as JSON in the
                         header X-Map; 204 while it is still that version
WS   /ws/video, /ws/lidar, /ws/state    pushed streams, see streams.py; ?token=<token>
GET  /docs               interactive API page (FastAPI)
GET  /ui/                the operator's web page when ui_dir is given; / redirects there
GET  /app/               the Flutter app's web build when app_dir is given
"""
import asyncio
import json
import math
import mimetypes
import os
import secrets
import time
from contextlib import asynccontextmanager
from typing import Literal

from fastapi import Body, Depends, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, RedirectResponse, Response
from fastapi.staticfiles import StaticFiles

from .. import __version__
from ..registry import BadArgs, Registry, Unavailable
from . import streams
from .stop_page import STOP_PAGE

MAX_RATE = 30.0
mimetypes.add_type("text/javascript", ".js")        # browsers refuse modules of any other type


class Page(StaticFiles):
    """Static files the browser asks for again every time (304 when unchanged): an updated robot
    never shows yesterday's page."""

    async def get_response(self, path, scope):
        response = await super().get_response(path, scope)
        response.headers["Cache-Control"] = "no-cache"
        return response


def jsonable(value):
    """Make a result JSON-safe: NaN/inf become null, tuples become lists."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    return value


def create_app(registry: Registry, robot, on_shutdown=None, token: str = None, public=None,
               app_dir: str = None, ui_dir: str = None) -> FastAPI:
    """robot: the Controllers. public(): what /health shows without a token (name, backend, e-stop,
    ...). ui_dir, app_dir: folders with web pages (index.html), served at /ui/ and /app/ on the same
    port; the pages themselves ask for the token, so the files need none."""
    @asynccontextmanager
    async def lifespan(app):
        yield
        if on_shutdown:
            on_shutdown()

    app = FastAPI(title="LIMO server", version=__version__, lifespan=lifespan,
                  description="Call functions on the AgileX LIMO Pro. See GET /funcs.")

    def token_ok(given: str) -> bool:
        return token is None or (given is not None and secrets.compare_digest(given, token))

    def check_token(request: Request) -> None:
        auth = request.headers.get("authorization", "")
        if not token_ok(auth[7:] if auth.startswith("Bearer ") else None):
            raise HTTPException(401, "missing or wrong token")

    def get_func(name: str):
        func = registry.funcs.get(name)
        if func is None:
            raise HTTPException(404, f"no function {name!r}; see GET /funcs")
        return func

    @app.get("/health")
    def health():
        return {"ok": True, **(public() if public else {})}

    @app.get("/stop", response_class=HTMLResponse)
    def stop_page():
        return STOP_PAGE

    @app.get("/funcs", dependencies=[Depends(check_token)])
    def funcs():
        return registry.describe()

    @app.post("/call/{name}", dependencies=[Depends(check_token)])
    def call(name: str, kwargs: dict = Body(default={})):
        func = get_func(name)
        try:
            return {"result": jsonable(func.call(kwargs))}
        except ValueError as e:  # includes BadArgs
            raise HTTPException(422, str(e))
        except Unavailable as e:
            raise HTTPException(503, str(e))

    @app.get("/map", dependencies=[Depends(check_token)])
    def map_cells(since: int = 0, layer: Literal["map", "obstacles"] = "map"):
        try:
            got = robot.maps.packed(since, layer)
        except Unavailable as e:
            raise HTTPException(503, str(e))
        if got is None:
            return Response(status_code=204)
        return Response(got[1], media_type="application/octet-stream", headers={"X-Map": json.dumps(got[0])})

    @app.get("/photo/{key}", dependencies=[Depends(check_token)])
    def photo(key: str):
        try:
            fmt, data = robot.sensors.photo(key)
        except Unavailable as e:
            raise HTTPException(404, str(e))
        return Response(data, media_type=f"image/{fmt}")

    async def let_in(ws: WebSocket) -> bool:
        auth = ws.headers.get("authorization", "")
        if not token_ok(auth[7:] if auth.startswith("Bearer ") else ws.query_params.get("token")):
            await ws.close(code=1008)
            return False
        await ws.accept()
        return True

    @app.websocket("/ws/video")
    async def video(ws: WebSocket):
        if await let_in(ws):
            await streams.video(ws, robot.adapter)

    @app.websocket("/ws/lidar")
    async def lidar(ws: WebSocket):
        if await let_in(ws):
            await streams.lidar(ws, robot.adapter)

    @app.websocket("/ws/state")
    async def state(ws: WebSocket):
        if await let_in(ws):
            await streams.state(ws, robot, jsonable)

    @app.websocket("/stream/{name}")
    async def stream(ws: WebSocket, name: str, rate: float = 5.0, args: str = "{}"):
        if not await let_in(ws):
            return
        func = registry.funcs.get(name)
        try:
            kwargs = json.loads(args)
            if not isinstance(kwargs, dict):
                raise ValueError
        except ValueError:
            kwargs = None
        if func is None or not func.readonly or kwargs is None:
            reason = ("args must be a JSON object" if func and func.readonly
                      else f"{name!r} is not a readonly function and cannot be streamed")
            await ws.send_json({"error": reason, "fatal": True})
            await ws.close(code=1003)
            return
        period = 1.0 / min(max(rate, 0.1), MAX_RATE)
        loop = asyncio.get_running_loop()
        try:
            while True:
                start = loop.time()
                try:
                    msg = {"t": time.time(), "result": jsonable(await asyncio.to_thread(func.call, kwargs))}
                except BadArgs as e:
                    await ws.send_json({"error": str(e), "fatal": True})
                    await ws.close(code=1003)
                    return
                except (Unavailable, ValueError) as e:
                    msg = {"t": time.time(), "error": str(e)}
                await ws.send_json(msg)
                await asyncio.sleep(max(0.0, period - (loop.time() - start)))
        except WebSocketDisconnect:
            pass

    home = None
    for path, folder in (("/app", app_dir), ("/ui", ui_dir)):       # the last one there is the home page
        if folder and os.path.isfile(os.path.join(folder, "index.html")):
            app.mount(path, Page(directory=folder, html=True), name=path[1:])
            home = path + "/"
    if home:
        @app.get("/", include_in_schema=False)
        def root():
            return RedirectResponse(home)

    return app
