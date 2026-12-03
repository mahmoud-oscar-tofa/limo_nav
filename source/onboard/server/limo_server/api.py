"""HTTP and WebSocket API over the function registry.

GET  /health             reachability check, no token needed
GET  /funcs              every function: name, category, doc, params, readonly
POST /call/{name}        JSON body = keyword arguments, returns {"result": ...}
WS   /stream/{name}      ?rate=Hz&args=<json>; readonly functions only, sends {"t", "result"|"error"}
GET  /docs               interactive API page (FastAPI)
"""
import asyncio
import json
import math
import secrets
import time
from contextlib import asynccontextmanager

from fastapi import Body, Depends, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect

from . import __version__
from .registry import BadArgs, Registry, Unavailable

MAX_RATE = 30.0


def jsonable(value):
    """Make a result JSON-safe: NaN/inf become null, tuples become lists."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    return value


def create_app(registry: Registry, on_shutdown=None, token: str = None) -> FastAPI:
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
        return {"ok": True}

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

    @app.websocket("/stream/{name}")
    async def stream(ws: WebSocket, name: str, rate: float = 5.0, args: str = "{}"):
        auth = ws.headers.get("authorization", "")
        if not token_ok(auth[7:] if auth.startswith("Bearer ") else ws.query_params.get("token")):
            await ws.close(code=1008)
            return
        await ws.accept()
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

    return app
