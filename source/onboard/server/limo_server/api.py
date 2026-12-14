"""HTTP and WebSocket API over the function registry.

GET  /health             reachability check and public state (name, e-stop), no token needed
GET  /stop               a page with a big STOP button (phone or laptop browser)
GET  /funcs              every function: name, category, doc, params, readonly
POST /call/{name}        JSON body = keyword arguments, returns {"result": ...}
WS   /stream/{name}      ?rate=Hz&args=<json>; readonly functions only, sends {"t", "result"|"error"}
GET  /docs               interactive API page (FastAPI)
GET  /app/               the LIMO app (Flutter web build) when app_dir is given; / redirects there
"""
import asyncio
import json
import math
import os
import secrets
import time
from contextlib import asynccontextmanager

from fastapi import Body, Depends, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, RedirectResponse
from fastapi.staticfiles import StaticFiles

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


def create_app(registry: Registry, on_shutdown=None, token: str = None, public=None, app_dir: str = None) -> FastAPI:
    """public(): what /health shows without a token (name, backend, e-stop, ...). app_dir: a folder
    with the app's web build (index.html), served at /app/ on the same port; the app itself asks
    for the token, so the files need none."""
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

    if app_dir and os.path.isfile(os.path.join(app_dir, "index.html")):
        app.mount("/app", StaticFiles(directory=app_dir, html=True), name="app")

        @app.get("/", include_in_schema=False)
        def root():
            return RedirectResponse("/app/")

    return app


# The token is asked once and kept in the browser (localStorage); the page polls /health for the state.
STOP_PAGE = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>LIMO STOP</title>
<style>
body { margin: 0; font-family: sans-serif; background: #111; color: #eee; text-align: center; }
#stop { width: 90vw; height: 60vh; margin: 4vh auto 2vh; display: block; border: 0; border-radius: 3vh;
        background: #d00; color: #fff; font-size: 14vmin; font-weight: bold; }
#stop:active { background: #900; }
#release { font-size: 5vmin; padding: 1vh 4vw; border-radius: 1vh; }
#state { font-size: 5vmin; margin: 2vh; }
</style></head><body>
<button id="stop">STOP</button>
<div id="state">...</div>
<button id="release">release e-stop</button>
<script>
function token() {
  let t = localStorage.getItem("limo_token");
  if (t === null) { t = prompt("LIMO token (empty if the server has none)") || ""; localStorage.setItem("limo_token", t); }
  return t;
}
async function estop(on) {
  const t = token();
  const r = await fetch("/call/estop", {method: "POST", body: JSON.stringify({on: on}),
    headers: Object.assign({"Content-Type": "application/json"}, t ? {"Authorization": "Bearer " + t} : {})});
  if (r.status === 401) { localStorage.removeItem("limo_token"); alert("wrong token, try again"); }
  else if (!r.ok) alert("failed: " + r.status + " " + await r.text());
  poll();
}
async function poll() {
  const el = document.getElementById("state");
  try {
    const h = await (await fetch("/health", {cache: "no-store"})).json();
    el.textContent = (h.name || "LIMO") + ": " + (h.estop ? "E-STOP ON" : "e-stop off");
    el.style.color = h.estop ? "#f55" : "#5d5";
  } catch (e) { el.textContent = "robot not reachable"; el.style.color = "#fa0"; }
}
document.getElementById("stop").onclick = () => estop(true);
document.getElementById("release").onclick = () => { if (confirm("Release the e-stop? The robot can move again.")) estop(false); };
setInterval(poll, 1000); poll();
</script></body></html>
"""
