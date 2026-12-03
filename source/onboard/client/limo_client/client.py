"""Python client for the LIMO function server.

The client asks the server which functions exist and turns them into methods,
so new server functions work here without changing the client.
"""
import json
import os
from typing import Any, Iterator
from urllib.parse import urlencode

import httpx

DEFAULT_URL = "http://127.0.0.1:8000"


class LimoError(RuntimeError):
    """The server could not be reached, or refused or failed a call."""


class LimoClient:
    """Connection to a LIMO server; its functions become methods.

    >>> limo = LimoClient("http://<robot-ip>:8000")
    >>> limo.funcs()                         # what the robot offers
    >>> limo.drive(linear=0.2, duration=1)   # drive 20 cm forward
    >>> limo.odom()
    >>> for msg in limo.stream("odom", rate=5): print(msg)
    """

    def __init__(self, url: str = None, token: str = None, timeout: float = 5.0, transport=None):
        self.url = (url or os.environ.get("LIMO_URL") or DEFAULT_URL).rstrip("/")
        self.token = token or os.environ.get("LIMO_TOKEN")
        headers = {"Authorization": f"Bearer {self.token}"} if self.token else {}
        self._http = httpx.Client(base_url=self.url, headers=headers, timeout=timeout, transport=transport)
        self._funcs = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self) -> None:
        self._http.close()

    def health(self) -> bool:
        """True if the server answers."""
        try:
            return self._http.get("/health").status_code == 200
        except httpx.HTTPError:
            return False

    def funcs(self, refresh: bool = False) -> dict:
        """Functions the server offers, by name: category, doc, params, readonly."""
        if self._funcs is None or refresh:
            self._funcs = {f["name"]: f for f in self._request("GET", "/funcs")}
        return self._funcs

    def signature(self, name: str) -> str:
        """e.g. ``drive(linear: float = 0.0, angular: float = 0.0, duration: float = 0.5)``."""
        params = []
        for p in self.funcs()[name]["params"]:
            text = f"{p['name']}: {p['type']}"
            params.append(text if p["required"] else f"{text} = {p['default']!r}")
        return f"{name}({', '.join(params)})"

    def call(self, name: str, **kwargs) -> Any:
        """Call a server function by name with keyword arguments."""
        return self._request("POST", f"/call/{name}", json=kwargs)["result"]

    def stream(self, name: str, rate: float = 5.0, **kwargs) -> Iterator[dict]:
        """Call a readonly function repeatedly on the server; yields {"t", "result"} or {"t", "error"}."""
        from websockets.exceptions import ConnectionClosed, InvalidHandshake
        from websockets.sync.client import connect

        query = {"rate": rate, "args": json.dumps(kwargs)}
        if self.token:
            query["token"] = self.token
        url = "ws" + self.url[len("http"):] + f"/stream/{name}?{urlencode(query)}"
        try:
            with connect(url) as ws:
                for raw in ws:
                    msg = json.loads(raw)
                    if msg.get("fatal"):
                        raise LimoError(msg["error"])
                    yield msg
        except ConnectionClosed as e:
            raise LimoError(f"stream closed: {e}") from e
        except InvalidHandshake as e:
            raise LimoError(f"stream refused (wrong token?): {e}") from e
        except OSError as e:
            raise LimoError(f"cannot reach LIMO server at {self.url}: {e}") from e

    def _request(self, method: str, path: str, **kwargs) -> Any:
        try:
            r = self._http.request(method, path, **kwargs)
        except httpx.TransportError as e:
            raise LimoError(f"cannot reach LIMO server at {self.url} ({e}); is it running?") from e
        if r.status_code >= 400:
            try:
                detail = r.json()["detail"]
            except (ValueError, KeyError, TypeError):
                detail = r.text
            raise LimoError(f"{r.status_code}: {detail}")
        return r.json()

    def __getattr__(self, name: str):
        if name.startswith("_"):
            raise AttributeError(name)
        funcs = self.funcs()
        if name not in funcs:
            raise AttributeError(f"the LIMO server has no function {name!r}; see .funcs()")
        names = [p["name"] for p in funcs[name]["params"]]

        def method(*args, **kwargs):
            if len(args) > len(names):
                raise TypeError(f"{name}() takes at most {len(names)} arguments")
            kwargs.update(zip(names, args))
            return self.call(name, **kwargs)

        method.__name__ = name
        method.__doc__ = f"{self.signature(name)}\n\n{funcs[name]['doc']}"
        return method

    def __dir__(self):
        try:
            remote = list(self.funcs())
        except LimoError:
            remote = []
        return sorted(set(super().__dir__()) | set(remote))
