"""Lets laptops find LIMO servers on the network without knowing their address.

A client broadcasts ``limo?`` to UDP port 8001; every server answers the sender with one JSON
datagram: ``{"limo": 1, "name", "port", "version", "backend", "connected", "auth"}``. The answer
only says that a server is there; every call still needs the token.

    responder = Responder(lambda: {"name": "limo-pro", "port": 8000})   # server side
    for host, info in discover(): print(host, info["name"])             # client side
"""
import json
import socket
import threading
import time

PROBE = b"limo?"
PORT = 8001


class Responder:
    """Answers discovery probes in a background thread until ``close()``."""

    def __init__(self, info, port: int = PORT, host: str = ""):
        self._info = info
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((host, port))
        self._sock.settimeout(0.5)
        self.port = self._sock.getsockname()[1]
        self._closed = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._closed.is_set():
            try:
                data, addr = self._sock.recvfrom(64)
            except socket.timeout:
                continue
            except OSError:
                return
            if data.strip() != PROBE:
                continue
            try:
                self._sock.sendto(json.dumps({"limo": 1, **self._info()}).encode(), addr)
            except OSError:
                pass  # the asker is gone or unreachable; it will ask again

    def close(self) -> None:
        self._closed.set()
        self._sock.close()
        self._thread.join(timeout=1.0)


def discover(timeout: float = 1.5, port: int = PORT, targets=("255.255.255.255",)) -> list:
    """Broadcast a probe and collect the answers: ``[(host, info), ...]``, one per server."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    found = {}
    try:
        for target in targets:
            try:
                sock.sendto(PROBE, (target, port))
            except OSError:
                pass  # e.g. no route for this broadcast address
        end = time.monotonic() + timeout
        while (left := end - time.monotonic()) > 0:
            sock.settimeout(left)
            try:
                data, (host, _) = sock.recvfrom(4096)
                info = json.loads(data)
            except socket.timeout:
                break
            except (OSError, ValueError):
                continue
            if isinstance(info, dict) and info.get("limo") == 1:
                found[(host, info.get("port"))] = info
    finally:
        sock.close()
    return [(host, info) for (host, _), info in found.items()]
