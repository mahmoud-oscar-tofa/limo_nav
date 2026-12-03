import json

import httpx
import pytest

from limo_client import LimoClient, LimoError
from limo_client.cli import parse_kv

FUNCS = [
    {"name": "drive", "category": "motion", "readonly": False, "doc": "Drive.", "params": [
        {"name": "linear", "type": "float", "default": 0.0, "required": False},
        {"name": "angular", "type": "float", "default": 0.0, "required": False},
    ]},
    {"name": "echo", "category": "system", "readonly": True, "doc": "Echo a topic.", "params": [
        {"name": "topic", "type": "str", "default": None, "required": True},
    ]},
    {"name": "odom", "category": "sensors", "readonly": True, "doc": "Odometry.", "params": []},
]


def handler(request: httpx.Request) -> httpx.Response:
    if request.url.path == "/funcs":
        return httpx.Response(200, json=FUNCS)
    if request.url.path == "/call/drive":
        return httpx.Response(200, json={"result": json.loads(request.content or b"{}")})
    if request.url.path == "/call/odom":
        return httpx.Response(503, json={"detail": "no message on /odom yet"})
    return httpx.Response(404, json={"detail": "no such function"})


@pytest.fixture
def limo():
    with LimoClient("http://limo:8000", transport=httpx.MockTransport(handler)) as c:
        yield c


def test_server_funcs_become_methods(limo):
    assert limo.drive(linear=0.2) == {"linear": 0.2}
    assert limo.drive(0.3, 0.1) == {"linear": 0.3, "angular": 0.1}
    assert "drive" in dir(limo) and "odom" in dir(limo)
    assert limo.drive.__doc__.startswith("drive(linear: float = 0.0, angular: float = 0.0)")


def test_signature_marks_required(limo):
    assert limo.signature("echo") == "echo(topic: str)"


def test_unknown_function_is_attribute_error(limo):
    with pytest.raises(AttributeError):
        limo.fly()


def test_server_error_detail(limo):
    with pytest.raises(LimoError, match="503: no message on /odom yet"):
        limo.odom()


def test_too_many_positional_args(limo):
    with pytest.raises(TypeError):
        limo.drive(1, 2, 3)


def test_token_sent():
    seen = {}

    def capture(request):
        seen["auth"] = request.headers.get("authorization")
        return httpx.Response(200, json=FUNCS)

    with LimoClient("http://limo:8000", token="s3cret", transport=httpx.MockTransport(capture)) as c:
        c.funcs()
    assert seen["auth"] == "Bearer s3cret"


def test_unreachable_server():
    def refuse(request):
        raise httpx.ConnectError("refused", request=request)

    with LimoClient("http://limo:8000", transport=httpx.MockTransport(refuse)) as c:
        assert c.health() is False
        with pytest.raises(LimoError, match="cannot reach"):
            c.funcs()


def test_parse_kv():
    assert parse_kv(["linear=0.2", "topic=/odom", "on=true", "name=bottle"]) == {
        "linear": 0.2, "topic": "/odom", "on": True, "name": "bottle"}
    with pytest.raises(ValueError):
        parse_kv(["linear"])
