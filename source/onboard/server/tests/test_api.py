import base64
import time

import pytest
from fastapi.testclient import TestClient

from limo_server.api import create_app
from limo_server.backends.mock import MockBackend
from limo_server.funcs import LimoFuncs
from limo_server.registry import Registry


def make_client(token=None):
    funcs = LimoFuncs(MockBackend())
    return TestClient(create_app(Registry(funcs), on_shutdown=funcs.close, token=token))


@pytest.fixture
def client():
    with make_client() as c:
        yield c


def call(client, name, **kwargs):
    r = client.post(f"/call/{name}", json=kwargs)
    assert r.status_code == 200, r.text
    return r.json()["result"]


def test_lists_funcs_with_params(client):
    funcs = {f["name"]: f for f in client.get("/funcs").json()}
    assert {"info", "topics", "echo", "drive", "stop", "odom", "scan", "snapshot"} <= set(funcs)
    assert [p["name"] for p in funcs["drive"]["params"]] == ["linear", "angular", "duration"]
    assert funcs["drive"]["params"][2] == {"name": "duration", "type": "float", "default": 0.5, "required": False}
    assert funcs["odom"]["readonly"] and not funcs["drive"]["readonly"]


def test_info_without_robot(client):
    info = call(client, "info")
    assert info["backend"] == "mock" and info["connected"] is False


def test_drive_moves_then_stops_by_itself(client):
    assert call(client, "drive", linear=0.5, duration=0.3)["linear"] == 0.5
    time.sleep(0.5)
    first = call(client, "odom")
    time.sleep(0.2)
    second = call(client, "odom")
    assert first["x"] > 0.1
    assert second["x"] == pytest.approx(first["x"], abs=1e-6)
    assert call(client, "info")["driving"] is False


def test_stop_ends_drive_early(client):
    call(client, "drive", linear=0.5, duration=5)
    call(client, "stop")
    time.sleep(0.1)
    assert call(client, "odom")["linear"] == 0.0


def test_speeds_clamped_and_strings_coerced(client):
    result = call(client, "drive", linear=5, angular="-3", duration=100)
    assert result == {"linear": 0.5, "angular": -1.0, "duration": 5.0}
    call(client, "stop")


@pytest.mark.parametrize("name,body,status", [
    ("fly", {}, 404),
    ("drive", {"speed": 1}, 422),
    ("drive", {"linear": "fast"}, 422),
    ("drive", {"duration": 0}, 422),
    ("echo", {}, 422),
    ("echo", {"topic": "/camera/depth/image_raw"}, 503),
])
def test_errors(client, name, body, status):
    assert client.post(f"/call/{name}", json=body).status_code == status


def test_scan_is_json_safe_and_downsampled(client):
    scan = call(client, "scan", step=4)
    assert len(scan["ranges"]) == 66                          # 263 beams like the real LiDAR, every 4th
    assert all(r is None or 0.03 <= r <= 12 for r in scan["ranges"])


def test_snapshot_is_png(client):
    snap = call(client, "snapshot")
    assert snap["format"] == "png"
    assert base64.b64decode(snap["data"]).startswith(b"\x89PNG")


def test_map_sent_once_then_unchanged(client):
    import zlib
    m = call(client, "map")
    cells = zlib.decompress(base64.b64decode(m["cells"]))
    assert len(cells) == m["width"] * m["height"]
    assert {0, 100, 255} <= set(cells)                         # free room, walls, unknown border
    assert call(client, "map", since=m["version"]) == {"version": m["version"], "unchanged": True}


def test_pose_and_detections(client):
    pose = call(client, "pose")
    assert pose["frame_id"] == "map" and {"x", "y", "yaw"} <= set(pose)
    box = call(client, "detections")["boxes"][0]
    assert {"class_id", "score", "cx", "cy", "w", "h"} <= set(box)


def test_pause_in_monitor_state(client):
    assert call(client, "pause", on=True) == {"paused": True}
    assert call(client, "pause", on=False) == {"paused": False}


def test_topics_and_echo(client):
    assert "/scan" in {t["name"] for t in call(client, "topics")}
    assert "x" in call(client, "echo", topic="/odom")


def test_token_required():
    with make_client(token="s3cret") as c:
        assert c.get("/health").status_code == 200
        assert c.get("/funcs").status_code == 401
        assert c.get("/funcs", headers={"Authorization": "Bearer s3cret"}).status_code == 200


def test_stream_readonly(client):
    with client.websocket_connect("/stream/odom?rate=20") as ws:
        msgs = [ws.receive_json() for _ in range(3)]
    assert all("x" in m["result"] for m in msgs)


def test_stream_refuses_motion(client):
    with client.websocket_connect("/stream/drive") as ws:
        assert ws.receive_json()["fatal"] is True


def test_live_view_in_one_call(client):
    out = call(client, "live")
    assert {"odom", "scan", "pose", "objects"} <= set(out)
    assert out["scan"]["pose_odom"] is not None and "yaw" in out["scan"]["pose_map"]
    assert out["objects"] == call(client, "objects")["objects"]


def test_objects_on_the_map(client):
    got = call(client, "objects")
    assert got["frame_id"] == "map"
    assert {"id", "class_id", "score", "x", "y", "z", "size"} <= set(got["objects"][0])


def test_clearance_sets_both_costmaps_and_is_clamped(client):
    report = call(client, "clearance")
    assert report["distance"] is None and set(report["nav2"].values()) == {0.01}
    assert call(client, "clearance", distance=0.12) == {
        "distance": 0.12, "nav2": {"/local_costmap/local_costmap": 0.12, "/global_costmap/global_costmap": 0.12}}
    assert call(client, "clearance", distance=2.0)["distance"] == 0.3
    assert set(call(client, "clearance")["nav2"].values()) == {0.3}


def test_clearance_given_again_to_a_restarted_nav2():
    import limo_server.funcs as funcs_module
    backend = MockBackend()
    funcs = LimoFuncs(backend)
    try:
        funcs.clearance(distance=0.1)
        backend.params.clear()                      # Nav2 restarted with its own config
        funcs._apply_clearance()                    # what the keeper thread does every few s
        assert all(backend.params[(n, "footprint_padding")] == 0.1 for n in funcs_module.CLEARANCE_NODES)
    finally:
        funcs.close()


def test_walls_localization_and_mission(client):
    walls = call(client, "walls")["walls"]
    assert len(walls) == 4 and all(len(w) == 4 for w in walls)
    assert call(client, "localization")["state"] == "localized"
    assert call(client, "mission")["state"] == "IDLE"


def test_goto_object_sends_its_pose():
    funcs = LimoFuncs(MockBackend())
    with TestClient(create_app(Registry(funcs), on_shutdown=funcs.close)) as c:
        sent = call(c, "goto", object_id="chair_1")["sent"]
        assert sent["class"] == "chair" and sent["x"] == 1.0
        key, text = funcs._backend.sent[-1]
        assert key == "goto" and '"chair_1"' in text
        assert c.post("/call/goto", json={"object_id": "sofa_9"}).status_code == 422
        assert c.post("/call/goto", json={}).status_code == 422
        assert call(c, "goto_point", x=2.0, y=-1.0)["sent"] == {"x": 2.0, "y": -1.0}
        call(c, "find", target=" Bottle ")
        assert funcs._backend.sent[-1] == ("find", "bottle")
        call(c, "estop", on=True)
        assert c.post("/call/goto", json={"object_id": "chair_1"}).status_code == 422


def test_app_served_on_the_same_port(tmp_path):
    (tmp_path / "index.html").write_text("<html>limo app</html>")
    funcs = LimoFuncs(MockBackend())
    with TestClient(create_app(Registry(funcs), on_shutdown=funcs.close, token="t", app_dir=str(tmp_path))) as c:
        assert "limo app" in c.get("/app/").text            # no token needed for the files
        assert c.get("/", follow_redirects=False).headers["location"] == "/app/"
        assert c.post("/call/walls").status_code == 401     # the functions still need it
