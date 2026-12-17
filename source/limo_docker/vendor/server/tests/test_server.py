"""The server on the mock robot: calls, the map, the streams, missions in words. Needs pytest and httpx:

    pip install -e ".[test]" && pytest tests
"""
import json
import struct
import zlib

import pytest
from fastapi.testclient import TestClient

from limo_server.adapters import make_adapter
from limo_server.api import create_app
from limo_server.api.streams import LIDAR
from limo_server.controllers import DEFAULTS, Controllers
from limo_server.registry import Registry
from limo_server.settings import Settings
from limo_server.targets import describe, intent, target_class

TOKEN = "secret"
AUTH = {"Authorization": f"Bearer {TOKEN}"}


@pytest.fixture
def robot():
    r = Controllers(make_adapter("mock", {}), Settings(**DEFAULTS))
    yield r
    r.close()


@pytest.fixture
def client(robot):
    with TestClient(create_app(Registry(*robot.providers()), robot, token=TOKEN)) as c:
        yield c


def call(client, name, **kwargs):
    return client.post(f"/call/{name}", json=kwargs, headers=AUTH)


def test_token(client):
    assert client.get("/health").status_code == 200
    assert client.post("/call/info", json={}).status_code == 401
    assert call(client, "info").json()["result"]["backend"] == "mock"


def test_map_is_sent_once_per_version(client):
    r = client.get("/map", headers=AUTH)
    info = json.loads(r.headers["X-Map"])
    assert len(zlib.decompress(r.content)) == info["width"] * info["height"]
    assert client.get(f"/map?since={info['version']}", headers=AUTH).status_code == 204


def test_obstacles_are_a_map_of_their_own(client):
    r = client.get("/map?layer=obstacles", headers=AUTH)
    assert r.status_code == 200 and json.loads(r.headers["X-Map"])["width"]
    assert client.get("/map?layer=ceiling", headers=AUTH).status_code == 422


def test_picture_of_an_object(client):
    chair, bottle = call(client, "objects").json()["result"]["objects"]
    r = client.get(f"/photo/{chair['photo']}", headers=AUTH)
    assert r.status_code == 200 and r.headers["content-type"] == "image/png" and r.content
    assert bottle["photo"] == "" and client.get("/photo/none", headers=AUTH).status_code == 404
    assert client.get(f"/photo/{chair['photo']}").status_code == 401


def test_back_to_the_start(client, robot):
    assert call(client, "mission").json()["result"]["home"] == {"x": 0.0, "y": 0.0, "yaw": 0.0}
    assert call(client, "go_home").status_code == 200 and robot.adapter.sent[-1][0] == "home"
    assert call(client, "go_home").status_code == 422           # on its way already
    assert call(client, "set_home").status_code == 422          # not while it drives back


def test_start_here(client, robot):
    assert call(client, "set_home").status_code == 200 and robot.adapter.sent[-1][0] == "set_home"


def test_lidar_stream(client):
    with client.websocket_connect(f"/ws/lidar?token={TOKEN}") as ws:
        data = ws.receive_bytes()
        head = LIDAR.unpack_from(data)
        n = head[-1]
        assert n == 263 and len(data) == LIDAR.size + 2 * n
        ranges = struct.unpack_from(f"<{n}H", data, LIDAR.size)
        assert abs(ranges[n // 2] - 5000) < 100         # 5 m to the wall ahead


def test_video_waits_for_the_answer(client):
    with client.websocket_connect(f"/ws/video?token={TOKEN}") as ws:
        numbers = []
        for _ in range(5):
            data = ws.receive_bytes()
            assert data[4:8] == b"\x89PNG"
            numbers.append(struct.unpack_from("<I", data)[0])
            ws.send_text("k")
        assert numbers == sorted(set(numbers))          # every one newer than the last


def test_state_stream_sends_only_what_changed(client):
    with client.websocket_connect(f"/ws/state?token={TOKEN}") as ws:
        first = ws.receive_json()
        assert first["estop"] is False and first["mission"]["state"] == "IDLE" and first["padding"] == 0.05
        call(client, "padding", distance=0.12)
        changed = ws.receive_json()
        assert changed["padding"] == 0.12 and "map_version" not in changed


def test_padding_reaches_nav2_and_has_a_limit(client, robot):
    r = call(client, "padding", distance=0.2).json()["result"]
    assert r["distance"] == 0.2 and all(v == 0.2 for v in r["nav2"].values())
    assert robot.adapter.params[("/local_costmap/local_costmap", "inflation_layer.inflation_radius")] == 0.6
    assert robot.adapter.params[("/global_costmap/global_costmap", "inflation_layer.inflation_radius")] == 0.8
    assert robot.adapter.padding == 0.2
    assert call(client, "padding", distance=9).json()["result"]["distance"] == 0.3


def test_keep_to_open_space_widens_the_plan_only(client, robot):
    assert call(client, "explore_style", wide=1).json()["result"]["wide"] is True
    p = robot.adapter.params
    assert p[("/global_costmap/global_costmap", "inflation_layer.inflation_radius")] == 1.2
    assert p[("/global_costmap/global_costmap", "inflation_layer.cost_scaling_factor")] == 1.0
    assert p[("/local_costmap/local_costmap", "inflation_layer.inflation_radius")] == 0.45
    assert p[("/planner_server", "GridBased.cost_penalty")] == 4.0
    call(client, "explore_style", wide=0)
    assert p[("/global_costmap/global_costmap", "inflation_layer.inflation_radius")] == 0.8   # still the middle


def test_go_straight_makes_turns_cost_more(client, robot):
    assert call(client, "explore_style", straight=1).json()["result"]["straight"] is True
    assert robot.adapter.params[("/planner_server", "GridBased.non_straight_penalty")] == 2.0
    assert robot.adapter.sent[-1] == ("explore_style", robot.adapter.sent[-1][1]) and '"straight": true' in robot.adapter.sent[-1][1]


def test_no_padding_lets_the_robot_push_things(client, robot):
    guards = [("/collision_monitor", "stop_zone.enabled"), ("/collision_monitor", "low_stop_zone.enabled"),
              ("/local_costmap/local_costmap", "obstacle_layer.enabled"),
              ("/global_costmap/global_costmap", "obstacle_layer.enabled")]
    assert call(client, "padding", distance=0).json()["result"]["push"] is True
    assert all(robot.adapter.params[g] is False for g in guards)
    assert call(client, "padding", distance=0.05).json()["result"]["push"] is False
    assert all(robot.adapter.params[g] is True for g in guards)


def test_narrowest_gap_is_passed_on_and_leaves_doors_open(client, robot):
    assert robot.adapter.min_gap == 0.5
    assert call(client, "min_gap", width=0.6).json()["result"] == {"width": 0.6} and robot.adapter.min_gap == 0.6
    assert call(client, "min_gap", width=2).json()["result"]["width"] == 0.65


def test_find_and_go(client, robot):
    r = call(client, "command", text="find the red backpack").json()["result"]
    assert (r["class"], r["color"], r["starting"]) == ("backpack", "red", False)
    key, text = robot.adapter.sent[-1]
    assert key == "find" and json.loads(text) == {"class": "backpack", "color": "red", "home": True, "vla": False}
    assert call(client, "find", target="cup").status_code == 422        # busy
    call(client, "cancel")
    assert call(client, "command", text="go to the red chair").status_code == 200
    assert robot.adapter.sent[-1][0] == "goto"
    call(client, "cancel")
    assert call(client, "go_to", target="backpack").status_code == 422  # not on the map


def test_free_words_need_the_vla(client, robot):
    assert call(client, "find", target="fire extinguisher").status_code == 422
    assert call(client, "vla", url="not an address").status_code == 422
    call(client, "vla", url="ws://10.0.0.5:8051")
    r = call(client, "find", target="fire extinguisher").json()["result"]
    assert r["class"] == "fire extinguisher" and r["vla"] is True


def test_estop_blocks(client):
    call(client, "estop", on=True)
    assert call(client, "drive", linear=0.2).status_code == 422
    assert call(client, "find", target="chair").status_code == 422
    call(client, "estop", on=False)
    assert call(client, "drive", linear=0.2).status_code == 200


def test_settings_survive_a_restart(tmp_path):
    path = str(tmp_path / "settings.json")
    Settings(path, **DEFAULTS).set("padding", 0.15)
    again = Settings(path, padding=0.05, lightnav_url="ws://from-env:1")
    assert again.get("padding") == 0.15 and again.get("lightnav_url") == "ws://from-env:1"


def test_words():
    assert intent("find the red chair and come back") == "find"
    assert intent("Go to the chair") == "goto"
    assert intent("take me to the red chair") == "lead" and describe("take me to the red chair")["class"] == "chair"
    assert intent("stop") == "stop" and intent("stop sign") == "find"
    d = describe("find the red backpack and return to start")
    assert (d["class"], d["color"], d["known"]) == ("backpack", "red", True)
    assert describe("the orange bag")["color"] == "orange" and describe("find the orange")["class"] == "orange"
    with pytest.raises(ValueError, match="chair"):
        target_class("chiar")


def test_open_map_without_a_restart(client, robot, tmp_path, monkeypatch):
    (tmp_path / "maps").mkdir()
    (tmp_path / "maps" / "room.raw.npz").write_bytes(b"")
    monkeypatch.setenv("LIMO_DATA", str(tmp_path))
    assert call(client, "open_map", name="room").status_code == 200
    assert robot.adapter.opened == str(tmp_path / "maps" / "room")
    assert call(client, "open_map", name="nowhere").status_code == 422
    call(client, "open_map", name="new")
    assert robot.adapter.opened == ""


def test_a_command_waits_while_the_robot_starts(client, robot):
    robot.adapter.mission_state = "STARTING"
    assert call(client, "find", target="chair").status_code == 503      # no jobs here: nothing to wait for
    robot.adapter.mission_state = "IDLE"
    assert call(client, "find", target="chair").status_code == 200


def test_the_path_to_an_object_is_shown_before_driving(client, robot):
    assert call(client, "route").json()["result"] is None
    key = call(client, "plan", object_id="chair_1").json()["result"]["key"]
    assert robot.adapter.mission_state == "IDLE"                        # only asked, nothing moves
    route = call(client, "route").json()["result"]
    assert (route["live"], route["key"], route["points"][-1]) == (False, key, [1.0, 0.5])
    assert abs(route["length"] - 1.12) < 0.01
    call(client, "goto", object_id="chair_1")
    assert call(client, "route").json()["result"]["live"] is True       # now the one it drives
    assert call(client, "mission").json()["result"]["objective"] == {"kind": "goto", "target": "chair", "color": "red"}
    assert call(client, "plan", object_id="bottle_1").status_code == 422        # busy
    call(client, "cancel")
    assert call(client, "route").json()["result"] is None
    assert call(client, "plan", object_id="sofa_9").status_code == 422


def test_a_path_that_is_not_there_yet_is_pending(client, robot):
    key = call(client, "plan_point", x=2.0, y=1.0).json()["result"]["key"]
    robot.adapter._answers["path"]["key"] = "an older one"
    assert call(client, "route").json()["result"] == {"live": False, "key": key, "pending": True}


def test_not_under_tables_is_sent_to_the_stack(client, robot):
    assert call(client, "explore_style", tables=1).json()["result"]["tables"] is True
    assert '"tables": true' in robot.adapter.sent[-1][1]


def test_clear_trouble_reaches_the_stack(client, robot):
    assert call(client, "clear_marks").json()["result"]["text"]
    assert robot.adapter.cleared
