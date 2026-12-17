# limo_server
Runs on the LIMO Pro. Exposes the robot's functions (drive, stop, odometry, LiDAR, camera, any ROS 2 topic) over HTTP and WebSocket, so the [client](../client/) can list them and call them from a laptop.

Two robot adapters (`--backend`):
- **`mock`**: no robot needed. A simulated LIMO in an empty 6 × 4 m room; driving moves it, the scan sees the walls, the camera returns a generated image.
- **`ros2`**: the real robot. Publishes `/cmd_vel`, subscribes `/odom`, `/scan` and the compressed color image, and can read any topic.

# Run without the robot
```bash
pip install -e ".[test]"
python -m limo_server --backend mock          # http://127.0.0.1:8000, API page at /docs
pytest tests
```

# Run on the robot
Normally in the robot container: [source/limo_docker](../../limo_docker/) (`docker compose up -d --build`), which starts it with the jobs below. By hand:

In a venv made with `--system-site-packages` so `rclpy` from ROS 2 is visible (see M2):
```bash
source /opt/ros/$ROS_DISTRO/setup.bash
pip install -e .
python -m limo_server --backend ros2 --host 0.0.0.0 --token <secret>
```
- Start the LIMO base, LiDAR and camera drivers first (T2's `limo_bringup`).
- `--host 0.0.0.0` lets laptops on the robot's Wi-Fi connect. Always set `--token` (or `LIMO_TOKEN`) then, otherwise anyone on the network can drive the robot.
- Topic names follow the draft interface in `docs/project.md`. Change them once T2 confirms the real ones, e.g. `--topic scan=/limo/scan --topic image=/camera/rgb/image_raw/compressed`. Keys: `cmd_vel`, `base` (zero goes here during the e-stop, `/cmd_vel`), `estop` (`/safety/remote_estop`), `odom`, `scan`, `image`.
- `snapshot` needs a `sensor_msgs/CompressedImage` topic (the camera driver's `image_transport` compressed output).
- When the safety layer (T6) exists, point `cmd_vel` at the teleop input of `twist_mux`, e.g. `--topic cmd_vel=/nav/teleop_cmd_vel`, so the collision monitor still applies.

| Option | Default | |
| ------ | ------- | - |
| `--backend` | `mock` | `mock` or `ros2` |
| `--host`, `--port` | `127.0.0.1`, `8000` | |
| `--token` | `$LIMO_TOKEN` | required by every call except `/health` |
| `--max-linear`, `--max-angular` | `0.5` m/s, `1.0` rad/s | commands are clamped to these |
| `--topic KEY=NAME` | see above | ros2 only, repeatable |
| `--name` | `$LIMO_NAME` or the hostname | what laptops see when they look for robots |
| `--ui DIR` | `$LIMO_UI_DIR` | the operator's web page, served at `/ui/` |
| `--app DIR` | `$LIMO_APP_DIR` | the Flutter app's web build, served at `/app/` |
| `--settings FILE` | `$LIMO_SETTINGS` | remembers the padding and the VLA address |
| `--jobs FILE` | none | jobs clients may start (below) |
| `--watchdog` | from the jobs file, 3 s | 0 = off |
| `--discovery-port`, `--no-discovery` | UDP `8001` | answers `limo?` broadcasts |

# Functions
| Category | Function | |
| -------- | -------- | - |
| system | `info()` | version, backend, robot connected, limits, driving |
| system | `topics()` | ROS 2 topics and types (mock: the planned ones) |
| system | `echo(topic, timeout=2.0)` | one message from any topic as a dict |
| motion | `drive(linear=0.0, angular=0.0, duration=0.5)` | drive for `duration` s (max 5), then stop |
| motion | `stop()` | stop now |
| navigation | `min_gap(width=-1)` | the narrowest opening Nav2 plans through, 0 to 0.65 m (0.5): it stays out from between chair and table legs; remembered |
| navigation | `padding(distance=-1)` | extra distance Nav2 keeps to walls and everything else, 0 to 0.3 m (both costmaps' `footprint_padding`); kept and given to Nav2 again after every restart; without `distance` only reports it. 0: the robot may push things (both stop zones and the costmaps' obstacle layers off, only walls block). `clearance` is its old name |
| navigation | `vla(url="")` | where LightNav-0 runs (`ws://<gpu host>:8051`, `off` forgets it) and its status |
| mission | `command(text, vla=false)` | in words: "find the red backpack", "go to the red backpack", "stop" |
| mission | `find(target, vla=false, home=true, lead=false, revisit=false)` | find the first that fits, tag it, come back; revisit: then drive to it again and park 5 cm from it; starts what it needs, no map needed |
| mission | `go_to(target)`, `goto(object_id, vla)`, `goto_point(x, y, vla)` | drive to something on the map; vla=true: LightNav-0 drives, Nav2 takes over when it fails |
| mission | `go_home()` | back to where the robot was when this map began |
| navigation | `explore_style(open, big, views, wide, straight, tables)` | how mapping and finding pick where to go next, wide: paths through open space, tables: never under a table (1 on, 0 off) |
| mission | `set_home()` | the start is where the robot is now (the map stays) |
| mission | `plan(object_id)`, `plan_point(x, y)`, `route()` | the path `goto` would take, without driving; while it drives, the one it is on |
| mission | `cancel()`, `mission()` | stop it; its state and how the last one ended |
| map | `maps()`, `map(since=0)`, `walls()` | saved maps; the current map; always empty (the map is points, not lines) |
| map | `localization()`, `moved()` | does the robot know where it is; "I have just carried it elsewhere" |
| map | `clear_marks()` | forget the trouble zones (where it got stuck), the walls it marked after bumping and the depth camera's low obstacles |
| safety | `estop(on=true)` | e-stop: blocks every velocity source, cancels Nav2 goals and the mission, zero to the base; `on=false` releases |
| jobs | `jobs()` | the jobs this robot can run and their state (with `--jobs`) |
| jobs | `run(name, params="")` | start a job; `params` e.g. `"runs=3 map=lab"` |
| jobs | `halt(name="", kind="")` | stop a job, all jobs, or all of a kind (`stack` / `task`) |
| jobs | `monitor(since=0)` | job log lines from `since`, job states, e-stop; also the watchdog's heartbeat |
| sensors | `odom()` | x, y, yaw in the odom frame, current speed |
| sensors | `scan(step=1)` | LiDAR ranges (every `step`-th beam, no return = `null`) |
| sensors | `snapshot()` | latest color image, base64 |
| sensors | `objects()` | objects found on the map (object_localization): `id`, `class_id`, `score`, `x`, `y`, `z`, `size` in m, `photo` (the key for `GET /photo/<key>`); also in `live()` |

Readonly functions (system, sensors) can also be streamed over WebSocket.

**E-stop:** `estop()` publishes `true` on `/safety/remote_estop` (a twist_mux lock of its own in limo_safety, separate from the gamepad's), publishes zero on `/cmd_vel` at 20 Hz until released, cancels every Nav2 motion goal and publishes `/mission/cancel`. `drive` is refused while it is on.

**Jobs** ([limo_server/jobs.py](limo_server/jobs.py)): with `--jobs FILE` clients can start the commands in that file and nothing else; they may only fill in the params the file declares (letters, digits, `_ . , / -`). Each part runs in its own process group and is stopped with SIGINT, then SIGTERM, then SIGKILL. While a `task` job runs, a client must call `monitor` at least every `watchdog` s; otherwise the server turns the e-stop on and halts every task.

**Discovery** ([limo_server/discovery.py](limo_server/discovery.py)): a UDP broadcast `limo?` to port 8001 is answered with `{"limo": 1, "name", "port", "backend", "auth", "estop", ...}`; no token is revealed.

**Safety:** a command always expires. `drive` keeps publishing at 20 Hz only until its `duration` ends, then publishes zero 3 times and goes silent, so a lost client never leaves the robot driving and other velocity sources can take over. To keep driving, call `drive` again before the duration ends.

# HTTP API
| | |
| - | - |
| `GET /health` | `{"ok": true, "name", "estop", ...}`, no token needed |
| `GET /stop` | a page with a big STOP button (phone); asks the token once |
| `GET /funcs` | every function: `name`, `category`, `doc`, `params` (`name`, `type`, `default`, `required`), `readonly` |
| `POST /call/{name}` | JSON body = keyword arguments → `{"result": ...}`; 404 unknown, 422 bad arguments, 503 data not available yet |
| `GET /photo/<key>` | the picture of an object (its `photo` in `objects()`); 404 without one |
| `GET /map?since=<version>` | the map: cells zlib-compressed, the rest as JSON in the header `X-Map`; 204 when unchanged. `&layer=obstacles`: the one Nav2 plans on, with furniture and closed gaps |
| `WS /ws/video` | every new camera image, as the camera compressed it (4 bytes frame number in front) |
| `WS /ws/lidar` | every new scan, binary: where the LiDAR and the robot were on the map, then 2 bytes per beam (mm) |
| `WS /ws/state` | JSON, only what changed: pose, objects, detections, mission, route, localization, jobs, log, ... |
| `WS /stream/{name}?rate=5&args={...}` | readonly functions; sends `{"t", "result"}` or `{"t", "error"}` at `rate` Hz (max 30) |

Video and LiDAR are never queued: the client answers each message with a short one, and with two
unanswered the server waits and then sends the newest there is. On `/ws/state` the client sends
something every second, which is also the jobs' watchdog heartbeat. The exact layout is in
[limo_server/api/streams.py](limo_server/api/streams.py).

Token: header `Authorization: Bearer <token>` (WebSocket also accepts `?token=`).

# Add a function
Write a method on the controller it belongs to in [limo_server/controllers/](limo_server/controllers/) with type-hinted parameters (`float`, `int`, `bool`, `str`) and a docstring, and mark it `@expose("<category>")` (`readonly=True` if it only reads). It appears in `/funcs` and as a client method without changing the client. If it needs robot data, add a method to [adapters/base.py](limo_server/adapters/base.py) and implement it in both `mock.py` and `ros2.py`.

`api` only calls controllers, controllers only call an adapter, and only `adapters/ros2.py` knows ROS 2. Another robot is another adapter.

```
limo_server/
├── __main__.py       command line, starts uvicorn
├── api/              HTTP + WebSocket endpoints (app.py), pushed streams (streams.py), STOP page
├── controllers/      the exposed functions: motion (drive, e-stop), navigation (padding, VLA), missions, maps, sensors, system
├── settings.py       what is remembered across restarts
├── targets.py        "find the red bag" -> find, backpack, red
├── jobs.py           jobs file, start / halt / log, watchdog
├── discovery.py      answers "limo?" on UDP 8001
├── registry.py       @expose, argument checking and conversion
└── adapters/
    ├── base.py       what a robot adapter must provide
    ├── mock.py       simulated LIMO
    └── ros2.py       real LIMO via rclpy
```
