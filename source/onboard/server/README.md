# limo_server
Runs on the LIMO Pro. Exposes the robot's functions (drive, stop, odometry, LiDAR, camera, any ROS 2 topic) over HTTP and WebSocket, so the [client](../client/) can list them and call them from a laptop.

Two backends:
- **`mock`**: no robot needed. A simulated LIMO in an empty 6 × 4 m room; driving moves it, the scan sees the walls, the camera returns a generated image.
- **`ros2`**: the real robot. Publishes `/cmd_vel`, subscribes `/odom`, `/scan` and the compressed color image, and can read any topic.

# Run without the robot
```bash
pip install -e ".[test]"
python -m limo_server --backend mock          # http://127.0.0.1:8000, API page at /docs
pytest tests
```

# Run on the robot
In a venv made with `--system-site-packages` so `rclpy` from ROS 2 is visible (see M2):
```bash
source /opt/ros/$ROS_DISTRO/setup.bash
pip install -e .
python -m limo_server --backend ros2 --host 0.0.0.0 --token <secret>
```
- Start the LIMO base, LiDAR and camera drivers first (T2's `limo_bringup`).
- `--host 0.0.0.0` lets laptops on the robot's Wi-Fi connect. Always set `--token` (or `LIMO_TOKEN`) then, otherwise anyone on the network can drive the robot.
- Topic names follow the draft interface in `docs/project.md`. Change them once T2 confirms the real ones, e.g. `--topic scan=/limo/scan --topic image=/camera/rgb/image_raw/compressed`. Keys: `cmd_vel`, `odom`, `scan`, `image`.
- `snapshot` needs a `sensor_msgs/CompressedImage` topic (the camera driver's `image_transport` compressed output).
- When the safety layer (T6) exists, point `cmd_vel` at the teleop input of `twist_mux`, e.g. `--topic cmd_vel=/nav/teleop_cmd_vel`, so the collision monitor still applies.

| Option | Default | |
| ------ | ------- | - |
| `--backend` | `mock` | `mock` or `ros2` |
| `--host`, `--port` | `127.0.0.1`, `8000` | |
| `--token` | `$LIMO_TOKEN` | required by every call except `/health` |
| `--max-linear`, `--max-angular` | `0.5` m/s, `1.0` rad/s | commands are clamped to these |
| `--topic KEY=NAME` | see above | ros2 only, repeatable |

# Functions
| Category | Function | |
| -------- | -------- | - |
| system | `info()` | version, backend, robot connected, limits, driving |
| system | `topics()` | ROS 2 topics and types (mock: the planned ones) |
| system | `echo(topic, timeout=2.0)` | one message from any topic as a dict |
| motion | `drive(linear=0.0, angular=0.0, duration=0.5)` | drive for `duration` s (max 5), then stop |
| motion | `stop()` | stop now |
| sensors | `odom()` | x, y, yaw in the odom frame, current speed |
| sensors | `scan(step=1)` | LiDAR ranges (every `step`-th beam, no return = `null`) |
| sensors | `snapshot()` | latest color image, base64 |

Readonly functions (system, sensors) can also be streamed over WebSocket.

**Safety:** a command always expires. `drive` keeps publishing at 20 Hz only until its `duration` ends, then publishes zero 3 times and goes silent, so a lost client never leaves the robot driving and other velocity sources can take over. To keep driving, call `drive` again before the duration ends.

# HTTP API
| | |
| - | - |
| `GET /health` | `{"ok": true}`, no token needed |
| `GET /funcs` | every function: `name`, `category`, `doc`, `params` (`name`, `type`, `default`, `required`), `readonly` |
| `POST /call/{name}` | JSON body = keyword arguments → `{"result": ...}`; 404 unknown, 422 bad arguments, 503 data not available yet |
| `WS /stream/{name}?rate=5&args={...}` | readonly functions; sends `{"t", "result"}` or `{"t", "error"}` at `rate` Hz (max 30) |

Token: header `Authorization: Bearer <token>` (WebSocket also accepts `?token=`).

# Add a function
Write a method on `LimoFuncs` in [limo_server/funcs.py](limo_server/funcs.py) with type-hinted parameters (`float`, `int`, `bool`, `str`) and a docstring, and mark it `@expose("<category>")` (`readonly=True` if it only reads). It appears in `/funcs` and as a client method without changing the client. If it needs robot data, add a method to [backends/base.py](limo_server/backends/base.py) and implement it in both `mock.py` and `ros2.py`.

```
limo_server/
├── __main__.py       command line, starts uvicorn
├── api.py            HTTP + WebSocket endpoints
├── funcs.py          the exposed functions + MotionGuard (command timeout)
├── registry.py       @expose, argument checking and conversion
└── backends/
    ├── base.py       what a backend must provide
    ├── mock.py       simulated LIMO
    └── ros2.py       real LIMO via rclpy
```
