# limo_safety (T6)

The last layer before the motors: picks one velocity source, stops the robot in front of obstacles,
and logs every intervention.

```
/nav/teleop_cmd_vel  (100) ┐
/nav/recovery_cmd_vel (90) │
/nav/vla_cmd_vel      (50) ├─ twist_mux ─ /cmd_vel_mux ─ collision_monitor ─ /cmd_vel ─ LIMO base
/nav/nav2_cmd_vel     (10) ┘     ▲ locks /safety/estop and /safety/remote_estop (255), /safety/pause (95)
```

| Node | Does |
| --- | --- |
| `twist_mux` | highest-priority source that published in the last 0.5 s wins; `true` on `/safety/estop` (gamepad) or `/safety/remote_estop` (laptop / phone through limo_server) blocks everything until that same topic sends `false`; `true` on `/safety/pause` (limo_server `pause`) holds recovery, VLA and Nav2 but lets teleop through, so the robot can be driven by hand while a test or mission is paused |
| `collision_monitor` | stop zone 0.20 m, slowdown zone 0.50 m (40 % speed) ahead of the front edge, from `/scan`; low stop zone 0.39 m ahead from the depth camera (`/depth/low_obstacles`, things lower than the LiDAR): it stops the robot while the camera still sees them, so Nav2 plans around instead of driving into the camera's blind spot. No camera: LiDAR zones only |
| `intervention_logger` | JSON on `/safety/intervention` for every stop, slowdown, e-stop and teleop takeover during a mission |
| `cmd_vel_watchdog` | publishes one zero command when every source went silent after moving |

The LiDAR only sees the front 180°, so nothing protects the robot when it drives backwards. Nav2
never reverses (no BackUp recovery, RPP `allow_reversing: false`). The one exception is
`bump_guard` (limo_nav2, `/nav/recovery_cmd_vel`): after running into something lower than the
LiDAR it backs up at most 0.15 m at 0.1 m/s, and never further than it just drove forward, so only
along its own track. The e-stop blocks it like every other source.

## Run

```bash
ros2 launch limo_safety safety.launch.py                  # robot
ros2 launch limo_safety safety.launch.py use_sim_time:=true
```

## Config

- `config/twist_mux.yaml`: sources, priorities, timeouts, e-stop and pause locks.
- `config/collision_monitor.yaml`: zones are polygons in `base_link`. The front edge is x = 0.161 m:
  change it there (and in `limo_nav2` footprint) once T1 measured the real robot.

## Test

```bash
python3 -m pytest test        # intervention classification
```

Stop distances: `testing/limo_navigation/scripts/safety_stop.py` (T13).
