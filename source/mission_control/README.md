# mission_control (T9, T10)

The mission: "find the <object>" → search → come back to the user → guide them to the object.

```
IDLE → COMMAND → SEARCH → LOCALIZE → RETURN → ALERT → GUIDE → APPROACH → ARRIVED → IDLE
                   │          │         │                 │
                   └──────────┴─────────┴─────────────────┴──→ FAILED → back to start → IDLE
```

| State | Does | Ends |
| --- | --- | --- |
| IDLE | waits for `/mission/target_class` (ignored in any other state) | command received |
| COMMAND | stores TF `map → base_link` as the start pose, publishes `/mission/start_pose` | — |
| SEARCH | `target_search` from the current search point | FOUND / not found → FAILED |
| LOCALIZE | averages `/mission/target_pose` of the last 3 s | pose, or 5 s timeout → SEARCH again (3× → FAILED) |
| RETURN | Nav2 to the start pose at 0.5 m/s | reached / failed twice → FAILED |
| ALERT | `found.wav`, 3 s | — |
| GUIDE | Nav2 at 0.35 m/s to 1.5 m in front of the object, facing it; keep-up | reached / failed twice → FAILED |
| APPROACH | `vln/instruction` + `mpc/enable` for LightNav-0 | `stop` flag, object ≤ 0.5 m, or 30 s |
| ARRIVED | stops LightNav-0, `arrived.wav`, 5 s | — |
| FAILED | back to the start pose, `failed.wav`, 5 s | — |

Every state is published on `/mission/state`, and how the last mission ended on `/mission/result`
(`{"target": "bottle", "result": "ARRIVED"}`, also FAILED or CANCELLED; both latched and repeated every
second). `/mission/cancel` (std_msgs/Empty) stops any mission.

**Hand-over point.** The point 1.5 m in front of the object on the side the robot comes from. If
that is inside an obstacle or has no clear view of the object on the global costmap, it tries
other sides in 30° steps, then 1.2 m and 1.0 m.

**Keep-up.** User farther than 1.5 m or not seen (`/user/distance` NaN or silent for 1 s) → cancel
the goal and wait, `follow.wav` every 10 s; user within 1.0 m → resend the goal. The LIMO LiDAR
cannot see behind the robot, so if user tracking uses the camera (turn-and-check), set
`turn_and_check: true`: every 3 m the robot turns round so the camera can see the user.

## Run

```bash
ros2 launch mission_control limo_mission.launch.py map:=$HOME/limo_maps/test_area/test_area
ros2 topic pub --once /mission/target_class std_msgs/String "data: bottle"
```

Starts safety, teleop, slam_toolbox localization (or mapping without `map:=`), Nav2, the LightNav-0
adapter and mission control. Oscar's nodes start from their own launch files.

## Config

`config/mission.yaml`: speeds, distances and timeouts (the fixed values of `docs/issues.md`).
Sounds: `sounds/README.md`.

## Test

```bash
python3 -m pytest test        # keep-up rule, hand-over point
```
