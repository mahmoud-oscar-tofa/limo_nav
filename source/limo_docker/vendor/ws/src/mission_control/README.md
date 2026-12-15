# mission_control (T9, T10)

## Find it, tag it, come back (what the page and the app send)

`/mission/find`, JSON `{"class": "backpack", "color": "red", "vla": false, "home": true}`. Works with or without
a saved map (`map:=new`).

```
IDLE → COMMAND → SEARCH ───→ LOCALIZE → TAG → HOME → ARRIVED (result FOUND)
          │        ↑ silent, or the wrong thing
          ├→ VLA_SEARCH
          └→ DRIVE → CHECK (one on the map already: is it still there?)
```

| State | Does |
| --- | --- |
| VLA_SEARCH | LightNav-0 gets "Find the red backpack, go to it and stop." and drives. The detector decides; for a thing it has no class for, the model's stop flag does. No answer (`vln_wait`, 12 s), not found in `vla_search_time` (120 s) or the wrong thing: SEARCH |
| TAG | the object the detector put on the map within `tag_range` (0.7 m), else a tag of its own on `/objects/tag` |
| HOME | Nav2 to where the command was given. Carried away and not joined to that map yet: explores until it is |

`/mission/goto`, JSON `{"class": "backpack", "color": "red"}` (the nearest on the map), `{"id", "x", "y", ...}` or a bare
`{"x", "y"}`, then drives there: DRIVE → APPROACH → ARRIVED. `/nav/padding` (Float32) is the distance Nav2 keeps; goals
next to an object are chosen with it.

`/mission/home` (any String) drives back to where the robot first knew its place on this map (`/mission/home_pose`).

`/mission/preview`, the same JSON with a `"key"`, only asks for the path: `/mission/path` then has
`{"key", "points": [[x, y], ...], "length"}` or `{"key", "error"}`. The goals and the planner are those of DRIVE.
Answered while no mission runs. `/mission/objective` (latched) is what the last command was about:
`{"kind": "find", "target": "backpack", "color": "red"}`.

While the robot does not know where it is (`/localization/status`), a mission holds, then goes on.

## Find it, fetch the user, guide them (T9 / T10)

The original mission, with `guide_user: true` and a plain class on `/mission/target_class`:
"find the <object>" → search → come back to the user → guide them to the object. (Without `guide_user`
that topic finds the object and stays next to it.)

```
IDLE → COMMAND → SEARCH → LOCALIZE → RETURN → ALERT → GUIDE → APPROACH → ARRIVED → IDLE
                   │          │         │                 │
                   └──────────┴─────────┴─────────────────┴──→ FAILED → back to start → IDLE
```

| State | Does | Ends |
| --- | --- | --- |
| IDLE | waits for `/mission/target_class` (ignored in any other state) | command received |
| COMMAND | stores TF `map → base_link` as the start pose, publishes `/mission/start_pose` | — |
| SEARCH | `target_search` from the current search point; FOUND needs the target in `/detections` and a `/mission/target_pose` in the last 3 s (so a chair seen 8 m away, beyond the depth range, does not stop the robot) | FOUND / not found → FAILED |
| LOCALIZE | averages `/mission/target_pose` of the last 3 s; none: the nearest of the class on the object map within 4 m (`localize_map_range`) | pose, or 5 s timeout → SEARCH again (3× → FAILED) |
| RETURN | Nav2 to the start pose at 0.5 m/s | reached / failed twice → FAILED |
| ALERT | `found.wav`, 3 s | — |
| GUIDE | Nav2 at 0.35 m/s to 1.5 m in front of the object, facing it; keep-up | reached / failed twice → FAILED |
| APPROACH | `vln/instruction` + `mpc/enable` for LightNav-0 | `stop` flag, object ≤ 0.5 m, or 30 s |
| ARRIVED | stops LightNav-0, `arrived.wav`, 5 s | — |
| FAILED | back to the start pose, `failed.wav`, 5 s | — |

Every state is published on `/mission/state`, and how the last mission ended on `/mission/result`
(`{"target": "bottle", "result": "ARRIVED"}`, also FAILED or CANCELLED; both latched and repeated every
second). `/mission/cancel` (std_msgs/Empty) stops any mission.

**Never stuck for long.** A Nav2 goal (search point, return, guiding) is given up when the robot
has not got 0.25 m closer in `goal_stuck_time` (30 s) or after `goal_time` (180 s): Nav2's own
recoveries could otherwise keep it bumping into the same spot for minutes. The whole mission ends in
FAILED after `mission_timeout` (600 s), also while it waits for the user, and drives back to the start.

**Known objects.** If the target class is already on the object map (`/objects` from
`object_localization`, e.g. found while mapping), the mission skips SEARCH and LOCALIZE and guides
to the nearest one. A class that is on no map and not found at any search point ends in FAILED
after the last point.

**Pause.** `/safety/pause` (std_msgs/Bool, latched; the test client's Pause button) holds Nav2 and the
VLN in twist_mux. The mission also stops its Nav2 task and the VLN, waits, and once the pause is off
runs the same state again (the search goes on from the point it was at). Cancel still works while
paused. Teleop is not held, so you can drive the robot by hand meanwhile.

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
