# limo_mapping (T4)

slam_toolbox for the LIMO: build a map of the test area once, then localize in it for every mission.

## Map

```bash
ros2 launch limo_mapping mapping.launch.py             # add use_sim_time:=true in the sim
```

Drive slowly (≤ 0.3 m/s) with the joystick through every room, close loops (come back to where you
started), then save, with mapping still running:

```bash
ros2 run limo_mapping save_map test_area --dir ~/limo_maps/test_area     # add --use-sim-time in the sim
```

This writes:
- `test_area.raw.npz`: everything the LiDAR saw. The robot looks itself up on this one.
- `test_area.pgm/.yaml`: the room without furniture, its walls as measured points. To look at.
- `test_area.posegraph/.data`: slam_toolbox's own map, for `localization.launch.py`. Only when the map was made
  in one go; a joined map has none and starts with `mapping.launch.py base_map:=<path>`.

Maps go on the team's shared storage, not in git.

### Carried away, and joining maps

slam_toolbox trusts the odometry: pick the robot up, put it down elsewhere, and it draws the room a second time
on top of the first. `sessions` sits between it and everything else:

```text
slam_toolbox: /map_slam, frame slam_map  →  sessions: /map, frame map  →  Nav2, missions, the page
```

1. **Notice.** Two scans put together with the odometry show the same room. When they do not for 1 s, the robot
   was moved (or call `/sessions/moved`). Turned slowly or slipped: every second the scan is compared with the
   last map it did fit, and three misfits in a row count as moved. A place close by (0.6 m, 12°) that fits clearly
   better is a misfit too. `score` in `/localization/status` is the fit: 1 when every point of the scan lies on a
   point of the map, half for points 7 cm off, nothing beyond 10 cm. Nothing is compared with drawn lines.
2. **Look up.** The map from before is frozen, slam_toolbox starts an empty one, and the scan is matched
   against the frozen map: first around the place close by that fitted better, then everywhere. A clear match
   lays the new part exactly on it.
3. **No match** within 8 s: the robot maps a *separate* part (1000 m off in `map`, so nothing mixes them up)
   and compares the two every 3 s. Walls connect at 90°, so only the four headings that line them up are tried.
   A clear overlap, twice in a row at the same place, joins them, and `/map/event` says which part moved and how
   far, so that missions and tagged objects move along.
4. **Moved again** while on a separate part: the part is kept (unless there is next to nothing on it), and the
   robot is looked up on all of them. Any two that overlap are joined once the robot drives where they do;
   `pieces` in `/map/sessions` is how many there still are.

Two places that fit about equally well (a square, empty room) are never joined: furniture helps here.

`/localization/status` gives `localized`, `lost` (just moved), `separate` or `searching`. Saved maps are joined with:

```bash
ros2 run limo_mapping join_maps room_a room_b both --dir ~/limo_maps
```

### Or let it explore by itself

With mapping and Nav2 running (the `mapping` job starts both), `explore` drives to the edges of the
known map until it is done, then back to where it started. Save the map afterwards as above.

```bash
ros2 run limo_mapping explore --ros-args -p mode:=full    # every place it can reach
ros2 run limo_mapping explore --ros-args -p mode:=fast    # big openings first, at most 5 min
```

No turning on the spot (`turn_in_place: false`): on this floor the wheels scrub and it hardly turns. It drives
ahead at once and then in arcs to each frontier; when stuck it backs up 0.25 m over mapped floor. `look_around_every` (s, 0: off) adds a full turn
now and then; off, as the wheels scrub on the spot and the drift checks correct the pose while it drives. Nav2 (Smac 2D, limo_nav2) plans in any
direction, the robot turns on the spot to face the path and never reverses. When stuck it turns half a
circle. On a floor where the wheels scrub too much to turn, `-p turn_in_place:=false` drives arcs only and
backs up 0.25 m when stuck, over mapped floor only.
relocalize likewise reports "ambiguous" instead of turning (`turn_when_ambiguous: false`).

| | full | fast |
| --- | --- | --- |
| goes to | every reachable frontier, nearest first, then floor the camera has not seen | the most new map per metre driven first |
| shortest frontier | 0.3 m | 0.8 m |
| at each goal | none | none |
| speed | 0.5 m/s | 0.5 m/s |
| stops | when no reachable frontier is left (or 30 min) | the same, or after 5 min |

Not the same spot twice: `scout.py` remembers what the camera has seen, where the robot has been and which goals
failed. An earlier visit close by makes a goal 3 m more expensive, and after two visits a spot is not chosen again.
The search of `target_search` uses the same planner.

A frontier is where known free space meets the unknown. It only counts if the robot can get there
through known free space at least `robot_radius` (0.22 m) from every wall: a room seen through a
gap it does not fit through, or through a window, is left alone. Goals Nav2 cannot reach are left
out. A long frontier (over 4 m) or one that bends around the robot (at the start, the unknown
behind it) is split into pieces, each with its own middle and direction: as one piece its middle
would be where the robot already stands. After reaching a goal it waits for the next map, and a
frontier that is still there after the robot stood in front of it is left out (glass, black
surfaces, too far for the LiDAR). A pause (`/safety/pause`, the Pause button of the test client)
cancels the goal; afterwards the next frontier is chosen again. Ctrl+C cancels the Nav2 goal before `explore`
stops, so the robot does not drive on to it. The frontier search is `limo_mapping/frontier.py` (numpy, tested
in `test/test_frontier.py`).

## Localize

```bash
ros2 launch limo_mapping localization.launch.py map:=$HOME/limo_maps/test_area/test_area x:=0 y:=0 yaw:=0
```

`map` is the path without extension. `x y yaw` is where the robot stands in the map at start; put it
back on the same spot as when mapping started and keep 0 0 0.

## Gyro odometry

Both launch files also start `gyro_odom`. With four-wheel differential steering the wheels slip
sideways in every turn: in the sim the robot really turns about 72° when the wheels report 90°. The
wheel odometry is good at distance but not at heading, and slam_toolbox only corrects a small error
per scan, so after one turn on the spot its pose was 75° off and every goal after that was wrong.

**Drift against the map.** Every 2 s `sessions` checks whether the scan fits the last map it fitted better a few
cm or a degree or two away (up to 20 cm and 5°). That is drift slam_toolbox let pass: it tells `gyro_odom`
(`/odom/correction`), which takes half of it off the odometry. Only the robot moves, not the map, and the next
check sees whatever is left.

**The walls as a landmark** (off: parameter `wall_heading`; it pushed the heading off in a room whose walls are not
at right angles, and the drift check against the map above does the same job). Most rooms have walls at right angles. Once a second `gyro_odom` finds the
direction of the walls in the scan (modulo 90°) and compares it with the room's on the map, learnt from the
first ten scans with clear walls. A small part of the difference is taken off the heading, so the gyro's drift
and slip never add up. Differences above 8° are left alone (a wall at another angle), and when SLAM moves the
map against the odometry (a loop closed, another map) the room is learnt anew.

**Slip, learnt from the data.** How much the wheels overstate depends on the floor and the speed, so
`gyro_odom` measures it while the robot drives: turns against the gyro (every 0.5 rad of turning), distances
against SLAM's position on the map (every 0.8 m driven straight). Wheel distances are multiplied by the
distance factor, and without a gyro the wheel heading by the turn factor. Measurements that cannot be right
(carried, a SLAM jump, wheels spinning against a wall: a distance factor outside 0.85 to 1.15) are left out. The log shows `slip: turns x0.72, distances x0.95`; the factors are kept
in `/data/odom_slip.json` (parameter `calibration_file`), so after a restart it starts from them. Delete the
file to learn anew, for example on another floor.

`gyro_odom` keeps the wheel distance and takes the heading from the IMU gyro (`/imu`, as the real
LIMO publishes it; set `imu_topic:=...` on either launch file if a robot publishes it elsewhere). While
the wheels stand still it learns the gyro's bias. It does not replace the base's
`odom -> base_footprint`; it adds a frame above it:

```text
map -> odom_fused -> odom -> base_footprint -> base_link
slam   gyro_odom     limo_base (robot) / limo_base_sim (sim)
```

slam_toolbox and the Nav2 local costmap and behaviours use `odom_fused`. `/odom_fused` has the same
pose as an `Odometry` message. If the gyro stops publishing, it logs `no gyro` and uses the wheel heading.

The real base already takes its `/odom` heading from its own gyro (limo_base: wheel distance, gyro
heading), and so does the sim with its default `odom:=limo`. There `gyro_odom` changes little; it
matters when the base's heading comes from the wheels (the sim with `odom:=wheels`, or another robot).

Check on the robot: turn it on the spot by hand 360° with the joystick and compare
`ros2 run tf2_ros tf2_echo odom_fused base_link` (should say about 360°) with
`ros2 run tf2_ros tf2_echo odom base_link`.

## Config

`config/mapping.yaml`, `config/localization.yaml`: slam_toolbox parameters (5 cm cells, LiDAR up to
6 m, a new scan every 0.2 m or 0.2 rad, odometry frame `odom_fused`).

The position comes from the LiDAR: each scan is matched against the map near where the odometry says
the robot is. The heading from `odom_fused` is trusted: on the real robot the gyro, the wheels and
slam_toolbox agreed within 1-2° over 90° turns, so a match that turns the robot more than ~10° away
from it scores low (`angle_variance_penalty` 0.05, `minimum_angle_penalty` 0.3; slam_toolbox's 1.0
and 0.9 let a match 30° off cost only 10 %, and in a busy classroom part of the map was drawn 35°
rotated). The wheel distance is trusted the same way (`distance_variance_penalty` 0.02,
`minimum_distance_penalty` 0.3: with 0.5 / 0.5 every scan could slide the pose 25 cm towards the
chair legs that fitted best, 1.9 m in 1.5 min on the robot). Loop closures only snap on clear matches (response 0.5 / 0.6), a cell is a wall only when a
quarter of the beams through it end there (`occupancy_threshold` 0.25: people walking past are not
drawn), and returns past 6 m (through windows and doors) are not used.
