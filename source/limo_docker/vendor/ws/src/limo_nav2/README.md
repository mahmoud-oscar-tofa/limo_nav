# limo_nav2 (T5)

Nav2 for the LIMO, tuned for a robot that cannot see behind it (front-only LiDAR) and turns by
skidding, plus three nodes of its own: `live_map` keeps the map up to date and clean,
`depth_obstacles` finds obstacles lower than the LiDAR with the depth camera, and `bump_guard`
handles the ones nothing saw.

- No turning on the spot: on the real LIMO the wheels scrub and it barely turns (told 0.89 rad,
  the scans showed 0.04), and SLAM drew the walls twice at different angles. Planner: Smac
  Hybrid-A* with Reeds-Shepp moves (arcs of at least 0.45 m radius, reverses with a penalty, like a
  car's 3-point turn). Controller: Regulated Pure Pursuit at 0.5 m/s and 10 Hz,
  `use_rotate_to_heading: false`, `allow_reversing: true` (only where the planned path reverses,
  0.1 m/s at most through the velocity smoother). `yaw_goal_tolerance` 0.6 rad: the heading at the
  goal comes from the path, not from a turn there.
- Behavior tree `behavior_trees/navigate_to_pose.xml`: keeps the path while it is valid, for at
  most 5 s (replanning every second let the path flip between two ways around an obstacle, and the
  robot turned back and forth); recoveries are clear costmaps and wait 1 s (no spin), at most
  4 rounds, and the controller gives up after 10 s without 0.3 m of progress. No BackUp in the
  tree: the robot cannot see behind it. `behavior_server` has a `backup` behaviour only for
  `limo_mapping explore`, which backs up 0.25 m (along the track it has just driven) when it is
  stuck. `spin` stays in `behavior_server` for the opt-in turns (`turn_in_place` in explore,
  `search_spin` in mission control), off by default.
- Global costmap: a 30 × 30 m window around the robot, not the size of the SLAM map, so it can plan
  while mapping into rooms not seen yet (and the robot is never "outside the costmap").
- Local costmap and behaviours (spin) use `odom_fused` from `limo_mapping gyro_odom` (heading from
  the gyro), because the wheels overstate every turn by about 20 %.
- Started by `limo_mapping activate`, which retries until every node is active (nav2's
  lifecycle_manager can hang for ever on a busy machine).
- Output: `/nav/nav2_cmd_vel` (through the velocity smoother), the lowest-priority input of `limo_safety`.
- Global costmap static layer: `/map_live` (below), not slam_toolbox's `/map`. Both obstacle layers
  also clear from `/scan_clearing` and mark from `/depth/obstacles`. Local costmap: `virtual_layer`
  (`/nav/virtual_map`) first.
- Speed: `FollowPath.desired_linear_vel` is changed at runtime by mission control
  (0.5 search/return, 0.35 guiding).

## Moving objects (`live_map`)

slam_toolbox's map keeps what stood there while mapping. A box carried away since stays an obstacle
in `/map`, and Nav2's obstacle layer cannot clear a static map, so the robot would plan around it for
ever. `live_map` traces every other scan through the map: an occupied cell that beams pass straight
through (and end at least 0.3 m behind) gets a vote, and after 10 scans (2 s in view) it is free in
`/map_live`. As soon as a beam ends on it again it is an obstacle again. Only thin crossings vote, at
most 0.15 m of occupied cells along a beam, so a beam that grazes a wall lengthwise when the
localization is a few cm off does not erase the wall.

Noise: a lone unknown cell in free space (a gap between beams) is free in `/map_live`. Occupied spots of one or two
cells stay: the leg of a chair looks like that. A stray return goes once
`votes` scans have seen through it.

New objects: a free cell on which beams end (+2 per traced scan, -1 for each scan passing through it)
is an obstacle in `/map_live` from 5, so the map (and the test client's map view) shows what has
changed since mapping. Cells within 10 cm of the map's walls never count: with the localization a
few cm off, beam ends next to a wall would otherwise thicken it. The obstacle layers also mark new
objects from `/scan`. To clear them again once
they have gone, every beam must clear up to where it ends, but the real LiDAR gives 0.0 for "no
return", which Nav2 ignores: beams into open space never cleared. `/scan_clearing` turns runs of 5 or
more such beams into inf, which the obstacle layers (`inf_is_valid`) trace as free up to 3.5 m.
Single 0.0 beams (12 % of all beams on the real robot: dark, shiny or glancing surfaces) stay ignored,
and Nav2 clears before it marks, so whatever `/scan` sees stays marked.

## Lower than the LiDAR (`depth_obstacles`)

The LiDAR scans one plane, 11.6 cm over the floor: a stick, a board or a cable channel lies under it.
`depth_obstacles` turns the depth image (5 Hz, every 3rd pixel) into points on the robot
(`base_footprint`), fits the floor in every frame (the camera is never mounted perfectly, and the
robot rocks when it brakes: at 2 m, 1° is 3.5 cm) and sorts 5 cm cells within 1.5 m (farther, the
noise on a speckled floor made phantom obstacles; the robot looks again as it comes closer):

| Topic | Cells | Used by |
|---|---|---|
| `/depth/obstacles` | something 1.5-28 cm over the floor (+0.6 cm per m away: depth noise grows; the LIMO is 25 cm tall), ≥ 4 points | both obstacle layers (mark and clear) |
| `/depth/low_obstacles` | the part of those with no point near the LiDAR's height (from TF) | `live_map` (lethal after ~3 frames that agree, `low_votes` 6), the collision monitor's low stop zone |
| `/depth/floor` | only floor | both obstacle layers (clear), `live_map` |

`live_map` keeps low obstacles in `/map_live` and `/nav/virtual_map` (+2 per frame that shows one,
-1 per frame that shows floor there): the LiDAR passes over them, so its clearing would erase them
from the obstacle layers, and from about 0.35 m the camera no longer sees the floor in front of the
robot. Same topics on the real robot (limo_docker's `camera` service, Orbbec's driver); there the depth
lens has its own `/camera/depth/camera_info`, which the node uses once it comes (the simulation has only
the colour one). The depth image is subscribed reliable when the driver publishes it reliable, so a frame
that loses a UDP fragment between containers is sent again. Without a camera the node waits and
`bump_guard` remains the fallback.

## Getting free (`bump_guard`)

Two ways the robot can end up commanded to drive but not moving:

- **A wall lower than the LiDAR.** The LiDAR is 0.116 m above the floor. A doorstep or a low board is
  invisible to it, to the costmaps and to the safety layer: Nav2 drives into it and the robot stands
  still while the wheels push (and may spin, so the wheel distance can even claim it moves). Noticed:
  for 1.5 s Nav2 or VLA command at least 0.08 m/s forward with little turning (`/cmd_vel_mux`), the
  safety layer lets it through, but what is ahead in the scan comes closer by less than 30 % of the
  distance the base was told to drive (corrected for a small turn, with the gyro heading), and
  in the last 0.6 s it did not come closer at all. While it turns more than 0.2 rad/s or 0.15 rad in
  the window nothing is judged: comparing scans is unreliable then (a false bump in the sim). Then a virtual
  wall across the front of the robot goes on `/nav/bump` (map frame); `live_map` makes it lethal in
  `/map_live` and `/nav/virtual_map`, so the planner and the controller avoid it from then on, and
  scans never clear it. The wall goes where the scan says the robot is (its pose before it started
  pushing plus how far the scan came closer), not where the wheels say: they slip while it pushes
  (in the sim the wheel pose ran 0.2 m past the board). That pose also goes to slam_toolbox on
  `/initialpose` (as RViz's "2D Pose Estimate"; `relocalize: false` turns it off), so Nav2 does not
  think the robot is already inside the wall it just marked.
- **Held by the safety layer.** Nav2 plans past a corner, the collision monitor's stop zone (0.20 m
  ahead, 0.21 m around when turning on the spot) catches it, and Nav2 keeps commanding into it: not
  even a turn gets through. Noticed: motion commanded for 2 s while the collision monitor stops
  (`/safety/collision_monitor_state`). Nothing to mark: the obstacle is in the costmaps already.

Either way it backs up 0.15 m at 0.1 m/s on `/nav/recovery_cmd_vel` (twist_mux priority 90: above Nav2
and VLA, below the gamepad; the e-stop still blocks it). Never further than it just drove forward, so
it only reverses along its own track, which it has just left free. This is the only reversing in the
stack. Nav2 then has room to turn and replans (once per second). A wider board can take a few bumps:
each one marks 0.26 m. Nothing happens while the gamepad drives (the person sees what the robot
cannot).

The inflation radius is 0.45 m (T5 said 0.25): with 0.25 the planner passed corners close enough for
the stop zone to catch them (seen in the sim with a box in the way). Doorways of 0.7-0.8 m stay
passable.

Furniture: where the camera recognised a chair, a couch or the like (`/objects`), the floor under it is occupied in
`/map_live`, at most 0.3 m around its middle. It is not drawn in `/map/clean`.

Narrow gaps: where two obstacles stand less than `min_gap` (0.5 m, "Narrowest gap" on the page, `/nav/min_gap`) apart,
`live_map` fills the space between them in `/map_live`, so the planner never goes between the legs of a chair or a
table. Doorways stay open. This does not bind the gamepad or LightNav-0: they do not use the planner.

Padding: both costmaps' `footprint_padding` (0.05 m) is set from the operator's page ("Distance to walls"); the
server raises the inflation radius along with it above 5 cm. `/map/clean` has only the measured points of the walls,
for showing the room; Nav2 plans on `/map_live`, with the furniture. No wall is ever redrawn as a line.

```bash
ros2 service call /live_map/clear_virtual std_srvs/srv/Trigger    # forget every virtual wall and low obstacle
python3 -m pytest test/                                            # the logic, without ROS
```

Tested in the simulation with `testing/limo_navigation/scripts/obstacles.py` (a box that is taken away,
a 6 cm board across the way).

## Run

Needs a map from `limo_mapping` (mapping or localization running):

```bash
ros2 launch limo_nav2 nav2.launch.py                       # add use_sim_time:=true in the sim
```

Send a goal with RViz's "2D Goal Pose", or `nav2_simple_commander`.

## Config

`config/nav2_params.yaml`. The footprint (`[[0.161, 0.11], ...]`) must match the real robot (T1).
