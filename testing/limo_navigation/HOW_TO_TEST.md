# How to test the navigation side in the simulation

Step-by-step tests for every navigation package (T3–T13) in `limo_sim`, from a single node to the
whole mission. Each test says what to start, what to run and what you should see. The same scripts
work on the robot: leave out `use_sim_time` and the sim-only parts.

Contents: [Setup](#setup-once) · [One command](#one-command) · [Every terminal](#every-terminal) · [Unit tests](#unit-tests) ·
[Teleop](#1-teleop-t3) · [Safety](#2-safety-layer-t6) · [Mapping](#3-mapping-t4) ·
[Nav2](#4-nav2-and-return-t5-t9) · [Obstacles](#moving-objects-and-low-walls) · [Search](#5-target-search-t7) · [Adapter](#6-lightnav-0-adapter-t8) ·
[Mission](#7-whole-mission-t9-t10) · [Keep-up](#8-keep-up-t13) · [Recording](#9-demo-recording-t11) ·
[Physics variations](#physics-variations) · [Problems](#problems)

## Setup (once)

Ubuntu 24.04 (WSL on Windows) with ROS 2 Jazzy and Gazebo Harmonic, as in `simulation/README.md`.

**1. ROS packages**

```bash
sudo apt install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-twist-mux \
  ros-jazzy-teleop-twist-joy ros-jazzy-joy ros-jazzy-teleop-twist-keyboard ros-jazzy-vision-msgs \
  ros-jazzy-rosbag2-storage-mcap
```

**2. Worktrees.** Every package is on its own branch. From the repo root (on `dev`):

```bash
for p in limo_safety limo_teleop limo_mapping limo_nav2 limo_vln_adapter target_search mission_control demo_recording; do
  git worktree add .worktrees/source-$p source-$p
  git -C .worktrees/source-$p sparse-checkout set source/$p
done
git worktree add .worktrees/simulation simulation && git -C .worktrees/simulation sparse-checkout set simulation
git worktree add .worktrees/testing-limo_navigation testing-limo_navigation && \
  git -C .worktrees/testing-limo_navigation sparse-checkout set testing/limo_navigation
```

Skip any worktree you already have.

**3. One workspace that links to all of them**

```bash
REPO=/mnt/c/Users/<you>/.../limo_nav          # your repo root
mkdir -p ~/limo_ws/src && cd ~/limo_ws/src
for p in limo_safety limo_teleop limo_mapping limo_nav2 limo_vln_adapter target_search mission_control demo_recording; do
  ln -sfn $REPO/.worktrees/source-$p/source/$p .
done
ln -sfn $REPO/.worktrees/simulation/simulation/limo_sim .
ln -sfn $REPO/.worktrees/simulation/simulation/limo_sim_tools .
cd ~/limo_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
```

With `--symlink-install`, edits to Python files, launch files and configs only need a restart.
Rebuild after adding or removing files.

## One command

`scripts/run_sim.sh` starts everything for you, in the background, and stops it again:

```bash
bash scripts/run_sim.sh test all                      # tests 2, 3, 4, 5, 7, 8 one after another
bash scripts/run_sim.sh test map nav                  # only some of them ("map" first: the others use its map)
bash scripts/run_sim.sh test safety nav --sim "track_scale:=0.8" --label track0.8   # a physics variation
bash scripts/run_sim.sh mission --target bottle       # the whole stack with RViz, and send one target
```

- Each test gets a fresh sim. Results go to `results/` (the CSV names end in the label) and a
  summary to `results/summary_<label>.txt`; full logs to `~/limo_sim_logs/<date_time>/`.
- `test` uses ROS domain 42 (change with `--domain`) and every run its own Gazebo partition, so it
  does not mix with a sim you have open, or with a Gazebo server left over from an earlier run.
- Ctrl+C (or closing the terminal) stops everything it started; leftovers of an earlier run whose
  terminal was closed are cleaned up at the next start.

The same tests in the window you use for the real robot (live view, charts, STOP), with the sim
behind the robot's connector:

```bash
bash scripts/run_sim.sh connect                       # WSL: limo_server + sim_jobs.yaml on 127.0.0.1:8010
python3 scripts/run_tests.py --sim                    # Windows or WSL: press Run all
```

The sim connector also has `scene` (puts the robot on the start mark, a box down, ...), and the map
step maps by itself (`explore`, mode fast or full, as on the robot), so Run all needs nobody at the
"robot". Maps, goals and results are in
`~/limo_sim_data`. `limo_server` must be installed once (README, "One client").

What you see while it runs:

- **RViz** opens for every test (`rviz/tests.rviz`, top-down on the whole house): the SLAM map, the
  global and local costmaps, the planned path (green), the footprint (blue), the safety stop zone
  (red) and slowdown zone (orange), the LiDAR points, the robot model and a purple arrow where the
  robot *really* is in the sim. If the purple arrow and the robot model drift apart, localization is
  off. Each test opens a new RViz with its new sim, so a map from the previous test never stays on
  screen: `map` starts empty and you watch it being built, the later tests show the saved map.
  (When RViz closes it may print `std::system_error ... Invalid argument`: a known RViz exit crash
  with sim time, harmless.) Add `--gazebo` to also open the Gazebo 3D window (slows the sim), `--headless` for no window.
- **The live log** (`scripts/live_log.py`) in the terminal, also saved as `live.log` with the logs.
  Every second of sim time a status line, and every event the moment it happens (marked `>>`):

  ```text
  [  42.0 s] pose ( 1.20, -0.40,   87°) true err 0.05 m | v 0.32 w +0.10 by nav2 | goal 2.4 m left | safety ok
  [  43.4 s] >> collision monitor: slowdown (slowdown_zone)
  [  45.1 s] >> navigate_to_pose: succeeded
  [  46.0 s] >> mission: SEARCH -> LOCALIZE
  [  46.2 s] >> mission_control: robot is outside the known map: turning a full circle ...
  ```

  `by` says who is driving (teleop, vla or nav2, as twist_mux picks them). `map 85 m²` is how much
  of the SLAM map is known: in `test map` it grows while the robot explores (RViz shows the same map
  growing); it is not there in `test safety`, which runs without SLAM. Events: Nav2 goals and
  behaviours (spin, wait), recoveries, safety stops and slowdowns, e-stop, mission states, the log
  lines of mission control, target search and gyro_odom, and every warning or error of any node
  (the same message again within 10 s is counted instead of repeated).
- **The test's own lines**, e.g. `goal 3/10 at 0.5 m/s: to (-4.5, 0.5)` then
  `reached after 15.3 s: off by 0.14 m and 9.8° (really 0.25 m)`. Only these go into the summary.

The live log also works next to anything you start by hand:
`python3 scripts/live_log.py --ros-args -p use_sim_time:=true`.

The sections below do the same by hand, one terminal per part, which is easier when something fails.

## Every terminal

```bash
source /opt/ros/jazzy/setup.bash
source ~/limo_ws/install/setup.bash
cd $REPO/.worktrees/testing-limo_navigation/testing/limo_navigation    # for the test scripts
```

If `~/.bashrc` also sources another build of `limo_sim` (e.g. `simulation/install`), source
`~/limo_ws` **after** it, or you get the old robot without the variation arguments.

Most tests need these terminals:

| Terminal | Runs |
| --- | --- |
| A | the sim: `ros2 launch limo_sim sim.launch.py gui:=false rviz:=true` |
| B, C, … | the parts under test (one `ros2 launch` each) |
| last | the test script |

The sim makes `/odom` the way the real LIMO does (heading from the gyro, distance from the wheels,
so it drifts) and publishes the true pose on `/sim/ground_truth`, so the scripts can report the real error as well as the one the robot believes.
Leave `gui:=false` unless you want to watch: the Gazebo window is heavy. If the sim runs slower than
real time, everything still works, because all nodes use sim time.

Stop everything with Ctrl+C in each terminal before the next test.

## Unit tests

No sim needed:

```bash
for p in limo_safety limo_vln_adapter target_search mission_control demo_recording; do
  (cd ~/limo_ws/src/$p && python3 -m pytest -q test)
done
```

Every package should end with `passed`.

## 1. Teleop (T3)

No sim needed. Terminal B:

```bash
ros2 launch limo_teleop teleop.launch.py joy:=false
```

Terminal C, hold LB (button 4) with the left stick fully forward:

```bash
ros2 topic pub -r 20 /joy sensor_msgs/msg/Joy "{axes: [0.0, 1.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0], buttons: [0,0,0,0,1,0,0,0,0,0,0]}"
```

Terminal D: `ros2 topic echo /nav/teleop_cmd_vel`

| Do | Expect |
| --- | --- |
| as above | `linear.x: 0.5`, `angular.z: 0.5` |
| same without button 4 (`buttons` all 0) | one zero message, then nothing |
| press B: `buttons: [0,1,0,...]` | log `E-STOP on`; `ros2 topic echo /safety/estop` shows `true` every second |
| press Start: `buttons: [0,0,0,0,0,0,0,1,...]` | log `E-stop released`; `/safety/estop` `false` |

With a real gamepad, leave out `joy:=false`.

## 2. Safety layer (T6)

A: start the robot facing a wall 2.7 m away, free space behind it:

```bash
ros2 launch limo_sim sim.launch.py gui:=false rviz:=true x:=-6.5 y:=-3.0 yaw:=3.14159
```

B: `ros2 launch limo_safety safety.launch.py use_sim_time:=true`
C: `ros2 topic echo /safety/intervention`
D: `python3 scripts/safety_stop.py --speeds 0.2 0.35 0.5 --runs 5 --ros-args -p use_sim_time:=true`

The script drives at the wall through the whole chain (`/nav/teleop_cmd_vel` → twist_mux →
collision monitor), logs where the robot stopped and backs up again for the next run.

Expect:
- `PASS: smallest stop gap ...`: every gap ≥ 0.10 m (about 0.18–0.20 m in the sim).
- C shows a `slowdown` (40 % speed, e.g. `v_out [0.08, 0.0]` for 0.2) and then a `stop` for each run.
- Backing up is never blocked: `travelled` is about the same in every run, never 0.
- `results/safety_stop.csv`.

Extra checks:
- E-stop: `ros2 topic pub --once /safety/estop std_msgs/Bool "data: true"` while D is driving → the robot
  stops at once, C shows `estop`. Release with `data: false`.
- Watchdog: with only B running, `ros2 topic pub -r 10 /nav/teleop_cmd_vel geometry_msgs/Twist "{linear: {x: 0.2}}"`,
  then Ctrl+C it → `/cmd_vel_mux` gets one zero message about 0.5 s later.

## 3. Mapping (T4)

A: sim at the default spawn (`ros2 launch limo_sim sim.launch.py gui:=false rviz:=true`)
B: `ros2 launch limo_safety safety.launch.py use_sim_time:=true`
C: `ros2 launch limo_mapping mapping.launch.py use_sim_time:=true`

Drive through every room, either by hand:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/nav/teleop_cmd_vel
```

or let Nav2 drive the goal list while mapping. D: `ros2 launch limo_nav2 nav2.launch.py use_sim_time:=true`, then
first one full turn on the spot, because the LiDAR only sees the front and the map does not yet
contain the area behind the robot:

```bash
ros2 action send_goal /spin nav2_msgs/action/Spin "{target_yaw: 6.28, time_allowance: {sec: 90}}"
python3 scripts/nav_goals.py goals --goals goals_small_house.yaml --speeds 0.5 --ros-args -p use_sim_time:=true
```

(The global costmap is a 30 × 30 m window around the robot, so Nav2 can plan into rooms it has not
seen yet. Mission control does the same turn by itself when it starts outside the known map.)

In RViz, set Fixed Frame to `map` and add a Map display on `/map`: the walls must be straight and
single (a doubled wall means the robot lost track while turning). Then save, with mapping still running:

```bash
ros2 run limo_mapping save_map small_house --dir ~/limo_maps/small_house --use-sim-time
```

Expect `small_house.pgm`, `.yaml`, `.posegraph` and `.data` in `~/limo_maps/small_house`.

## 4. Nav2 and return (T5, T9)

A: sim at the default spawn
B: `ros2 launch limo_safety safety.launch.py use_sim_time:=true`
C: `ros2 launch limo_mapping localization.launch.py map:=$HOME/limo_maps/small_house/small_house use_sim_time:=true`
D: `ros2 launch limo_nav2 nav2.launch.py use_sim_time:=true`

Then:

```bash
python3 scripts/nav_goals.py goals --goals goals_small_house.yaml --speeds 0.5 0.35 --ros-args -p use_sim_time:=true
python3 scripts/nav_goals.py return --goals goals_small_house.yaml --runs 10 --ros-args -p use_sim_time:=true
```

Expect:
- `reached 20/20` for goals, `10/10` for returns.
- Goals: `pos_err_m` ≤ 0.15 m and `yaw_err_deg` ≤ 14° (0.25 rad); returns: ≤ 0.3 m.
- `true_pos_err_m` (from `/sim/ground_truth`) close to `pos_err_m`. If it is much bigger, the map
  pose is wrong, not the controller.
- The robot never drives backwards (except `bump_guard`, below).
- `results/nav_goals.csv`, `results/nav_return.csv`.

### Moving objects and low walls

Same terminals as above, robot at the start (0, 0, facing +x). `scene` sets up what a person would:

```bash
ros2 run limo_sim_tools scene box     # a 0.4 m box 1.5 m ahead
python3 scripts/obstacles.py box  --ros-args -p use_sim_time:=true
ros2 run limo_sim_tools scene gone    # take it away
python3 scripts/obstacles.py gone --ros-args -p use_sim_time:=true
ros2 run limo_sim_tools scene low     # a 6 cm board 1.5 m ahead: lower than the LiDAR
python3 scripts/obstacles.py low  --ros-args -p use_sim_time:=true
ros2 run limo_sim_tools scene stick   # a 4 cm stick instead: only the depth camera sees it
python3 scripts/obstacles.py stick --ros-args -p use_sim_time:=true
```

Expect:
- box: first `removed N virtual wall points` (a clean start), then `seen` (the global costmap has
  it), the robot drives around it to (3, 0).
- gone: on the way back the box's cells clear (`cost ... -> 0`), the robot takes the direct way.
- box and gone fail on any bump: nothing low is in the way there, so a bump is a false alarm.
- low and stick: `depth_obstacles` logs `N cells lower than the LiDAR in view` and `live_map` logs
  `depth camera: something lower than the LiDAR, N cells in the map` about 2 m before the spot; the
  robot goes around it without touching it (`seen by the depth camera`). It stays in the map when
  the robot is too close for the camera to see it (the LiDAR passes over it, so scans never clear
  it). If the camera missed it, the bump fallback below takes over.
- low with a bump: `bump_guard` logs `pushing without moving`, `the wheels slipped 0.xx m: told localization the
  robot is at (...)`, `bump 1 at (...): marked it, backing up 0.15 m`. The wall is on the board
  (x 1.45-1.55), not further: the wheels keep turning against the board, so their distance runs
  ahead. The robot backs up a little, turns and goes around the board (a wide board can take 2-3
  bumps), then reaches the goal and comes back. In RViz the marked wall shows in the costmaps.

## 5. Target search (T7)

Nav2 as in test 4, plus E: `ros2 launch limo_sim_tools stand_ins.launch.py user:=false vln:=false`.
`fake_perception` publishes `/detections` for objects the camera could see; the objects are in
`limo_sim_tools/config/objects_small_house.yaml` (bottle, cup, backpack, laptop and the real chairs).

```bash
P=$(ros2 pkg prefix target_search)/share/target_search/config/search_points_small_house.yaml
ros2 run target_search search_once bottle --points $P --ros-args -p use_sim_time:=true
ros2 run target_search search_once umbrella --points $P --ros-args -p use_sim_time:=true
```

Expect `RESULT FOUND at point N` for the bottle (try each class), and `RESULT NOT_FOUND` for
`umbrella` after all 8 points. T7 asks for ≥ 8 of 10 found: move the virtual objects in the
objects file between runs (restart E after editing).

## 6. LightNav-0 adapter (T8)

A: robot 2.3 m in front of the kitchen chairs:
`ros2 launch limo_sim sim.launch.py gui:=false rviz:=true x:=4.0 y:=0.2 yaw:=0.0`
B: `ros2 launch limo_safety safety.launch.py use_sim_time:=true`
C: `ros2 launch limo_vln_adapter adapter.launch.py use_sim_time:=true`
D: `fake_vln` alone, so you can kill it:

```bash
ros2 run limo_sim_tools fake_vln --ros-args -p use_sim_time:=true \
  -p objects_file:=$(ros2 pkg prefix limo_sim_tools)/share/limo_sim_tools/config/objects_small_house.yaml
```

E: start the approach:

```bash
ros2 topic pub --once vln/instruction std_msgs/String "data: 'Go to the chair in front and stop.'"
ros2 topic pub --once mpc/enable std_msgs/Bool "data: true"
```

Expect the robot to drive to the chair at ≤ 0.3 m/s and stop about 0.45 m in front of it, with
`vln/response` ending in `"stop": true`. Then repeat and press Ctrl+C in D halfway:
`/nav/vla_cmd_vel` gets three zero messages and the robot stops within 0.5 s (watch
`ros2 topic echo /cmd_vel`).

## 7. Whole mission (T9, T10)

A: sim at the default spawn
B: `ros2 launch limo_sim_tools stand_ins.launch.py`
C: everything else: safety, teleop, SLAM, Nav2, adapter and mission control:

```bash
ros2 launch mission_control limo_mission.launch.py use_sim_time:=true joy:=false \
  map:=$HOME/limo_maps/small_house/small_house \
  search_points:=$(ros2 pkg prefix target_search)/share/target_search/config/search_points_small_house.yaml
```

(Without `map:=` it maps while it runs.)

D: `ros2 topic echo /mission/state`
E: `ros2 topic pub --once /mission/target_class std_msgs/String "data: bottle"`

Expect the states `COMMAND → SEARCH → LOCALIZE → RETURN → ALERT → GUIDE → APPROACH → ARRIVED → IDLE`.
The robot comes back within 0.3 m of where it started before ALERT, and ends within 0.5 m of the
object. The log of C says why the approach ended (`stop flag` or `object 0.xx m away`). Missing
sound files are logged and skipped.

Also check:
- Target not in the house (`data: umbrella`) → `SEARCH → FAILED`, back at the start pose, then `IDLE`.
- A second command while a mission runs → ignored, with a warning.
- `ros2 topic pub --once /mission/cancel std_msgs/Empty` → stops at once, `IDLE`.

## 8. Keep-up (T13)

As test 7, but with B: `ros2 launch limo_sim_tools stand_ins.launch.py auto_pauses:="4,6;14,5;24,5"`
(the simulated user stops 4 s, 14 s and 24 s into GUIDE). Next to it:

```bash
python3 scripts/keep_up.py --runs 1 --ros-args -p use_sim_time:=true
```

Expect, for each stop: `stopped after x s` with x ≤ 2 s, and `resumed` once the user is back within
1 m, without a new command. `follow.wav` is logged every 10 s while waiting. You can also stop the
user by hand: `ros2 topic pub --once /sim/user/pause std_msgs/Bool "data: true"` (and `false`).

## 9. Demo recording (T11)

A: sim, B: `ros2 launch limo_sim_tools stand_ins.launch.py user:=false vln:=false`,
C: keyboard teleop on `/nav/teleop_cmd_vel` (with the safety layer) or on `/cmd_vel` (without).

```bash
ros2 run demo_recording record_demo.py --traj-id sim_0001 --target chair --out ~/limo_demos --index /tmp/index.csv --sim
```

Drive to a chair, Ctrl+C, answer `y`. Then:

```bash
ros2 run demo_recording check_bag.py ~/limo_demos/sim_0001
```

Expect `OK` with every topic of the demonstration format listed, and a new row in `/tmp/index.csv`.
`--sim` stamps the bag with sim time; without it, a slow sim fails the rate checks.

## Physics variations

The sim robot can be made different from the default, to check that nothing depends on one exact
robot. Add these to the sim command in terminal A and repeat tests 2, 4, 5 and 7:

| Argument | Effect |
| --- | --- |
| `track_scale:=0.8` | turns only 63 % of the command (the default already only 79 %, like a skid-steer robot) |
| `track_scale:=1.3` | turns about what it is told |
| `radius_scale:=1.1` | drives 10 % slower than commanded |
| `radius_scale:=0.9` | drives 11 % faster than commanded |
| `lateral_friction:=0.0` | slides outwards in curves |
| `body_mass:=6.0` | heavier, longer stopping |
| `lidar_noise:=0.03` | 3 cm LiDAR noise instead of 1 cm |
| `lidar_dropout:=0.3` | 30 % of the LiDAR returns read 0.0 instead of 12 % (dark or shiny rooms) |
| `gyro_bias:=0.002` | the heading drifts about 7° a minute while driving |
| `odom:=wheels` | `/odom` heading from the wheels too, not the gyro: much worse after turns |

In every variation `/odom` still reports the distance the wheels turned, so distance errors stay in
it, like on a badly calibrated real robot; its heading comes from the gyro and stays right (except
with `odom:=wheels` or `gyro_bias`). To see the effect alone (sim only, nothing else driving):
`python3 scripts/sim_variations.py --label <name> --ros-args -p use_sim_time:=true`.

Do not use `lateral_friction` above 0.5: the robot can no longer turn at all.

## Problems

| Symptom | Fix |
| --- | --- |
| `Package 'limo_sim' not found` / old launch arguments | source `~/limo_ws/install/setup.bash` (after any other build) |
| robot does not move at all | is `/cmd_vel` coming from the collision monitor? `ros2 topic info /cmd_vel -v`; is the e-stop on? `ros2 topic echo /safety/estop` |
| Nav2 never becomes active | is there a `/map`? `ros2 topic echo --once /map`; localization needs the map path without extension |
| `no TF map -> base_link` | mapping or localization is not running |
| search never finds anything | is B (stand-ins) running? `ros2 topic hz /detections` should be ~5 Hz |
| other teams' nodes show up | someone else on the same network: `export ROS_DOMAIN_ID=<your number>` in every terminal |
| robot stuck facing a wall | something inside 0.21 m: drive it free with teleop (backing up is allowed) |
| `Robot is out of bounds of the costmap` / `Start Coordinates ... outside bounds` | old `limo_nav2` config without the rolling global costmap: pull `source-limo_nav2` |
| robot behaves differently from the launch arguments, or two robots in RViz | a Gazebo server from an earlier run is still alive: `pkill -f "gz sim"` (or use `run_sim.sh`, which gives every run its own partition) |
| a lifecycle node stays `unconfigured` / `inactive` | the machine is too busy and a transition answer was lost; the `activate` node keeps retrying, give it a minute. `ros2 lifecycle get /bt_navigator` |
