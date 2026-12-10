# Navigation tests (T13)

Tests for the safety layer (T6), Nav2 (T5), returning to the start (T9) and keep-up while guiding
(T10). The scripts run unchanged on the robot and in the simulation; the results below are from the
simulation until the robot sessions (S5) are done.

Step-by-step instructions for every test in the simulation: [HOW_TO_TEST.md](HOW_TO_TEST.md).
To run them all automatically: `bash scripts/run_sim.sh test all` (see [One command](HOW_TO_TEST.md#one-command)).
All of them one after another in one window with charts, on the real robot or the simulation (the
same client, only the connector differs): `python3 scripts/run_tests.py` ([below](#one-client-robot-or-simulation));
single jobs on the robot: `python3 scripts/run_irl.py`.

| Script | Measures | Pass (issues.md) |
| --- | --- | --- |
| `scripts/safety_stop.py` | gap left in front of an obstacle when the collision monitor stops the robot, at 0.2 / 0.35 / 0.5 m/s | never < 0.10 m |
| `scripts/nav_goals.py goals` | final position and heading error of Nav2 goals at 0.5 and 0.35 m/s | ≤ 0.15 m, ≤ 0.25 rad (T5) |
| `scripts/nav_goals.py return` | error when coming back to the start pose | ≤ 0.3 m (T9) |
| `scripts/keep_up.py` | time until the robot stops after the user falls behind, and that it resumes | stop ≤ 2 s |
| `scripts/obstacles.py` | a box is seen and driven around; once it is gone the costmap is free there again; a board and a stick lower than the LiDAR are marked (the depth camera, or `bump_guard` after running into them) and passed | all four |
| `scripts/sim_variations.py` | simulation only: how much the robot really moves for a command under a physics variation | — |

Results are written as CSV to `results/`.

## Procedure

### Robot

#### One client, robot or simulation

The robot runs everything in the container from `source/limo_docker` (setup in its README): the
connector `limo_server` with the jobs in `jobs.yaml`. The simulation has the same connector with the
same jobs, `sim_jobs.yaml`. So the test client is the same for both:

```bash
python3 scripts/run_tests.py                  # the connection window: simulation or real robot
python3 scripts/run_tests.py --only safety nav

bash scripts/run_sim.sh connect               # WSL: the simulated robot behind its connector
python3 scripts/run_tests.py --sim            # Windows or WSL: straight to http://127.0.0.1:8010
```

The connection window asks for **Simulation** or **Real robot**, the address and the token, and
remembers them (`~/.limo_tests.json`; untick "remember the token" to keep the robot's token out of
it). For the robot, **Find robots** looks on the network (broadcast, then a scan) and the address
gets port 8000 when you leave it out. **Connection** at the top right of the test window brings it
back, to switch between the simulation and the robot. `--sim` or `--url ... --token ...` skip it.

Steps: check, safety, map, nav, obstacles, mission, keep-up. Each one says how to set up the scene
and waits for **Start**. The map step's `mode` picks how the map is made: `fast` (the robot maps the
big open parts first, about 5 min), `full` (it drives to every place it can reach) or `manual` (you
drive it with the gamepad). The simulation's connector has one job more: `scene` puts the robot on the
start mark, puts a box down or takes it away (what you do by hand at the real robot). Where the
connector has it the client runs it, where not it asks you; with it **Run all** runs every step
unattended.

The window looks like urban-scout (light or dark like the system, `--theme` to choose): the tests on
the left; in the middle the live view (the map being built, the LiDAR and the path, in the map frame
once there is a map) with the drive controls under it and the log under that; on the right the camera
with the detection boxes, and a chart per test (stop gaps, goal errors, return errors, obstacles,
keep-up stop times, with the pass line) and a table of every measurement.

- **Pause** (button or P) holds Nav2, the mission and the VLA where they are and the tests wait;
  **Resume** goes on where they were. Driving by hand still works while paused.
- **Drive by hand**: hold W A S D or the arrow keys (not while typing in a field), or the arrows
  under the live view; speed 0.1 to 0.5 m/s. The robot stops 0.5 s after you let go (on a slow
  link up to 1.5 s: each command lasts a bit longer than the next one takes to arrive, so the robot
  does not stop and start).
- **Nav2 keeps ... m from obstacles** (next to the speed): the smallest gap Nav2 plans and drives
  with, 0.01 to 0.30 m. The robot keeps it and gives it to Nav2 again whenever it restarts; it is
  saved here too and sent at every connect. Driving by hand is not affected (the safety layer's
  0.20 m stop zone guards that).
- **Ping**: the status line shows the round trip to the robot. Every timeout follows it (three
  times the slowest recent one), so a slow but working link is not taken for a lost one, and a
  separate heartbeat keeps the robot's 3 s watchdog fed when one answer is slow.
- **View** turns every panel and layer on or off (saved in `~/.limo_tests.json`). Background numbers
  (position and speed, running jobs) are off by default.
- **The log** shows only the test that runs now by default; pick another operation, all of them, a
  source (job), a level or type text to find. Routine ROS lines (path updates, map resizes, solver
  notes) stay hidden unless you tick "routine lines".
- The map and the camera need Pillow (`pip install pillow`; Ubuntu: `sudo apt install python3-pil.imagetk`). Results go to `results/<robot>_<time>/`. **STOP is always on screen**: the
red bar, and a small STOP window that stays above every other window and cannot be closed; Space or
Esc, Ctrl+C and closing the window stop too. If the window freezes it stops the robot itself, and if
the laptop goes quiet for 3 s the robot does. Needs tkinter (`sudo apt install python3-tk` on Ubuntu;
included on Windows). The charts need the robot updated since the tests print `RESULT` lines
(`git pull && bash setup.sh` on the robot).

`run_sim.sh connect` needs `limo_server` once: `python3 -m venv --system-site-packages
~/venvs/limo_server && ~/venvs/limo_server/bin/pip install -e <repo>/source/onboard/server`. Its maps,
goals and results are in `~/limo_sim_data` (like `/data` on the robot); options `--port`, `--sim
"<sim args>"`, `--gazebo`, `--headless` (no RViz). ROS discovery stays on this machine
(`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, domain 42; `LIMO_DISCOVERY=SUBNET` to change it): with
SUBNET, WSL2's networking lost part of the graph after a while. A terminal that should see the sim's
topics needs `export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Fast DDS runs over UDP
only (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`; `LIMO_DDS_TRANSPORTS=DEFAULT` for shared memory again): on a
busy machine its shared-memory transport lost wake-ups, so Nav2 took a goal and sat on it.
Under WSL2 the sim renders on the GPU (Mesa's d3d12 driver, the NVIDIA card): on the CPU, Gazebo
took 600 % CPU and ran at 0.36x real time, so Nav2's control loop fell to 4 Hz and TF lookups failed;
on the GPU it takes 75 % and runs at 1.0x. `LIMO_SIM_GPU=false` renders on the CPU again.

One job at a time, in the terminal:

```bash
python3 scripts/run_irl.py        # finds the robots, asks which one, then starts / stops jobs
```

It lists the jobs (safety, mapping, save_map, localization, test_safety, test_nav, test_return,
test_obstacles, mission, find, test_keepup) and shows their output live. **SPACE, `s`, Enter or Ctrl+C = STOP** at any
moment: e-stop on, goals and mission cancelled, tests halted; `r` releases it. If the laptop goes
quiet for 3 s the robot stops by itself. Phone STOP button: `http://<robot-ip>:8000/stop`. Results are
written on the robot to `source/limo_docker/data/results/`.

The steps below are what the jobs do; by hand (ROS 2 on the robot) they are:

1. Bring up the robot, `limo_safety` and the joystick (`limo_teleop`). For the Nav2 and keep-up tests
   also `limo_mapping` localization on the test-area map and `limo_nav2` (or the whole system with
   `mission_control limo_mission.launch.py`).
2. **Safety**: put the robot 2–3 m in front of a box, facing it, free space behind.
   `python3 scripts/safety_stop.py --runs 5`. Check a few gaps with a tape measure: the script
   measures with the LiDAR.
3. **Nav2**: write the goals of the test area to a yaml (like `goals_small_house.yaml`), mark them on
   the floor with tape. `python3 scripts/nav_goals.py goals --goals <file> --speeds 0.5 0.35`.
   Measure the distance from the tape mark to the robot centre after each goal.
4. **Return**: `python3 scripts/nav_goals.py return --goals <file> --runs 10`; tape mark at the start.
5. **Keep-up**: run a mission with a person following; the person stops at 3 points along the route.
   `python3 scripts/keep_up.py --runs 5` next to it.

### Simulation

All scripts take `--ros-args -p use_sim_time:=true`. The sim's default `odom:=limo` makes `/odom` the
way the real LIMO does (heading from the gyro, distance from the wheels, so it drifts) and puts the
true pose on `/sim/ground_truth`; `nav_goals.py` then also reports the true error (`true_pos_err_m`),
not only the error the robot believes.

Physics variations (see `simulation/README.md`), to check nothing depends on one exact robot:

| Variation | Effect measured with `sim_variations.py` |
| --- | --- |
| default | straight exact; turns only 79 % of the command (skid steering) |
| `track_scale:=0.8` | turns 63 % of the command |
| `track_scale:=1.3` | turns 103 % |
| `radius_scale:=1.1` | drives 10 % slower than commanded |
| `radius_scale:=0.9` | drives 11 % faster |
| `lateral_friction:=0.0` | slides outwards in curves |
| `lateral_friction:=1.0` | cannot turn at all: not a realistic floor, not used |

`/odom` takes its distance from the wheels, so distance errors stay in it in every variation; its
heading comes from the gyro, like on the real LIMO (`odom:=wheels`: from the wheels, wrong by the
turn amounts above). Everything that steers must use the map pose (slam_toolbox), not `/odom` alone.

#### Objects in the sim

The `objects` job (autostart) runs the real YOLO26 on the sim camera and puts what it finds on the map,
like on the robot. Once, in WSL (the model and ONNX Runtime are not in git or in ROS):

```bash
sudo apt install python3-pip python3-venv
pip install --user --break-system-packages onnxruntime "numpy<2"
python3 -m venv /tmp/yolo && /tmp/yolo/bin/pip install ultralytics onnx onnxslim
mkdir -p ~/limo_sim_data/models && cd ~/limo_sim_data/models && /tmp/yolo/bin/yolo export model=yolo26n.pt format=onnx imgsz=640
```

The small house's chairs are real models YOLO26 can see. Its bottle, cup, backpack and laptop are
virtual: YOLO26 does not see them. So the missions in the sim use the real detector (`objects`, the
stand-in perception is off) with `chair` as the target; the client puts `chair` in the mission step
when it is connected to the simulation. `umbrella` is still the missing one (PASS: FAILED).

The sim matches the real robot's frames and drivers (checked on the robot 2026-12-08): `/scan` covers
-110° to +110° with 263 beams, a beam without a return is 0.0 and 12 % of the returns drop out per
scan (`lidar_dropout`), `/imu` has the gyro in 0.1°/s steps, `odom -> base_footprint -> base_link`.

## Results (simulation)

So far (default physics, `scripts/run_sim.sh`):

| Test | Result | File |
| --- | --- | --- |
| Physics variations | table above | `results/sim_variations_*.csv` |
| Mapping (T4): 10 goals while building the map | 10/10 reached, true error mean 0.15 m, max 0.26 m | `results/nav_goals_mapping_default.csv` |
| Safety (T6), 0.2 and 0.35 m/s | stop gap 0.19–0.20 m (pass ≥ 0.10 m) in 10 runs; 0.5 m/s not run yet | — |

Nav2 and return (T5, T9), search (T7), mission (T9, T10) and keep-up (T13) still have to be run
after the latest fixes (gyro odometry, rolling global costmap); fill in from
`results/summary_<label>.txt` after `scripts/run_sim.sh test all`.
