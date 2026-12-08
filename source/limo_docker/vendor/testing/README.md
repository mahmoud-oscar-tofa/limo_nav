# Navigation tests (T13)

Tests for the safety layer (T6), Nav2 (T5), returning to the start (T9) and keep-up while guiding
(T10). The scripts run unchanged on the robot and in the simulation; the results below are from the
simulation until the robot sessions (S5) are done.

Step-by-step instructions for every test in the simulation: [HOW_TO_TEST.md](HOW_TO_TEST.md).
To run them all automatically: `bash scripts/run_sim.sh test all` (see [One command](HOW_TO_TEST.md#one-command)).
On the real robot: `python3 scripts/run_irl.py` (below).

| Script | Measures | Pass (issues.md) |
| --- | --- | --- |
| `scripts/safety_stop.py` | gap left in front of an obstacle when the collision monitor stops the robot, at 0.2 / 0.35 / 0.5 m/s | never < 0.10 m |
| `scripts/nav_goals.py goals` | final position and heading error of Nav2 goals at 0.5 and 0.35 m/s | ≤ 0.15 m, ≤ 0.25 rad (T5) |
| `scripts/nav_goals.py return` | error when coming back to the start pose | ≤ 0.3 m (T9) |
| `scripts/keep_up.py` | time until the robot stops after the user falls behind, and that it resumes | stop ≤ 2 s |
| `scripts/sim_variations.py` | simulation only: how much the robot really moves for a command under a physics variation | — |

Results are written as CSV to `results/`.

## Procedure

### Robot

The robot runs everything in the container from `source/limo_docker` (setup in its README). From the
laptop, on the robot's Wi-Fi:

```bash
python3 scripts/run_irl.py        # finds the robots, asks which one, then starts / stops jobs
```

It lists the jobs (safety, mapping, save_map, localization, test_safety, test_nav, test_return,
mission, find, test_keepup) and shows their output live. **SPACE, `s`, Enter or Ctrl+C = STOP** at any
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

All scripts take `--ros-args -p use_sim_time:=true`. Start the sim with `odom:=wheels`, so `/odom`
drifts like real wheel odometry and the true pose is on `/sim/ground_truth`; `nav_goals.py` then also
reports the true error (`true_pos_err_m`), not only the error the robot believes.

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

Wheel odometry always reports the commanded motion, so in every variation `/odom` is wrong by
the amounts above; everything that steers must use the map pose (slam_toolbox), not `/odom` alone.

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
