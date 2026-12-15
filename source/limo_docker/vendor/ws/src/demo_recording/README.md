# demo_recording (T11)

Record approach demonstrations for fine-tuning LightNav-0, and check them.

## Record

Start the robot, the camera, O3's detection node and the joystick, then:

```bash
ros2 run demo_recording record_demo.py --traj-id 0007 --target chair --index <repo>/material/demonstrations/index.csv
```

It publishes `Go to the chair in front and stop.` on `vln/instruction`, records an mcap bag of the
demonstration topics into `~/limo_demos/0007` (or `--out`, or `$LIMO_DEMO_DIR`), and on Ctrl+C asks
whether the approach succeeded and appends the row to the index. Drive at ≤ 0.3 m/s and stop ≤ 0.5 m
in front of the object. In the simulation add `--sim` (records with sim time).

Bags go on the team's shared storage, never in git.

## Collect from the app

Type an object in the app and press **Record**. You can also use the Tests page: job `collect`, under "Data collection". The robot then drives to the object, and on the way it saves camera frames and positions. It needs the `robot` job to be running.

```bash
ros2 run demo_recording collect.py --target chair [--mode mission|manual] [--rate 4] [--timeout 300] --out /data/demos
```

- **`mode mission`** (default): the robot drives itself.
  - If a chair is on the object map, it goes straight to the nearest one (`/mission/goto`).
  - Otherwise it searches first, and records the guide and the approach.
  - Frames are saved only while it heads for the object (mission states DRIVE, GUIDE, APPROACH), at most `rate` per second.
  - Success means the mission ends with ARRIVED.
- **`mode manual`**: you drive (gamepad or app), and frames are saved while the robot moves. Halt the job when the robot stands in front of the object. Success means its front is within 0.6 m of a chair on the object map, facing it within 30°.

### One point from many angles

On the page: click an object or a spot on the map, then **Collect data** (job `collect_point`; the job `robot` must run).

```bash
ros2 run demo_recording collect_point.py --x 1.5 --y -0.8 --target chair [--angles 8] [--rounds 3] [--distance 2.0] [--stop 0.5] [--rate 4] [--speed 0.3] --out /data/demos
```

The robot drives up to the point `angles` x `rounds` times, every time from another angle, and from another distance
each round (100, 75 and 125 % of `distance`). Only the drive up to the point is recorded, at `rate` frames per second.
Sides it cannot reach, or from which it would have to drive around something, are left out.

- Each pass is an episode folder as below, so `build_dataset.py` reads it.
- `frames.csv` has the robot's map position for every frame, `odom.csv` for the whole drive.
- `<out>/passes_<date>_<time>.csv` has one row per pass: angle, point, start and end position, frames, result.
- A pass counts as a success when the robot arrived, looks at the point (within 30°) and did not back up on the way.
  The others are saved too, but `build_dataset.py` skips them.

Halting the job (the app's **Stop rec**) ends the episode and cancels the mission. Each episode is a folder `<out>/<date>_<time>_<target>/`:

- `frames/*.jpg`: the camera's own JPEGs.
- `frames.csv`: the time, the file, and the target's detection box for each frame.
- `odom.csv`: odometry poses (and map poses) at the odometry rate.
- `meta.json`: the instruction, the start pose, the target object, the result, and the counts.
- A row in `<out>/index.csv`.

`source/nav_dataset/build_dataset.py --index <out>/index.csv` reads these folders as it reads the bags. The data stays on the robot (`/data/demos`); copy it to the shared storage, never into git.

## Check

```bash
ros2 run demo_recording check_bag.py ~/limo_demos/0007 [more bags...]
```

Fails if a demonstration topic is missing, color < 10 Hz, `/odom` < 20 Hz, or color, `/odom`, `/tf`
or `/detections` stop for more than 0.5 s. Exit code 1 if any bag fails.

## Test

```bash
python3 -m pytest test
```
