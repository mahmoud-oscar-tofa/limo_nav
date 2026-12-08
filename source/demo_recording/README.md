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
