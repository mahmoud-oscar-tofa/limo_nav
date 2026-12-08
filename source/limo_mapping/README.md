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

This writes `test_area.pgm/.yaml` (image map, for Nav2 and to look at) and `test_area.posegraph/.data`
(slam_toolbox's own map, needed to localize). Maps go on the team's shared storage, not in git.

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
8 m, a new scan every 0.2 m or 0.2 rad, odometry frame `odom_fused`).
