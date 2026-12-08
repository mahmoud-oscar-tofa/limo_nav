# limo_nav2 (T5)

Nav2 for the LIMO, tuned for a robot that must never reverse (front-only LiDAR) and turns by skidding.

- Planner: NavFn (A*). Controller: Regulated Pure Pursuit at 0.5 m/s, turns in place towards the
  path first (`use_rotate_to_heading`), `allow_reversing: false`.
- Behavior tree `behavior_trees/navigate_to_pose.xml`: replans every second; recoveries are clear
  costmaps, wait, spin 90°, wait. No BackUp: the robot cannot see behind it.
- Global costmap: a 30 × 30 m window around the robot, not the size of the SLAM map, so it can plan
  while mapping into rooms not seen yet (and the robot is never "outside the costmap").
- Local costmap and behaviours (spin) use `odom_fused` from `limo_mapping gyro_odom` (heading from
  the gyro), because the wheels overstate every turn by about 20 %.
- Started by `limo_mapping activate`, which retries until every node is active (nav2's
  lifecycle_manager can hang for ever on a busy machine).
- Output: `/nav/nav2_cmd_vel` (through the velocity smoother), the lowest-priority input of `limo_safety`.
- Speed: `FollowPath.desired_linear_vel` is changed at runtime by mission control
  (0.5 search/return, 0.35 guiding).

## Run

Needs a map from `limo_mapping` (mapping or localization running):

```bash
ros2 launch limo_nav2 nav2.launch.py                       # add use_sim_time:=true in the sim
```

Send a goal with RViz's "2D Goal Pose", or `nav2_simple_commander`.

## Config

`config/nav2_params.yaml`. The footprint (`[[0.161, 0.11], ...]`) must match the real robot (T1).
