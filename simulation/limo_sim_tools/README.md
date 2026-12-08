# limo_sim_tools

Stand-ins for the parts of the system that do not exist yet or need real hardware, so the
navigation side (safety, Nav2, search, mission control) can be tested end to end in `limo_sim`.
They use what only the simulation knows (the true robot pose and where the objects are), and
publish the same topics as the real nodes.

| Node | Stands in for | Publishes |
| --- | --- | --- |
| `fake_perception` | O3 detection, O4 localization | `/detections` for objects in the camera's view and not behind walls (confidence 0.75 ± 0.1, 15 % missed frames); `/mission/target_pose` in the map frame while the target is in view (5 cm noise) |
| `fake_user` | O5 user tracking | `/user/distance`: a person who appears behind the robot at ALERT and walks after it at 0.8 m/s; NaN beyond 4 m |
| `fake_vln` | O7 LightNav-0 robot stack | on `vln/instruction` + `mpc/enable`: `mpc/cmd_vel` towards the nearest object of that class in view, `vln/response` with `stop` at 0.45 m, `vln/status` |

Objects: `config/objects_small_house.yaml`: the house's real chairs plus a virtual bottle, cup,
backpack and laptop (not drawn in Gazebo, only "seen" by `fake_perception`).

## Run

With the sim running:

```bash
ros2 launch limo_sim_tools stand_ins.launch.py
ros2 launch limo_sim_tools stand_ins.launch.py auto_pauses:="4,6;14,5"    # user stops twice while guided
ros2 topic pub --once /sim/user/pause std_msgs/Bool "data: true"           # or stop them by hand
```

The stand-ins read the true pose from `/sim/ground_truth` (the default `odom:=limo`, and
`odom:=wheels`), or else from `/odom` (`odom:=exact`, where `/odom` is the true pose).

## Setting the scene

What a person does by hand at the real robot before a test, for the test client
(`testing/limo_navigation/scripts/run_tests.py --sim`, through the `scene` job of `sim_jobs.yaml`):

```bash
ros2 run limo_sim_tools scene start     # robot on the start mark (0, 0, facing +x), test objects gone
ros2 run limo_sim_tools scene safety    # robot 2.6 m in front of a wall, facing it
ros2 run limo_sim_tools scene box       # a 0.4 m box on the spot (1.5, 0): the LiDAR sees it
ros2 run limo_sim_tools scene gone      # the box taken away
ros2 run limo_sim_tools scene low       # a 6 cm board across the way at the spot: below the LiDAR (0.116 m)
```

Moving the robot is like carrying it: the wheels do not turn, so `/odom` does not jump. Stop mapping
or localization first and start it again afterwards, as on the real robot. It uses `gz service`, so
it needs the sim's `GZ_PARTITION` (the sim connector passes it on).
