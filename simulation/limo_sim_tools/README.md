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

The stand-ins read the true pose from `/sim/ground_truth` (sim started with `odom:=wheels`), or else
from `/odom` (which is the true pose with the default `odom:=exact`).
