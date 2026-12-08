# limo_vln_adapter (T8)

Connects LightNav-0's robot stack (`vln_mpc`) to the LIMO's safety layer.

- `mpc/cmd_vel` (TwistStamped) → clamp to 0.3 m/s and 1.0 rad/s → `/nav/vla_cmd_vel` (Twist).
- Watchdog: no command for 0.35 s → three zero commands, then silent, so twist_mux falls back.
- Warns once if the command stamps are more than 0.5 s off the robot clock (wrong `use_sim_time`, or
  `vln_mpc` running on another machine without time sync).

## Run

```bash
ros2 launch limo_vln_adapter adapter.launch.py             # add use_sim_time:=true in the sim
```

In the simulation, `limo_sim_tools fake_vln` stands in for LightNav-0.

## Test

```bash
python3 -m pytest test
```
