# limo_teleop (T3)

Joystick driving through the safety layer, plus an e-stop button.

| Button / axis (Xbox layout) | Does |
| --- | --- |
| LB (4) held | dead-man: only drives while held |
| left stick up/down (axis 1) | forward / back, up to 0.5 m/s |
| right stick left/right (axis 3) | turn, up to 1.0 rad/s |
| B (1) | e-stop: latches `true` on `/safety/estop` |
| Start (7) | release the e-stop |

Output goes to `/nav/teleop_cmd_vel`, the highest-priority input of `twist_mux`, so the joystick
always overrides Nav2 and LightNav-0.

## Run

```bash
ros2 launch limo_teleop teleop.launch.py                     # with the joystick driver
ros2 launch limo_teleop teleop.launch.py joy:=false          # /joy comes from elsewhere
```

Button numbers differ per controller: check with `ros2 topic echo /joy` and change `config/joy.yaml`.
