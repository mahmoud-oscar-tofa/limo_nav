# connector
Access to the LIMO Pro: a server on the robot exposes its functions, a client lists and calls them.

```
laptop / other program                         LIMO Pro (Jetson)
limo_client  ──HTTP /funcs, /call/{name}──►  limo_server ──rclpy──► /cmd_vel
(CLI `limo`, Python LimoClient)  ◄──WS /stream/{name}──  (mock or ros2)  ◄── /odom, /scan, camera
```

| Folder | Branch | What |
| ------ | ------ | ---- |
| [server/](server/) | `source-connector-server` | runs on the robot; `mock` backend works without it |
| [client/](client/) | `source-connector-client` | CLI and Python library |

# Try it without the robot
```bash
cd server && pip install -e . && python -m limo_server --backend mock
cd client && pip install -e . && limo funcs && limo call drive linear=0.2 duration=1 && limo call odom
```
