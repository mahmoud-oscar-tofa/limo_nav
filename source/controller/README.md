# controller
Controls the LIMO Pro from outside the robot by calling the [connector](../connector/) API. Ships as a Docker image, so it runs the same on a laptop, a server or next to the simulation.

```
controller (Docker)  ──HTTP /call/{name}, WS /stream/{name}──►  limo_server (connector)  ──►  LIMO Pro or limo_sim
```

- Talks to the robot only through the connector's HTTP / WebSocket API (`limo_client`), never through ROS 2 directly.
- Configured with environment variables: `LIMO_URL` (e.g. `http://<connector-host>:8000`) and `LIMO_TOKEN`.
- Works against the real robot, the simulation (`simulation/`, `limo_server --backend ros2`) and the mock backend (`limo_server --backend mock`).
