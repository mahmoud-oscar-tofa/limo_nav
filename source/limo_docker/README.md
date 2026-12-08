# limo_docker

The robot side in one Docker container: the navigation stack (safety, teleop, SLAM, Nav2, mission
control), the test scripts, and the connector server that laptops talk to. The robot only needs
this folder, not the whole repository.

```
laptop: run_irl.py ──HTTP :8000──►  container "limo" (network: host)
phone:  http://<robot>:8000/stop      limo_server ── jobs: safety, teleop, mapping, localization, tests, mission
        ◄── UDP :8001 "limo?" ──      (discovery)       │ ROS 2 (same ROS_DOMAIN_ID)
                                                        ▼
                                      LIMO base driver on the robot (/odom, /scan, /imu, /cmd_vel)
```

## On the robot

Needs Docker with the compose plugin, and the LIMO base driver running on the robot as usual (T2;
`ros2 topic list` on the robot shows `/odom`, `/scan`, `/cmd_vel`).

If `docker compose version` fails ("unknown shorthand flag: 'd'"), add the compose plugin (one file, no root):

```bash
mkdir -p ~/.docker/cli-plugins && curl -fSL https://github.com/docker/compose/releases/latest/download/docker-compose-linux-$(uname -m) -o ~/.docker/cli-plugins/docker-compose && chmod +x ~/.docker/cli-plugins/docker-compose && docker compose version
```

Once (gets only this folder, shallow; works with the robot's older git, 2.19+):

```bash
git clone --depth 1 --filter=blob:none --no-checkout -b source-limo_docker https://github.com/mahmoud-oscar-tofa/limo_nav.git ~/limo && cd ~/limo && git config core.sparseCheckout true && echo "source/limo_docker/" > .git/info/sparse-checkout && git checkout source-limo_docker
cd ~/limo/source/limo_docker && bash setup.sh
```

Start the lab container first (`cd ~/Labo_ROS_<names> && ./start.sh`, then `exit` its shell: it
keeps running). It runs the base driver and the Fast DDS discovery server that every ROS node on the
robot registers with (the school Wi-Fi blocks multicast).

`setup.sh` (safe to run again) installs the compose plugin if missing, makes `.env` with a token,
copies the ROS settings (domain, discovery server) from the lab container, builds and starts this
container, starts the robot drivers in the lab container if nothing publishes `/odom`
(`ros2 launch limo_lab robot.launch.py`), and checks that `/odom` and `/scan` reach the server.

This container talks DDS over UDP only (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` in compose.yaml): it
runs as root and the lab container as the student, and shared memory between the two does not work.

Update and restart:

```bash
cd ~/limo/source/limo_docker && git pull && bash setup.sh
```

After a reboot or `./stop.sh` of the lab container: `./start.sh` there, then `bash setup.sh` here
(it starts the drivers again).

The container starts again after a reboot (`restart: unless-stopped`) with `safety` and `teleop`
running. `docker compose logs -f` shows the server; `docker compose down` stops it (every job is halted
first). Maps, goals and results are in `data/` next to this file and survive updates.

## From the laptop

```bash
python3 testing/limo_navigation/scripts/run_irl.py     # finds the robots, asks which one, then the jobs
```

Same Wi-Fi as the robot; Python 3 only, nothing to install. If the robot is not found (some networks
block broadcasts): `n` in the list scans the local network, or `--url http://<robot-ip>:8000`.

| Key | Does |
| --- | --- |
| SPACE, `s`, Enter, Esc, Ctrl+C | **STOP**: e-stop on, Nav2 goals and the mission cancelled, every task halted |
| `r` | release the e-stop (asks first) |
| `1`-`9`, `a`... | start a job, or stop it when it runs |
| `l` / `v` / `q` | list jobs / all ROS log lines on-off / quit |

A STOP button for a phone or any browser: `http://<robot-ip>:8000/stop` (asks the token once).
`run_irl.py --stop` e-stops every robot it finds, from any terminal.

### What STOP does

1. `true` on `/safety/remote_estop`: a twist_mux lock of its own (limo_safety), so nothing that goes
   through twist_mux can drive (gamepad, Nav2, VLA, tests).
2. Zero velocity straight to `/cmd_vel` at 20 Hz while the e-stop is on, in case the safety layer is down.
3. Cancels every Nav2 motion goal and the mission (`/mission/cancel`); halts every task job.

It stays on until it is released (`r`, the page, or `estop on=false`). The gamepad e-stop (B / Start)
is separate: each one is only released by itself.

**Watchdog**: while a task runs, the laptop has to check in every 3 s (run_irl.py does it twice a
second). If it does not (laptop crashed, Wi-Fi gone), the robot turns the e-stop on and halts the
tasks by itself.

## Jobs

From [jobs.yaml](jobs.yaml); only these can run. `stack` jobs keep running, `task` jobs are halted
by STOP and by the watchdog.

| Job | Kind | Does |
| --- | --- | --- |
| `safety` | stack, autostart | twist_mux + collision monitor + e-stop locks |
| `teleop` | stack, autostart | gamepad driving and its e-stop button |
| `mapping` | stack | slam_toolbox mapping + gyro odometry + Nav2 |
| `save_map` | task | saves the map to `data/maps/<map>` |
| `localization` | stack | localizes on a saved map + Nav2 |
| `test_safety` | task | T6 stop distance (box 2–3 m ahead, free space behind) |
| `test_nav`, `test_return` | task | T5 goals and T9 returns from `data/goals.yaml` |
| `mission` | task | the whole system (replaces safety, teleop, SLAM while it runs) |
| `find` | task | sends a target class to the running mission |
| `test_keepup` | task | T13 keep-up measurement during a mission |

A typical session: `mapping`, drive around with the gamepad, `save_map`, `localization`, write the
goals into `data/goals.yaml` (poses from the run_irl.py log), then the tests. Results land in `data/results/`.
To change a job without rebuilding: `cp jobs.yaml data/`, edit `data/jobs.yaml`, `docker compose restart`.

## Settings (`.env`)

| Variable | Default | |
| --- | --- | --- |
| `LIMO_TOKEN` | — | required; every client needs it |
| `LIMO_NAME` | hostname | the name laptops see |
| `ROS_DOMAIN_ID` | 0 | must match the base driver |
| `LIMO_PORT` | 8000 | HTTP; discovery is UDP 8001 |

Check after the first start: the IMU topic in `jobs.yaml` (`imu: /imu/data`) is the draft name; set
the real one once T2 has confirmed it (the gyro odometry falls back to the wheels without it).

## Developers: updating what the robot runs

`vendor/` holds copies of the packages from their branches (`vendor/VERSIONS` lists branch and
commit). After pushing changes to any of them:

```bash
bash source/limo_docker/sync.sh          # in the source-limo_docker worktree
git add source/limo_docker/vendor && git commit -m "build: vendor packages for the robot image" && git push
```

Then `git pull && docker compose up -d --build` on the robot.

## Status

Not run yet: the image has not been built (no Docker on the development machine), and the ROS 2
side of the e-stop (`/safety/remote_estop`, goal cancelling) has not been run against the
simulation. The server, jobs, watchdog, discovery and run_irl.py were tested with the mock backend.
The base driver's ROS 2 version must talk to Jazzy over DDS; if the robot runs Humble and topics
do not show up in the container, that is the first thing to check.
