# limo_docker

The robot side in one Docker container: the navigation stack (safety, teleop, SLAM, Nav2, mission
control), the test scripts, and the connector server that laptops talk to. The robot only needs
this folder, not the whole repository.

```
phone / laptop ──HTTP :8000 (the only open port)──►  container "limo"
  page:  http://<robot>:8000/ui/                       limo_server: API, page, app, STOP page, jobs
  app:   http://<robot>:8000/app/
  API:   run_tests.py / run_irl.py --url ...             │ jobs: robot (everything for the app), safety,
  STOP:  http://<robot>:8000/stop                        │ mapping, localization, tests, mission
                                                         │ ROS 2 on the private network "ros"
                                                         ▼
                                  container "limo_driver" (ros2-jazzy-limo image): base, LiDAR, IMU
                                  container "limo_camera": depth camera (Orbbec Dabai DC1)
                                  container "limo_discovery": Fast DDS discovery server
  LightNav-0 on a laptop (vla/)        ◄── ws ── vln_client (in "limo"), LIGHTNAV_URL
```

Only port 8000 is published. ROS 2 / DDS, the discovery server and the drivers talk on the
compose network `ros`, which is `internal` (nothing in or out of the robot); only `limo` is also on
`ui` for its port and the LightNav-0 server. So laptop ROS tools (rviz, `ros2 topic`) do not see the
robot any more, and UDP robot discovery is off: clients use the address (`--url`).

### The VLA on a laptop

LightNav-0 (the VLA) runs on a laptop with an NVIDIA GPU, not on the robot: the Orin Nano has too little memory next
to SLAM, Nav2 and the detector. `vla/` holds the server: LightNav-0's own code with llama.cpp in place of vLLM, the
model quantized to about 3 bits (`Q3_K_S`, 2.1 GB, plus 0.8 GB for the vision part). It speaks LightNav-0's
protocol, so the robot connects as to `lightnav-serve`.

On the laptop (Docker Desktop, an NVIDIA GPU with 4 GB of video memory or more, 12 GB of free disk, the robot's
network), in `source/limo_docker/vla`:

```bash
docker compose up -d --build      # the first time it downloads about 5 GB; nothing is compiled for long
docker compose logs -f            # "answer 0: ..." = ready
```

Then on the robot, in `.env`: `LIGHTNAV_URL=ws://<laptop-ip>:8051`, and `docker compose up -d limo` (or put the
address under *Driving* on the page). In PowerShell, `powershell -ExecutionPolicy Bypass -File laptop.ps1 -Robot <robot-ip>`
does all of it: starts the server, opens port 8051 in the firewall for the robot's address only, waits until the
model answers and prints that line. `laptop.ps1 -Stop` stops it and closes the port again.

Settings in `vla/.env`: `VLA_MODEL` (`Q3_K_S`; `Q3_K_L`, `Q4_K_M` need more video memory and are more exact),
`VLA_GPU_LAYERS` (`28` moves part of the model to the CPU: less video memory, slower), `VLA_PORT` (8051).

- **No password:** LightNav-0's protocol has none. Whoever reaches port 8051 can use the model, so open it for the
  robot only (`laptop.ps1 -Robot`), not for everyone on a school network.
- **Does the robot reach it?** On the robot: `timeout 3 bash -c '</dev/tcp/<laptop-ip>/8051' && echo reachable`. If not:
  another address since the last time, a Windows rule that blocks Docker (*Windows Defender Firewall* → *Inbound
  Rules*), or a Wi-Fi that keeps devices apart; a phone hotspot for both gets around the last one.
- **A second one:** `LIGHTNAV_BACKUP=ws://<other-pc>:8051` in the robot's `.env` is used when the first does not answer.
- Without an answer the mission drives the last metres to an object with Nav2 instead.

## The web page

`http://<robot-ip>:8000/` opens the operator's page ([ui/](ui/): plain HTML, CSS and JavaScript, nothing to
build). It asks for the token once. Live video with the detections, the LiDAR and the map; everything is
pushed over WebSockets, and a slow Wi-Fi gives fewer frames, not older ones.

**Find something.** Type `find the red backpack` and press **Send**. No map is needed:

1. The job `robot` starts with the container, on an empty map, and stays up: SLAM, Nav2, the detector, the
   speech model and mission control are loaded before anyone asks. After a boot that takes a few minutes at most; a
   command sent meanwhile waits. `setup.sh` ends when missions are ready.
2. One that fits and is on the map already is checked first. Otherwise the robot explores, mapping on the way.
3. The first object that fits (class and colour) gets a tag on the map, and the robot drives back to where it
   stood when it got the command.
4. `go to the red backpack` (or **Go** in the list) then drives there, LightNav-0 doing the last metres.

**Drive to something on the map.** Click an object on the map or its name in the list, or any spot. The path Nav2
would take from the robot is drawn dashed, with its length; **Go there** drives it, and the line is solid while it
does. What the robot is doing stands at the top, next to whether it knows where it is.

**Results** (a tab next to *Jobs*) shows the three tests, for a presentation: each with its numbers, a graph and a
table of every run, and a button to run it again. The robot records each run itself, in `data/results/runs/`
(`limo_mapping/runlog.py`), so the page fills up while you use it:

1. **Mapping a room** (**Map the room**): how long until the walls are closed, the known area over time, the
   distance driven. It ends by itself once no open edge is left, and drives back to the start.
2. **Finding an object** (**Find**, or "find the red backpack"): found or not, the time to find it and come back,
   where it was.
3. **Leading a person** (**Take me there**, or "take me to the chair", also spoken): it finds the object, comes back to
   you and leads you there at walking pace. The graph shows your distance behind the robot: above 1.5 m it waits,
   within 1 m it goes on. Needs the LiDAR to see your legs behind it.

The page prints cleanly (the browser's *Print*, or *Save as PDF*).

**Collect data for the VLA.** Click an object or a spot and press **Collect data**. The robot drives up to it from 8 sides,
3 rounds long (both can be changed), each time from another angle, and saves 4 pictures per second with its position. It
takes about half a minute per pass. **Cancel** stops it; what was recorded stays. Keep the page open: without anyone watching,
the robot stops. Everything is in `data/demos/`, with one line per pass in `passes_<date>_<time>.csv`.

**Explorer or VLA.** *Explorer* drives along the edges of the known map and past floor the camera has not
seen. *VLA* gives LightNav-0 the words ("Find the red backpack, go to it and stop.") and lets it drive. If it
does not answer, or ends somewhere else, the explorer takes over. Things YOLO has no class for ("fire
extinguisher") always need the VLA. It runs on a laptop (see *The VLA on a laptop*):
give its address under *Driving* or as `LIGHTNAV_URL`.

**Map.** It shows the points the LiDAR measured on the walls; no lines are drawn through them, so you can see how well
the live LiDAR fits. Tables, chairs and boxes are left out, while Nav2 still drives around them and the robot uses them
to find its place. A straight piece of furniture against a wall cannot be told from a wall and may be shown.
Every object the camera recognises is tagged, with its colour: click one to see its picture and the way to it.

**Obstacles** (a checkbox under the map) shows in red everything the robot drives around, furniture included.
**Back to start** drives to where the robot was when this map began.

**Another map.** *New map* or a saved one under *Map* → **Open** changes the map in the running stack (`/map/open`);
nothing restarts. What was not saved is gone.

**Carried to another place.** While mapping, the robot notices by itself that the scans no longer follow from
the ones before, and looks itself up on the map (**I moved the robot** does the same by hand). Every second the LiDAR is also compared
with the map, and the robot is put where the two fit best when they do not agree. Not on the map: it maps a
*separate part*; however many there are, parts are joined once the robot sees that they overlap. Two saved maps are joined under *Join two saved maps*; they need a few
metres in common. In a room that looks the same from two sides it says so and does not guess.

**Distance to walls** is the padding Nav2 adds around the robot (0 to 30 cm, remembered in
`data/settings.json`). Above about 20 cm it no longer gets between chairs. LightNav-0 does not know the padding;
only the collision monitor stops it in front of obstacles.

**Pushing things.** With *Distance to walls* at 0 the robot may push what is in its way. Only walls block it; around
everything else it drives when the way around is short, otherwise straight through, at 40 % speed (0.2 m/s). What does not
move counts as a wall from then on, and it backs off. **It does not stop for people, pets or low things either**, with
Nav2, the VLA and by hand: keep the e-stop at hand. Any other distance switches the stop zones on again.

**Driving by hand.** Hold W, A, S or D (two at once for a curve), or the buttons under *Driving*; let go to stop. Not
while you type in a text field.

**Narrowest gap** (50 cm, 0 to 65): the robot does not drive between two things closer together than this, such as the
legs of a chair or a table. Set it higher if it still goes under tables, lower if a passage you need is closed.

The *Jobs* page runs every job below, with its params and its log. To work on the page without a robot:

```bash
cd vendor/server && pip install -e . && python -m limo_server --backend mock --ui ../../ui     # http://127.0.0.1:8000
```

## The app

`http://<robot-ip>:8000/app/` (or `.../app/?token=<token>` to skip the login): the map with the
walls, the robot and the objects found so far. Tap an object (or long-press a spot) and press **Go**:
the robot drives next to it, as close as is safe. **Find** starts a search for a class it has not
seen yet; **STOP** is the e-stop. When the stack is not running, **Start** runs the job `robot` on
the map you name. The same app builds for Android (`source/limo_app`, `flutter build apk`).

**Record** (next to Find) records a LightNav-0 training episode. Type an object (`chair`) and press it, and the robot drives to the nearest one. On the way it saves the camera frames and its positions in `data/demos/`; the job is `collect`, and **Stop rec** ends it early. The Tests page runs every other job, with its params and its log.

## Quick start: the app with the real robot

Someone stands at the robot with the e-stop (the gamepad's B button, or the STOP page on a phone) whenever anything can drive.

1. **On the robot** (SSH in; once, and again after every reboot or update):

   ```bash
   cd ~/limo/source/limo_docker && git pull && bash setup.sh
   ```

   The first time, clone this folder first (see [On the robot](#on-the-robot)). `setup.sh` ends by checking that `/odom` and `/scan` arrive. If it prints the driver's log instead, the driver did not start.

2. **The token**: every client needs it.

   ```bash
   grep LIMO_TOKEN ~/limo/source/limo_docker/.env
   ```

3. **Open the app** on a laptop or phone on the same Wi-Fi as the robot:

   ```
   http://<robot-ip>:8000/app/?token=<token>
   ```

   Keep `http://<robot-ip>:8000/stop` open on a second phone as a STOP button.

4. **A new room: make a map first** (in the app: Tests page, or the menu's jobs):
   1. Run `mapping`, then drive around with the gamepad (hold the deadman), or run `explore` with `mode=fast` to map by itself (about 5 min).
   2. Run `save_map` with `map=<name>`. This saves the map and every object found on it (`data/maps/<name>.objects.yaml`).
   3. Halt `mapping`.

5. **Use it**: run `robot` with `map=<name>` (or press **Start** on the main page). It finds where it stands on the map by itself (no start pose needed). Wait until the app shows it on the map, then:
   - Tap an object on the map and press **Go**: the robot drives next to it.
   - Type a class and press **Find**: it searches for one it has not seen yet.
   - Type a class and press **Record**: a training episode (see [The app](#the-app)).
   - Press **STOP** at any time: the e-stop. Release it before driving again.

6. **Done**: free the robot for the other groups.

   ```bash
   cd ~/limo/source/limo_docker && docker compose down
   ```

The episodes in `data/demos/` stay on the robot. Copy them to the team's shared storage (not into git), then build the training set:

```bash
scp -r <user>@<robot-ip>:~/limo/source/limo_docker/data/demos ./demos
python3 source/nav_dataset/build_dataset.py --index demos/index.csv --out <dataset-folder>
```

Instead of the app, the desktop test client runs the same jobs with a live view and charts:

```bash
python3 testing/limo_navigation/scripts/run_tests.py --url http://<robot-ip>:8000
```

The app does not open:
- Check that the laptop is on the robot's Wi-Fi.
- Check that `docker compose ps` on the robot shows `limo` running.
- Read `docker compose logs -f limo`.

The robot does not move: the e-stop is on, or `safety` is not running (Tests page).

## On the robot

Needs Docker and the images `ros2-jazzy-limo:20260929` and `limo-lab:jazzy` (already on the robots, `docker images`). Nothing
else: no lab folder, no `start.sh`. Everything starts from this folder.

If `docker compose version` fails ("unknown shorthand flag: 'd'"), add the compose plugin (one file, no root):

```bash
mkdir -p ~/.docker/cli-plugins && curl -fSL https://github.com/docker/compose/releases/latest/download/docker-compose-linux-$(uname -m) -o ~/.docker/cli-plugins/docker-compose && chmod +x ~/.docker/cli-plugins/docker-compose && docker compose version
```

Once (gets only this folder, shallow; works with the robot's older git, 2.19+):

```bash
git clone --depth 1 --filter=blob:none --no-checkout -b source-limo_docker https://github.com/mahmoud-oscar-tofa/limo_nav.git ~/limo && cd ~/limo && git config core.sparseCheckout true && echo "source/limo_docker/" > .git/info/sparse-checkout && git checkout source-limo_docker
cd ~/limo/source/limo_docker && bash setup.sh
```

`setup.sh` (safe to run again):

1. installs the compose plugin if missing;
2. makes `.env`: a token, your user id, and the robot's `ROS_DOMAIN_ID` / `ROBOT_NAME` from
   `/etc/limo/robot.env` (the same file the lab's `start.sh` reads);
3. checks the robot is free: another lab container (e.g. one started with a lab folder's
   `start.sh`) holds the serial port and the discovery port, so it asks to stop it;
4. builds and starts the three containers of `compose.yaml`:
   - `discovery`: the Fast DDS discovery server every ROS node registers with (the school Wi-Fi
     blocks multicast);
   - `driver`: `driver/driver.launch.py` in the school image (see *The drivers*), as you
     (other groups' `start.sh` sees the robot is in use);
   - `limo`: the connector server and our stack;
5. checks that `/odom` and `/scan` reach the server (if not, it prints the driver's log).

Every container talks DDS over UDP only (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` in compose.yaml): they
run as different users on different network namespaces, and shared memory between them does not work.

Running it again is quick when nothing changed:
- An image is rebuilt only when its files changed (`vendor/`, `ui/`, `Dockerfile`, `jobs.yaml`, `entrypoint.sh`, `camera/`, `compose.yaml`) or it is missing. The fingerprints are kept in `.build/`.
- `.env` is written only when a value changes.
- Containers that are up to date keep running.
- Inside the image the slow steps (PyTorch, transformers, ONNX Runtime, the models, the apt
  dependencies from the `package.xml` files) come before the code. After a code change only the
  workspace (`colcon build`, a few minutes) and the small layers after it are built again. Changing
  a `package.xml` reruns rosdep; the first build after this layout came in builds everything once.

`bash setup.sh --rebuild` builds every image again (for example, after a failed build left an image behind).

Update and restart:

```bash
cd ~/limo/source/limo_docker && git pull && bash setup.sh
```

When you are done: `docker compose down` (every job is halted first, then the driver and the
discovery server stop; the robot is free for other groups). The containers restart after a crash but
not after a reboot, since the robot is shared: after a reboot, `bash setup.sh` again.

`docker compose logs -f limo` shows the server, `docker compose logs -f driver` the robot drivers,
`docker compose logs -f camera` the depth camera.
Maps, goals and results are in `data/` next to this file and survive updates.

## From the laptop

```bash
python3 testing/limo_navigation/scripts/run_tests.py   # every test in one window: live view, charts, STOP
python3 testing/limo_navigation/scripts/run_irl.py     # finds the robots, asks which one, then the jobs
```

`run_tests.py` is the same client the simulation uses (`run_sim.sh connect` gives the sim the same
jobs as this container); only the connector differs.

Same Wi-Fi as the robot; Python 3 only, nothing to install. Robot discovery (UDP broadcast) is off
since only port 8000 is open: `n` in the list scans the local network, or `--url http://<robot-ip>:8000`.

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
| `safety` | stack | twist_mux + collision monitor + e-stop locks. In `robot`; runs by itself while `robot` does not |
| `teleop` | stack, like `safety` | gamepad driving and its e-stop button |
| `objects` | stack, like `safety` | YOLO26 (`yolo26n.onnx`, CPU, up to `rate` Hz) on the camera, and every chair, bottle, cup, backpack and laptop it sees put on the map while `mapping` or `localization` runs (live view: View → Objects found) |
| `mapping` | stack | slam_toolbox mapping + gyro odometry + Nav2 |
| `explore` | task | maps by itself while `mapping` (or `robot` with `map=new`) runs: `mode=fast` (big open parts first, ~5 min) or `full` (every place it can reach), then back to the start |
| `save_map` | task | saves the map and the objects on it to `data/maps/<map>` |
| `join_maps` | task | lays saved map `b` on `a` where they overlap and saves both as `out` |
| `brain` | stack | only what missions need (LightNav-0 client, user tracking, mission control) on top of a running map; `find` starts it |
| `localization` | stack | localizes on a saved map + Nav2 |
| `test_safety` | task | T6 stop distance (box 2–3 m ahead, free space behind) |
| `test_approach` | task | T5: drives to random objects on the map (found while mapping, saved by `save_map` as `maps/<map>.objects.yaml`), as close as is safe, facing them; `data/goals.yaml` when no object is known |
| `test_nav`, `test_return` | task | T5 goals from `data/goals.yaml`; T9 out to a random object (or a goal) and back to the start |
| `test_obstacles` | task | a box that is taken away (the map must follow), a board and a stick lower than the LiDAR (marked by the depth camera, or after a bump) |
| `mission` | task | the whole system (replaces safety, teleop, SLAM while it runs) |
| `robot` | stack, autostart | everything for the page and the app, on a saved map (`map`) or without one (`map=new`): safety, localization, Nav2, detection with the saved objects, LightNav-0 client, user tracking, speech (`speech=false` to leave it out), mission control |
| `collect_point` | task | LightNav-0 training data of one point (**Collect data** on the page): drives up to `x`, `y` `angles` x `rounds` times, each time from another side, saving `rate` frames per second and the positions in `data/demos/` |
| `collect` | task | LightNav-0 training data (the app's **Record**): frames and positions while the robot heads for `target`. `mode=mission`: it drives itself. `mode=manual`: you drive, then halt the job. Saved in `data/demos/` |
| `test_units` | task | every unit test suite (`suite=all`, or one suite's name); nothing moves |
| `find` | task | sends a target class to the running mission (job `mission` or `robot`) |
| `test_keepup` | task | T13 keep-up measurement during a mission |

`mapping`, `localization` and `mission` replace `robot`; when they end it starts again by itself.

A typical session: `mapping`, drive around with the gamepad (or `explore`), `save_map`, `localization`, write the
goals into `data/goals.yaml` (poses from the run_irl.py log), then the tests. Results land in `data/results/`.
To change a job without rebuilding: `cp jobs.yaml data/`, edit `data/jobs.yaml`, `docker compose restart`.

## Settings (`.env`)

| Variable | Default | |
| --- | --- | --- |
| `LIMO_TOKEN` | — | required; every client needs it |
| `LIMO_NAME` | hostname | the name laptops see |
| `ROS_DOMAIN_ID` | 0 | must match the base driver |
| `LIMO_PORT` | 8000 | the robot's one open port: app, API, STOP page |
| `LIGHTNAV_URL` | — | `ws://<laptop>:8051` (vla/, *The VLA on a laptop*); empty = Nav2 does the final approach |
| `LIGHTNAV_BACKUP` | — | `ws://<laptop>:8051`: used when the VLA at `LIGHTNAV_URL` does not answer |
| `LIMO_DRIVER_IMAGE` | `ros2-jazzy-limo:20260929` | the image with the drivers |
| `LIMO_LASER_POSE` | `0.105 0 0.11 0 0 0` | where the LiDAR sits: `base_link -> laser_link`, x y z (m) yaw pitch roll (rad) |
| `LIMO_BASE_PORT` | `ttyTHS0` | the motor controller's serial port |

| `CAMERA_POSE` | `0.170 0 0.190 0 0 0` | where the camera sits: `base_footprint -> camera_link`, x y z (m) yaw pitch roll (rad) |
| `CAMERA_TF` | `auto` | `auto`: that transform only if the robot's description has no `camera_link`; `on`, `off` |
| `CAMERA_LAUNCH` | `dabai.launch.py` | Orbbec launch file (another Orbbec camera) |
| `CAMERA_ARGS` | — | more launch arguments, e.g. `depth_fps:=15` |

## The drivers (service `driver`)

The motors, odometry and IMU run in the school image `ros2-jazzy-limo:20260929` (`LIMO_DRIVER_IMAGE`), set up as in
`ROS2_Code-main` (`my_limo_folder`): `driver/driver.launch.py` starts AgileX's `limo_base` and publishes the robot's
frames. The LiDAR runs in the service `lidar`, with the lab image's newer YDLidar driver: the school image's stamps
every scan about 0.5 s too early, so a turning robot saw the walls turned against the map. Its settings are the lab's
(`driver/ydlidar.yaml`: `limo_bringup`'s in the school image are for another LiDAR, turn the scan by 180° and see all
around, the robot's own body included).

| Frame | From | Where |
| --- | --- | --- |
| `odom -> base_footprint` | `limo_base` (`/odom`, 50 Hz) | wheel odometry; `/imu` from the base's IMU |
| `base_footprint -> base_link` | static | 0 |
| `base_link -> laser_link` | static | 0.105, 0, 0.11 m (`LIMO_LASER_POSE`); `/scan` |
| `base_link -> imu_link` | static | 0 |

No namespace and plain topic names, so the rest of the stack is unchanged; the school's own launch files
(`limo_jazzy_bringup`) would put everything under `/limo_pro_<n>/`. The camera stays in its own service.

- The base takes `/cmd_vel` directly, which only the collision monitor writes. The lab image also had
  `cmd_vel_guard`, which stopped the wheels 0.5 s after the last command; here `limo_safety`'s watchdog does that.
- The school's service `limo-jazzy` (when it runs on a robot) uses the same serial port: `setup.sh` stops its
  containers, or says to ask for `sudo systemctl stop 'limo-jazzy@*'`.
- Not taken from `ROS2_Code-main`: its Nav2 settings (written for ROS 2 Foxy, they name Foxy's files and
  would not start on Jazzy) and its slam_toolbox settings (only the frames; `base_link` there, `base_footprint`
  here, as slam_toolbox's poses are 2D), nor its explorer, YOLO model and follower.

## The depth camera (service `camera`)

The LIMO's camera is an Orbbec Dabai DC1 (`lsusb`: `2bc5:0657` depth, `2bc5:0557` colour). `camera/`
builds Orbbec's v1 ROS 2 driver ([OrbbecSDK_ROS2](https://github.com/orbbec/OrbbecSDK_ROS2), branch
`main`, Apache-2.0) at a fixed commit (`ORBBEC_COMMIT` in `camera/Dockerfile`); the v1 driver is the one
for the Dabai family, the apt package `ros-jazzy-orbbec-camera` (v2) has no Dabai. The first build takes
about 15 minutes on the robot. `camera/start.py`:

1. waits for an Orbbec camera on USB (checks every 5 s, so it also starts when plugged in later);
2. publishes `base_footprint -> camera_link` at `CAMERA_POSE`, unless the robot's description
   already has a `camera_link` (`CAMERA_TF=auto`). The driver adds `camera_link -> camera_*_optical_frame`;
3. runs `ros2 launch orbbec_camera dabai.launch.py` with IR and the point cloud off. Topics:
   `/camera/color/image_raw` (+ `/compressed`: the laptop's camera view, `find`),
   `/camera/color/camera_info`, `/camera/depth/image_raw`, `/camera/depth/camera_info`
   (limo_nav2's `depth_obstacles`: obstacles lower than the LiDAR).

A crash or an unplugged camera restarts the container. Without a camera everything else works; setup.sh
then warns. The pose only has to be roughly right (a few cm, a few degrees): `depth_obstacles` fits
the floor in every frame. To check it: in RViz the depth points of the floor lie on the grid.

## Developers: updating what the robot runs

`vendor/` holds copies of the packages from their branches (`vendor/VERSIONS` lists branch and
commit). After pushing changes to any of them:

```bash
bash source/limo_docker/sync.sh          # in the source-limo_docker worktree
git add source/limo_docker/vendor && git commit -m "build: vendor packages for the robot image" && git push
```

`vendor/LOCAL` lists the packages that were changed here and not on their own branch: `sync.sh` leaves
them alone. Take such a change over on the package's branch, then remove its line.

`sync.sh` also copies every `package.xml` to `vendor/deps/` (the image installs the dependencies
from those before the code arrives). Then `git pull && bash setup.sh` on the robot.

The first build after `objects` was added also downloads Ultralytics and PyTorch (CPU) in a separate
stage, to export `yolo26n.onnx`; only the `.onnx` file (10 MB) goes into the robot image. Another model:
`docker compose build --build-arg YOLO_MODEL=yolo26s limo`, then run `objects` with `model=yolo26s.onnx`.

## Status

Not run yet, neither on the robot nor in the simulation: the web page, the pushed streams, missions without
a map, the VLA search, tagging, teleport detection, joining maps, the colours and the padding. Their unit tests
are written but have not been run either. The VLA image (`vla/`) has not been built or run.

Camera: the driver at that commit compiles against Jazzy (checked on amd64) and `start.py` was run
against it with a discovery server like here (TF, start, stop); the image itself and the camera on
the robot are not checked yet.

Not run yet: the image has not been built (no Docker on the development machine), and the ROS 2
side of the e-stop (`/safety/remote_estop`, goal cancelling) has not been run against the
simulation. The server, jobs, watchdog, discovery and run_irl.py were tested with the mock backend.
The base driver's ROS 2 version must talk to Jazzy over DDS; if the robot runs Humble and topics
do not show up in the container, that is the first thing to check.
