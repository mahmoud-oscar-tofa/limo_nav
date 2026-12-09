# Simulation

`limo_sim`: a simulated AgileX LIMO in a furnished house, for testing SLAM, Nav2 and the mission stack without the robot. It publishes the same ROS 2 topics as the real LIMO (see the topic table in `docs/project.md`).

Requires ROS 2 Jazzy and Gazebo Harmonic on Ubuntu 24.04. Gazebo does not run on Windows, so on Windows use WSL.

## Setup (once)

### 1. WSL with Ubuntu 24.04 (Windows only)

In PowerShell:

```powershell
wsl --install -d Ubuntu-24.04
```

Restart when asked, open "Ubuntu 24.04" from the Start menu and create a user. Everything below runs in that Ubuntu terminal. Windows drives are under `/mnt/c/...`. Gazebo and RViz windows open on the Windows desktop by themselves (WSLg, Windows 11).

### 2. ROS 2 Jazzy

```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt install -y ros-jazzy-desktop python3-colcon-common-extensions python3.12-venv
```

### 3. Gazebo Harmonic and the sim's dependencies

```bash
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-rviz2 ros-jazzy-teleop-twist-keyboard ros-jazzy-image-transport-plugins
```

`ros-jazzy-ros-gz` installs Gazebo Harmonic itself plus the ROS 2 bridge. Check with `source /opt/ros/jazzy/setup.bash && gz sim --version` (8.x).

### 4. Build `limo_sim`

From the folder that contains `simulation/` (the repo root or the `simulation` worktree), e.g. `cd /mnt/c/Users/<you>/source/.../limo_nav`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select limo_sim
```

`--symlink-install` links the installed files to the ones in `simulation/`, so changes to the robot, launch file, bridge or RViz config only need a restart. Rebuild only after adding or removing files. `build/`, `install/` and `log/` are git-ignored.

## Use

Every new terminal needs both ROS 2 and the build sourced, from the same folder as the build:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

### Start the sim

```bash
ros2 launch limo_sim sim.launch.py
```

Gazebo opens with the LIMO in the house at `(0, 0)`. To only see what the robot sees (lighter on the GPU), run Gazebo without its window and use RViz:

```bash
ros2 launch limo_sim sim.launch.py gui:=false rviz:=true
```

### Drive

From a second terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

`i` forward, `,` back, `j` / `l` turn, `k` stop. The terminal must have focus.

### Check the data

```bash
ros2 topic list
ros2 topic hz /scan
ros2 topic echo /odom --once
```

### Launch arguments

| Argument | Default | Meaning |
| -------- | ------- | ------- |
| `rviz` | `false` | Also open RViz2 with the robot, scan, color and depth image |
| `gui` | `true` | `false` runs Gazebo without its window (faster) |
| `gpu` | `true` | WSL2: render the LiDAR and camera on the GPU through d3d12 (`false`: on the CPU, about 3x slower than real time) |
| `x`, `y`, `yaw` | `0.0` | Spawn pose in the world (m, m, rad) |
| `world` | small house | Path to another `.world` / `.sdf` file |
| `odom` | `limo` | `limo`: `/odom` like the real base (heading from the gyro, distance from the wheels); `wheels`: from the wheel turns only (drifts much more in turns); `exact`: the true pose |
| `lidar_dropout` | `0.12` | Share of LiDAR returns read as 0.0 in each scan (the real robot: 0.12) |
| `lidar_noise` | `0.01` | LiDAR range noise std dev (m) |
| `gyro_bias` | `0.0` | Gyro bias (rad/s), the heading drifts by this while driving |
| `lateral_friction`, `body_mass`, `track_scale`, `radius_scale` | | Physics variations, see `testing/limo_navigation/HOW_TO_TEST.md` |

Example: `ros2 launch limo_sim sim.launch.py rviz:=true gui:=false`

## Topics and frames

| ROS 2 topic | Type | Direction |
| ----------- | ---- | --------- |
| `/cmd_vel` | `geometry_msgs/Twist` | to the robot |
| `/odom` | `nav_msgs/Odometry` | from the robot, 50 Hz, heading from the gyro, distance from the wheels (drifts) |
| `/scan` | `sensor_msgs/LaserScan` | -110° to +110°, 263 beams, 0.03–12 m, 10 Hz; 0.0 = no return |
| `/camera/color/image_raw`, `/camera/color/camera_info` | `Image`, `CameraInfo` | 640 × 480, 15 Hz |
| `/camera/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | JPEG copy of the color image |
| `/camera/depth/image_raw` | `Image` (32-bit float, m) | aligned to color, 0.3–3 m |
| `/imu` | `sensor_msgs/Imu` | 100 Hz, gyro in 0.1°/s steps, orientation = heading only |
| `/sim/ground_truth` | `nav_msgs/Odometry` | sim only: the true pose (not with `odom:=exact`) |
| `/tf`, `/tf_static`, `/joint_states`, `/clock` | | |

TF tree, the same frames as the real robot: `odom → base_footprint → base_link → laser_link, camera_link → camera_color_optical_frame`, and `base_footprint → imu_link, *_wheel_link`. `base_footprint` is on the floor, centred between the wheels; `base_link` is 0.15 m above it. Every node must run with `use_sim_time:=true`.

### Sim and the real robot

Checked against the real LIMO (limo003523, lab image `limo-lab:jazzy`) on 2026-12-08:

| | Real robot | Sim |
| --- | --- | --- |
| Frames | `odom → base_footprint → base_link → laser_link` | same |
| `/scan` | -110° to +110°, 263 beams, 10 Hz, 0.03–12 m; no return = 0.0; 12 % of the returns read 0.0 per scan; noise about 3 mm | same (`lidar_sim`); noise 1 cm |
| `/odom` | limo_base: wheel speed + gyro heading, starts at 0, about 50 Hz | same (`limo_base_sim`, `odom:=limo`) |
| `/imu` | gyro in 0.1°/s steps (exactly 0 standing still, so no drift then), heading only | same (`limo_base_sim`) |
| Camera | not started by the lab's `robot.launch.py`: no image topics | color, depth, camera info |
| `/limo_status` | battery, motion mode (`limo_msgs`) | not simulated |
| `/joint_states` | wheel names, positions always 0 | real wheel angles |

Not measured yet (needs the robot driving): acceleration, delay between `/cmd_vel` and motion, how
much the real robot under-turns. The sim's skid steering turns about 79 % of the command.

## Develop against the sim

Anything that runs on the robot can run against the sim unchanged, since the topics are the same. Start the sim, then in another sourced terminal start your node. Nodes that use ROS time (TF, Nav2, slam_toolbox) need `use_sim_time:=true`.

### limo_server against the sim

`limo_server` (`source/connector/server`) with its `ros2` backend. `rclpy` comes from ROS 2, not pip, so this runs in WSL next to the sim, not in a Windows venv.

Once: a venv in the WSL home that can see the ROS 2 Python packages:

```bash
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages ~/venvs/limo_server
source ~/venvs/limo_server/bin/activate
pip install -e <path to source/connector/server>
```

Every time, with the sim running:

```bash
source /opt/ros/jazzy/setup.bash
source ~/venvs/limo_server/bin/activate
python -m limo_server --backend ros2
```

From Windows, `http://127.0.0.1:8000/docs` works directly (WSL forwards `localhost`), as do the `limo` client and `source/connector/server/limo_server.http`.

### Expose the server to other devices

To reach the server from another laptop or phone on the same network, the server must listen on every interface and the port must be opened on Windows.

1. Start the server with a token, so only people who know it can drive the robot:

   ```bash
   python -m limo_server --backend ros2 --host 0.0.0.0 --token <secret>
   ```

2. Let WSL share the Windows network address (Windows 11 22H2 or newer). Create `C:\Users\<you>\.wslconfig` with:

   ```ini
   [wsl2]
   networkingMode=mirrored
   ```

   then restart WSL from PowerShell: `wsl --shutdown`, and open Ubuntu again.

3. Open port 8000 in PowerShell **as administrator** (once):

   ```powershell
   New-NetFirewallHyperVRule -Name limo-server -DisplayName "limo_server 8000" -Direction Inbound -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -Protocol TCP -LocalPorts 8000
   New-NetFirewallRule -DisplayName "limo_server 8000" -Direction Inbound -Protocol TCP -LocalPort 8000 -Action Allow
   ```

4. Find the Windows IP with `ipconfig` (IPv4 address of the Wi-Fi adapter). Other devices use `http://<windows-ip>:8000`, with header `Authorization: Bearer <secret>`.

Without mirrored mode (older Windows), forward the port to WSL instead. WSL's address changes after every restart, so run this again each time (PowerShell as administrator, plus the `New-NetFirewallRule` line above once):

```powershell
$ip = (wsl hostname -I).Trim().Split(" ")[0]
netsh interface portproxy add v4tov4 listenaddress=0.0.0.0 listenport=8000 connectaddress=$ip connectport=8000
```

Close it again when done:

```powershell
Remove-NetFirewallRule -DisplayName "limo_server 8000"
Remove-NetFirewallHyperVRule -Name limo-server
netsh interface portproxy delete v4tov4 listenaddress=0.0.0.0 listenport=8000
```

## Robot model

[urdf/limo.urdf.xacro](limo_sim/urdf/limo.urdf.xacro): a LIMO Pro in four-wheel differential mode, made of simple shapes. Size, wheelbase (0.20 m), track (0.172 m) and wheel radius (0.045 m) match the real robot. The LiDAR mount (0.103 m ahead, 0.116 m up) is the one in AgileX's `limo_four_diff.xacro`; the camera position is an estimate: update `camera_x/z` once it is measured on the robot (issue T1).

Two small nodes stand in for the real drivers, so the stack gets the same data as on the robot: `lidar_sim.py` (`/sim/scan_raw` → `/scan`) and `limo_base_sim.py` (`/sim/imu_raw` → `/imu`, wheel speeds → `/odom`).

The body has a gap between the lower chassis and the top deck at LiDAR height, so the scan never hits the robot itself.

## World

[worlds/small_house](limo_sim/worlds/small_house): the AWS RoboMaker small house, about 19 × 11 m. It has a living room, kitchen, bedroom and gym corner, with chairs, tables, a sofa, bed, TV, vase and ball. Source and licences: [NOTICE](limo_sim/worlds/small_house/NOTICE).

`maps/home2.yaml` is a ready 2D map of the house (5 cm per pixel) in the same coordinates as Gazebo, usable with the Nav2 map server.

The world can also be opened without ROS:

```bash
cd simulation/limo_sim/worlds/small_house
GZ_SIM_RESOURCE_PATH=$PWD/models gz sim small_house.world
```
