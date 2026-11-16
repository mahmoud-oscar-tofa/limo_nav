# Issues
Every issue needed to finish LIMO-NAV, grouped by person. The goal is the behaviour in [expected_result.md](expected_result.md); models, topics and folders are defined in [project.md](project.md).

Create each issue on GitHub following [scrum.md](scrum.md), then make its branch and worktree following [worktrees.md](worktrees.md).

Each issue has:
- **Branch / folder**: where the work goes (folder = branch with `-` → `/`)
- **Phase** and **Depends on**
- **Output**: the files, nodes and topics that must exist when it is done
- **Tasks**: what to do, with the model, package and parameters to use
- **Done when**: the check that closes the issue

IDs: **T** = Tofa, **O** = Oscar, **M** = Mahmud, **S** = shared.

# Fixed values
Used across issues. Change them only through S2.

| Name | Value |
| ---- | ----- |
| Normal Nav2 speed (search, return) | 0.5 m/s |
| Guiding Nav2 speed | 0.35 m/s |
| LightNav-0 approach speed (`vln_mpc` `objnav_v_max`) | 0.3 m/s |
| Search spin speed | 0.5 rad/s |
| Collision monitor stop / slow zone (ahead of footprint) | 0.20 m / 0.50 m at 40 % speed |
| Target confirmed | target class with confidence ≥ 0.5 in ≥ 5 of the last 10 frames |
| Guide hand-over to LightNav-0 | Nav2 goal 1.5 m in front of the object, facing it |
| Arrived | LightNav-0 `stop` flag, or object ≤ 0.5 m away (YOLO26 + depth) |
| Keep-up: wait / resume / re-alert | user > 1.5 m → stop; user ≤ 1.0 m → resume; re-alert every 10 s |
| LightNav-0 instruction | `Go to the <class> in front and stop.` |
| Demo objects (COCO classes) | `bottle`, `cup`, `backpack`, `laptop`, `chair` (change in O3 only) |

# Order at a glance
| Phase | Tofa | Oscar | Mahmud | Shared |
| ----- | ---- | ----- | ------ | ------ |
| 1 Research & setup | T1, T2, T3 | O1 | M1, M2, M4 | S1, S2 |
| 2 Building blocks | T4, T5, T6, T8, T13 | O2, O3, O6, O7 | M3, M5, M6 | S2 |
| 3 Data | T11, T12 | O8, O10 (test sets) | M9 (start) | S3 |
| 4 Fine-tune & optimize | T7 | O4, O5, O9 | M7, M8, M9 | |
| 5 Mission integration & evaluation | T9, T10, T13 | O10 | M10 | S4, S5 |
| 6 Demo | T14 (optional) | | | S6, S7, S8 |

# Coverage
| Requirement | Issues |
| ----------- | ------ |
| Listen, transcribe (Moonshine), extract target | O2, M5 |
| Save start 2D pose on the map | T4 (slam_toolbox), T9 |
| Search pre-mapped points (frontier optional) | T7, T14 |
| Scan the room with YOLO26 | O3, T7, M5 |
| Object 3D position on the map | O4 |
| Return to start with LiDAR + Nav2 | T5, T9 |
| Alert the user | T10 |
| Guide at human-following speed | T5, T10 |
| Final approach with LightNav-0 | O6, O7, T8, T10, M4, M6 |
| Keep up: stop and wait | O5, T10 |
| LiDAR safety | T6 |
| Teleop + 30–60 demonstrations | T3, T11, T12, S3 |
| Fine-tuning, split by trajectory | O8, O9 |
| Jetson deployment, FP16, quantization, Hz/latency/memory/size | M2–M8 |
| Evaluation: target selection, success, interventions, configurations | O10, M9, M10, T13 |
| Integration, testing, documentation, demo, presentation | S1–S8 |

---

# Tofa: Mapping, ROS 2 & Robot Navigation
Deliverables: SLAM map, Nav2 setup, safety layer, search / return / guide / keep-up mission, LIMO adapter, recorded demonstrations, navigation tests.

## T1 Research: ROS 2, LiDAR, slam_toolbox, Nav2
- **Branch / folder**: `research-ros2_navigation` → `research/ros2_navigation/`
- **Phase**: 1
- **Output**: `research/ros2_navigation/README.md` with sources; entries in `CITATIONS.bib`
- **Tasks**
  - [ ] ROS 2 pieces used: nodes, topics, actions, launch, parameters, TF2, rosbag2 (`mcap`), RViz2
  - [ ] `sensor_msgs/LaserScan` on the LIMO LiDAR: range, angle range, rate, blind spots
  - [ ] slam_toolbox: `online_async` mapping, serializing the pose graph, localization mode
  - [ ] Nav2: `navigation_launch.py`, Regulated Pure Pursuit, costmaps, velocity smoother, `spin` behaviour, `nav2_collision_monitor`, `nav2_simple_commander`
  - [ ] `twist_mux` priorities and locks
  - [ ] Guide robots: comfortable guiding speed and follower distance (sources for the fixed values)
- **Done when**: each topic above has a short section with at least one source

## T2 Robot bring-up: sensors, audio and RViz2
- **Branch / folder**: `code-limo_bringup` → `code/limo_bringup/`
- **Phase**: 1
- **Depends on**: T1
- **Output**: `launch/limo_bringup.launch.py`, `rviz/limo.rviz`, updated topic table in [project.md](project.md#interfaces-draft)
- **Tasks**
  - [ ] Record Ubuntu, ROS 2 distro and JetPack version of the LIMO Pro in the package README
  - [ ] One launch file starting the LIMO base driver (`/odom`, `/cmd_vel`), LiDAR driver (`/scan`) and the RGB-D camera driver with depth aligned to color
  - [ ] Static TF for `base_link → laser` and `base_link → camera_link` from measured mount positions
  - [ ] Measure the robot footprint (m) for Nav2
  - [ ] Measure which LiDAR angles are blocked by the robot body (needed for O5)
  - [ ] Check microphone (`arecord -l`) and speaker (`aplay -l`); if there is no speaker, add a USB speaker
  - [ ] Write the real topic names, types and rates into [project.md](project.md#interfaces-draft)
  - [ ] RViz2 config with scan, color image, depth, odometry and TF
- **Done when**: `ros2 launch limo_bringup limo_bringup.launch.py` starts everything and `ros2 topic hz` shows `/scan`, `/odom`, color and depth at their expected rates

## T3 Teleoperation
- **Branch / folder**: `code-limo_teleop` → `code/limo_teleop/`
- **Phase**: 1
- **Depends on**: T2
- **Output**: `launch/teleop.launch.py`, `config/joy.yaml`
- **Tasks**
  - [ ] `joy` + `teleop_twist_joy` with a deadman button (`enable_button`), max 0.5 m/s and 1.0 rad/s
  - [ ] Output remapped to `/nav/teleop_cmd_vel` (to `/cmd_vel` directly until T6 is done)
  - [ ] A second gamepad button publishes `true` on `/safety/estop` (used as a `twist_mux` lock in T6)
- **Done when**: the robot drives only while the deadman is held, and stops within 0.5 s of releasing it

## T4 Map the test area with slam_toolbox
- **Branch / folder**: `code-limo_mapping` → `code/limo_mapping/`
- **Phase**: 2
- **Depends on**: T2, T3
- **Output**: `config/mapping.yaml`, `config/localization.yaml`, `launch/mapping.launch.py`, `launch/localization.launch.py`; map files on shared storage (S1)
- **Tasks**
  - [ ] slam_toolbox `online_async` mapping at 0.05 m resolution
  - [ ] Drive the whole test area with teleop at ≤ 0.3 m/s
  - [ ] Save the map image with `ros2 run nav2_map_server map_saver_cli -f test_area` and the pose graph with the `/slam_toolbox/serialize_map` service
  - [ ] Localization launch: slam_toolbox localization mode loading the serialized map, start pose given as parameter
  - [ ] Mark 3 reference spots on the floor and measure their map coordinates
- **Done when**: after a restart at each reference spot, the localized pose is within 0.15 m of the measured position

## T5 Nav2 setup
- **Branch / folder**: `code-limo_nav2` → `code/limo_nav2/`
- **Phase**: 2
- **Depends on**: T4
- **Output**: `config/nav2_params.yaml`, `launch/nav2.launch.py`
- **Tasks**
  - [ ] `nav2_bringup` `navigation_launch.py` (no AMCL or map server; slam_toolbox gives `map → odom`)
  - [ ] Footprint from T2, inflation radius 0.25 m, rolling local costmap 3 × 3 m
  - [ ] Regulated Pure Pursuit controller, `desired_linear_vel` 0.5 m/s; mission control switches it to 0.35 m/s for guiding via the `/controller_server` parameter `FollowPath.desired_linear_vel`
  - [ ] `spin` behaviour `max_rotational_vel` 0.5 rad/s
  - [ ] Final Nav2 velocity output remapped to `/nav/nav2_cmd_vel`
  - [ ] Goal tolerance 0.15 m, 0.25 rad
- **Done when**: 10 goals spread over the map are reached at both speeds with final error ≤ 0.15 m and no collisions

## T6 LiDAR safety layer
- **Branch / folder**: `code-limo_safety` → `code/limo_safety/`
- **Phase**: 2
- **Depends on**: T2, T3
- **Output**: `config/twist_mux.yaml`, `config/collision_monitor.yaml`, node `intervention_logger`, `launch/safety.launch.py`
- **Tasks**
  - [ ] `twist_mux`: `/nav/teleop_cmd_vel` priority 100, `/nav/vla_cmd_vel` 50, `/nav/nav2_cmd_vel` 10, each with 0.5 s timeout; lock `/safety/estop` priority 255; output `/cmd_vel_mux`
  - [ ] `nav2_collision_monitor`: input `/cmd_vel_mux`, output `/cmd_vel`, source `/scan`; stop polygon 0.20 m and slowdown polygon 0.50 m (ratio 0.4) ahead of the footprint
  - [ ] `intervention_logger` node: compares `/cmd_vel_mux` with `/cmd_vel`, and publishes JSON on `/safety/intervention` (`stamp`, `source`, `reason`, `v_in`, `v_out`) when the output is reduced, when the e-stop is pressed, or when teleop takes over during a mission
- **Done when**: driving at a wall from each source slows at 0.50 m, stops before 0.20 m, and each event appears on `/safety/intervention`

## T7 Target search
- **Branch / folder**: `code-target_search` → `code/target_search/`
- **Phase**: 4
- **Depends on**: T5, O3
- **Output**: Python module `target_search.search` used by mission control; `config/search_points_test_area.yaml`
- **Tasks**
  - [ ] 6–10 search points (x, y) covering the test area, chosen so every place an object can stand is seen from at least one point
  - [ ] Visit points in order with `nav2_simple_commander` (`goToPose`) at 0.5 m/s
  - [ ] At each point run `spin` 2π; meanwhile watch `/detections` for `/mission/target_class`
  - [ ] Cancel the spin and return `FOUND` as soon as the target is confirmed (fixed values); return `NOT_FOUND` after the last point
- **Done when**: in 10 runs with the target placed at different spots it returns `FOUND` ≥ 8 times, and in 2 runs without the target it returns `NOT_FOUND`

## T8 LIMO adapter for LightNav-0
- **Branch / folder**: `code-limo_vln_adapter` → `code/limo_vln_adapter/`
- **Phase**: 2
- **Depends on**: T6, O7
- **Output**: node `limo_vln_adapter` following the `robot_deploy` "bring your own robot" interface
- **Tasks**
  - [ ] Subscribe `mpc/cmd_vel` (`geometry_msgs/TwistStamped`), publish `/nav/vla_cmd_vel` (`geometry_msgs/Twist`)
  - [ ] Command watchdog: if no `mpc/cmd_vel` for 0.35 s, publish zero velocity 3 times and stay silent
  - [ ] Pass `/odom` to `vln_mpc` (`odom` remap); check its timestamps are real robot time
  - [ ] Clamp to 0.3 m/s and 1.0 rad/s
- **Done when**: with O7's stack and instruction `Go to the chair in front and stop.`, the robot drives to the chair and stops; killing `vln_mpc` mid-run stops the robot within 0.5 s

## T9 Mission control: command, search, return
- **Branch / folder**: `code-mission_control` → `code/mission_control/`
- **Phase**: 5
- **Depends on**: T5, T7, O2, O4
- **Output**: node `mission_control`, `launch/limo_mission.launch.py` (starts every node of the system)
- **Tasks**
  - [ ] State machine in rclpy: `IDLE → COMMAND → SEARCH → LOCALIZE → RETURN → ALERT → GUIDE → APPROACH → ARRIVED`, plus `FAILED`; publish each state on `/mission/state`
  - [ ] `COMMAND`: accept `/mission/target_class` only in `IDLE`; look up TF `map → base_link` and store it as the start pose (publish `/mission/start_pose`)
  - [ ] `SEARCH`: run `target_search` (T7)
  - [ ] `LOCALIZE`: wait for `/mission/target_pose` (O4), timeout 5 s → back to `SEARCH` from the same point
  - [ ] `RETURN`: `goToPose` to the start pose at 0.5 m/s
  - [ ] `FAILED`: for "not found" or "blocked" (Nav2 goal fails twice), return to the start pose and play `failed.wav`
- **Done when**: a spoken command runs the mission up to `ALERT` with the robot back within 0.3 m of the start pose, and a run without the target ends in `FAILED` at the start pose

## T10 Mission control: alert, guide, approach, keep-up
- **Branch / folder**: `code-mission_control` → `code/mission_control/`
- **Phase**: 5
- **Depends on**: T9, T8, O5, O7
- **Output**: guide and keep-up states in `mission_control`; `sounds/` with `found.wav`, `follow.wav`, `arrived.wav`, `failed.wav`, `repeat.wav`, `unknown.wav`
- **Tasks**
  - [ ] Record the sound files (team voice); play them with `aplay`
  - [ ] `ALERT`: play `found.wav` ("I found it, follow me"), wait 3 s
  - [ ] `GUIDE`: set `FollowPath.desired_linear_vel` to 0.35; `goToPose` to the point 1.5 m in front of the object, facing it; set back to 0.5 afterwards
  - [ ] Keep-up during `GUIDE`: read `/user/distance`; > 1.5 m or NaN → cancel the goal and wait; ≤ 1.0 m → resend the goal; play `follow.wav` every 10 s while waiting. If O5 uses turn-and-check, run the Nav2 `spin` 180° every 3 m of travel to measure
  - [ ] `APPROACH`: publish `vln/instruction` `Go to the <class> in front and stop.` and `mpc/enable true`; finish on the `stop` flag in `vln/response`, or object ≤ 0.5 m, or 30 s timeout
  - [ ] `ARRIVED`: `mpc/enable false`, empty `vln/instruction`, play `arrived.wav`
- **Done when**: in 5 guided runs the robot ends within 0.5 m of the object, never moves on while the user is more than 1.5 m behind, and resumes without a new command

## T11 Demonstration recording
- **Branch / folder**: `code-demo_recording` → `code/demo_recording/`
- **Phase**: 3
- **Depends on**: T2, T3, O3, S2
- **Output**: `scripts/record_demo.py`, `scripts/check_bag.py`
- **Tasks**
  - [ ] `record_demo.py --traj-id <id> --target <class>`: writes `Go to the <class> in front and stop.` to `vln/instruction`, records an `mcap` bag of the topics in the [demonstration format](project.md#interfaces-draft) with O3's detection node running, and appends a row to `material/demonstrations/index.csv` when stopped
  - [ ] `check_bag.py`: fails if any topic is missing, color < 10 Hz, `/odom` < 20 Hz, or a gap > 0.5 s
- **Done when**: a recorded demo passes `check_bag.py` and O8's pipeline reads it

## T12 Collect 30–60 approach demonstrations
- **Branch / folder**: `material-demonstrations` → `material/demonstrations/`
- **Phase**: 3
- **Depends on**: T11, S3
- **Output**: `material/demonstrations/index.csv` and `PLAN.md` (bags on shared storage)
- **Tasks**
  - [ ] Plan in `PLAN.md`: 5 demo objects × 3 start distances (1.5, 2.5, 3.5 m) × 4 start angles (0°, ±30°, behind-left), varied object placement and lighting
  - [ ] Teleop each approach smoothly at ≤ 0.3 m/s and stop ≤ 0.5 m in front of the object
  - [ ] At least 30 passing `check_bag.py` (aim for 60); mark failed ones `success=0`
- **Done when**: `index.csv` lists ≥ 30 successful demos covering all 5 objects

## T13 Navigation tests
- **Branch / folder**: `testing-limo_navigation` → `testing/limo_navigation/`
- **Phase**: 2 (safety, Nav2) and 5 (mission)
- **Depends on**: T5, T6; T10 for guiding tests
- **Output**: `testing/limo_navigation/README.md` with procedure, results tables and plots
- **Tasks**
  - [ ] Safety: drive at a box at 0.2, 0.35 and 0.5 m/s, 5 runs each; measure the stop distance
  - [ ] Nav2: 10 goals × 2 speeds; final position error
  - [ ] Return: 10 returns to the start pose; final error
  - [ ] Keep-up: user stops at 3 points along the route, 5 runs; time until the robot stops, and resume behaviour
- **Done when**: stop distance never < 0.10 m, the Nav2 and return errors meet T5/T9, keep-up stop ≤ 2 s

## T14 (Optional) Frontier exploration
- **Branch / folder**: `code-limo_exploration` → `code/limo_exploration/`
- **Phase**: 6, only if time is left
- **Output**: frontier-based search mode in `target_search`
- **Tasks**
  - [ ] slam_toolbox in mapping mode during the mission; pick the nearest frontier on `/map`; spin there with YOLO26
- **Done when**: the robot finds a target in an area left out of the saved map

---

# Oscar: Vision-Language Model & Perception
Deliverables: speech-to-target node, YOLO26 detection, object localization, user tracking, LightNav-0 robot stack, preprocessing pipeline, fine-tuned LightNav-0, validation results.

## O1 Research: LightNav-0, YOLO26, Moonshine, localization
- **Branch / folder**: `research-vla_navigation` → `research/vla_navigation/`
- **Phase**: 1
- **Output**: `research/vla_navigation/README.md`; entries in `CITATIONS.bib`
- **Tasks**
  - [ ] LightNav-0 paper and repo: prompt templates (`src/lightnav/prompts.py`), SlowFast history (`slowfast.py`), pointing tokens, RVQ action tokenizer, `eval_config.json`, `robot_deploy` (`vln_client`, `vln_mpc`), prompt guide
  - [ ] What fine-tuning LightNav-0 needs: training targets (`<apos_*>`, `<opos_*>`, `<act_l*_*>`), waypoint spacing, GPU memory for LoRA on a 4B model
  - [ ] YOLO26: sizes n/s, COCO classes, Ultralytics predict/track/train/export API
  - [ ] Moonshine Streaming Tiny: input format (16 kHz mono), `transformers` usage, generation length limit
  - [ ] Back-projecting a pixel + depth into 3D with camera intrinsics, and TF to `map`
- **Done when**: each item has a short section with sources, and the training-target format for LightNav-0 is written down

## O2 Speech command node (Moonshine)
- **Branch / folder**: `code-speech_command` → `code/speech_command/`
- **Phase**: 2
- **Depends on**: O1, T2, M2
- **Output**: node `speech_command`, `config/targets.yaml`
- **Tasks**
  - [ ] Capture 16 kHz mono from the LIMO microphone
  - [ ] Energy-based voice activity detection: start above a calibrated RMS threshold, end after 0.8 s of silence, max 6 s
  - [ ] Transcribe with `moonshine-ai/moonshine-streaming-tiny` (`MoonshineStreamingForConditionalGeneration`, FP16 on GPU, `max_length` limited as in the model card)
  - [ ] Command words: transcript must contain `find`, `where is` or `look for`; otherwise ignore
  - [ ] `targets.yaml` maps phrases to demo classes, e.g. `bottle: [water bottle, bottle, drink]`, `cup: [cup, mug]`, `backpack: [backpack, bag, rucksack]`, `laptop: [laptop, computer]`, `chair: [chair, seat]`
  - [ ] Publish `/mission/instruction` (transcript) and `/mission/target_class`; for a command with no known phrase, play `unknown.wav`; for an empty transcript play `repeat.wav`
- **Done when**: on the speech test set (O10) the correct class comes out for ≥ 90 % of commands, and no unknown-object command starts a mission

## O3 Object detection node (YOLO26)
- **Branch / folder**: `code-object_detection` → `code/object_detection/`
- **Phase**: 2
- **Depends on**: O1, T2
- **Output**: node `object_detection`; labelled detection test set (shared storage) with `limo_objects.yaml`
- **Tasks**
  - [ ] rclpy node using Ultralytics `YOLO(model_path)`, parameters `model_path` (default `yolo26s.pt`, Jetson uses M5's TensorRT engine), `conf` 0.5, `imgsz` 640
  - [ ] Detect only `/mission/target_class` and `person`; publish `vision_msgs/Detection2DArray` on `/detections` (class name as hypothesis id) and an annotated image on `/detections/image`
  - [ ] Record 200 LIMO camera images of the 5 demo objects in the test area; label them in YOLO format (CVAT)
  - [ ] Measure mAP50 per object; replace any object below 0.7 with another COCO object, or fine-tune with `yolo train model=yolo26s.pt data=limo_objects.yaml epochs=50`
- **Done when**: every demo object reaches mAP50 ≥ 0.7 on the test set, and the node publishes on the robot

## O4 Object localization on the map
- **Branch / folder**: `code-object_localization` → `code/object_localization/`
- **Phase**: 4
- **Depends on**: O3, T2, T4
- **Output**: node `object_localization`
- **Tasks**
  - [ ] For each target detection: median depth over the inner 50 % of the box, ignoring 0 and values outside 0.3–4.0 m
  - [ ] Back-project the box centre with `/camera/color/camera_info` intrinsics to a 3D point in the camera frame
  - [ ] Transform to `map` with TF2; average 5 consecutive detections; reject if spread > 0.2 m
  - [ ] Publish `/mission/target_pose` (position = object, orientation facing from the robot) and an RViz2 marker
  - [ ] Also publish `/target/distance` (`std_msgs/Float32`) for the arrival check in T10
- **Done when**: over 10 placements of the demo objects, the mean error to tape-measured positions is ≤ 0.3 m

## O5 User tracking for keep-up
- **Branch / folder**: `code-user_tracking` → `code/user_tracking/`
- **Phase**: 4
- **Depends on**: O3, T2
- **Output**: node `user_tracking` publishing `/user/distance` (`std_msgs/Float32`, NaN = not seen)
- **Tasks**
  - [ ] Choose the method from T2's measurement of blocked LiDAR angles:
    - LiDAR (if 135°–225° behind the robot is visible): cluster `/scan` points 0.3–3.0 m in the rear sector, keep clusters 0.1–0.6 m wide, follow the one nearest the last user position
    - Turn-and-check (otherwise): when the robot faces the user (T10 spin), use the YOLO26 `person` box with the largest area + median depth
  - [ ] NaN after 1 s without the user
- **Done when**: during 5 guided walks, `/user/distance` is within ±0.3 m of tape-measured distances, and a stopped user is reported beyond 1.5 m within 2 s

## O6 LightNav-0 baseline on a PC
- **Branch / folder**: `code-nav_model` → `code/nav_model/`
- **Phase**: 2
- **Depends on**: O1
- **Output**: `scripts/setup_lightnav.sh`, `scripts/predict_clips.sh`, baseline notes in `testing/nav_model/baseline.md` (via O10's branch)
- **Tasks**
  - [ ] `pip install "lightnav[vllm,video] @ git+https://github.com/lightrobo/LightNav-0"` and `hf download LightOriginsHQ/LightNav-0` on a GPU PC (weights stay on shared storage)
  - [ ] Record 10 LIMO camera clips approaching demo objects (teleop)
  - [ ] Run `lightnav-predict --backend vllm_local --fps 4 --instruction "Go to the <class> in front and stop."` on each clip; render with `lightnav-render`
  - [ ] Note where predictions go wrong (wrong object, overshoot, no stop)
- **Done when**: predictions for all 10 clips are rendered and the failure notes are written

## O7 LightNav-0 robot stack
- **Branch / folder**: `code-lightnav_robot` → `code/lightnav_robot/`
- **Phase**: 2
- **Depends on**: O6, T2
- **Output**: `vln_client` and `vln_mpc` copied from `robot_deploy` (keep the Apache-2.0 `LICENSE` and a `NOTICE` with the source commit), `launch/lightnav_robot.launch.py`, `config/vln_mpc_limo.yaml`
- **Tasks**
  - [ ] `vln_client`: `image_topic` `/camera/color/image_raw`, `image_transport` `compressed`; publish the server URL on `vln/server_url` at launch from a `server_url` argument
  - [ ] `vln_mpc` for the LIMO: `objnav_v_max` 0.3, `w_max` 1.0, `a_max_v` 0.5, `a_max_w` 1.5, `odom` → `/odom`; publish `objnav` on `vln/mode`
  - [ ] Include T8's `limo_vln_adapter` in the launch file
  - [ ] Live test with `lightnav-serve --task vln` (M6)
- **Done when**: on the robot, `Go to the chair in front and stop.` on `vln/instruction` plus `mpc/enable true` makes the robot drive to the chair and stop, with `vln/status` `RUNNING` and then `IDLE` after an empty instruction

## O8 Dataset pipeline for LightNav-0
- **Branch / folder**: `code-nav_dataset` → `code/nav_dataset/`
- **Phase**: 3
- **Depends on**: O1, T11
- **Output**: `build_dataset.py`; dataset on shared storage with `train.jsonl`, `val.jsonl`, `test.jsonl`, `stats.md`
- **Tasks**
  - [ ] Read every successful bag in `index.csv`
  - [ ] Sample frames at 4 fps; resize to the checkpoint's `video_size` (256 × 448) the same way as `lightnav` preprocessing
  - [ ] For each sample frame: the frame history as LightNav-0 builds it, the instruction, the next 10 waypoints `[forward_m, lateral_m, yaw_rad]` in `base_link` at that frame from `/odom` (same waypoint spacing as the released checkpoint), the stop label, and the object pixel (YOLO26 box centre from `/detections`)
  - [ ] Encode waypoints into the three `<act_l*_*>` tokens with the shipped `action_tokenizer` codebooks; check that decoding gives back the waypoints within 5 cm
  - [ ] Split **by trajectory** 70 / 15 / 15 with a fixed seed; no trajectory in two splits
- **Done when**: `python build_dataset.py --index material/demonstrations/index.csv --out <dir>` produces the three splits and `stats.md` (trajectories, samples, objects per split)

## O9 Fine-tune LightNav-0
- **Branch / folder**: `code-nav_model` → `code/nav_model/`
- **Phase**: 4
- **Depends on**: O8, T12
- **Output**: `train_lora.py`, `configs/lora.yaml`, merged checkpoint (shared storage) loadable by `lightnav-serve`, training curves
- **Tasks**
  - [ ] Training with `transformers` + `peft` on `Qwen3VLForConditionalGeneration`: prompt byte-identical to `prompts.py`, loss only on the pointing and action tokens
  - [ ] LoRA rank 16 on the language model's attention and MLP projections, vision tower frozen, bf16, gradient checkpointing, batch 1 with 8 accumulation steps, learning rate 1e-4, 3 epochs (starting values in `lora.yaml`)
  - [ ] Train on a ≥ 24 GB GPU; keep the checkpoint with the lowest validation loss
  - [ ] Merge LoRA into the weights; copy `action_tokenizer/` and `eval_config.json` so `lightnav-serve --model_path <merged>` works
- **Done when**: `lightnav-serve` loads the merged checkpoint, its validation waypoint error is below the pretrained model's, and training reruns from `lora.yaml`

## O10 Perception and model validation
- **Branch / folder**: `testing-perception` → `testing/perception/` and `testing-nav_model` → `testing/nav_model/`
- **Phase**: 3–5
- **Depends on**: O2, O3, O4, O6, O9
- **Output**: `testing/perception/README.md`, `testing/nav_model/README.md`, scripts and result tables
- **Tasks**
  - [ ] Speech test set: 50 recorded commands from all three team members (10 per demo object incl. synonyms) + 10 unknown-object commands; target-class accuracy
  - [ ] Detection: mAP50 and recall per object on O3's test set
  - [ ] Localization: error per placement from O4
  - [ ] LightNav-0 offline on the test split: average and final waypoint error, stop accuracy, pretrained vs fine-tuned
  - [ ] LightNav-0 on the robot: 10 final approaches each, pretrained vs fine-tuned; success = stop ≤ 0.5 m in front of the object
- **Done when**: all five results tables are written up

---

# Mahmud: Edge AI Optimization & Evaluation
Deliverables: Jetson deployment of Moonshine and YOLO26, LightNav-0 serving, optimization comparisons, benchmarking scripts, mission evaluation results.

## M1 Research: Jetson deployment and evaluation metrics
- **Branch / folder**: `research-edge_ai` → `research/edge_ai/`
- **Phase**: 1
- **Output**: `research/edge_ai/README.md`; entries in `CITATIONS.bib`
- **Tasks**
  - [ ] Jetson Orin Nano: memory (8 GB shared CPU/GPU), power modes (`nvpmodel`, `jetson_clocks`), measuring memory with `tegrastats` (`nvidia-smi` shows N/A on Jetson)
  - [ ] Ultralytics TensorRT export: FP16 (`half=True`) and INT8 (`int8=True` with calibration data)
  - [ ] FP16 inference for Moonshine with `transformers`
  - [ ] LightNav-0 serving: `vllm_local` vs `hf` backend, `--quantization fp8_llm_only`, `--gpu_memory_utilization`, memory numbers from the repo's `CONFIGURATION.md` and `JETSON_THOR.md`; 4-bit loading options for the `hf` backend
  - [ ] Metrics: success rate, SPL, time to goal, interventions per run
- **Done when**: each item has a short section with sources

## M2 Jetson environment
- **Branch / folder**: `code-edge_deploy` → `code/edge_deploy/`
- **Phase**: 1
- **Depends on**: M1, T2
- **Output**: `setup_jetson.sh`, `README.md` with versions and power mode
- **Tasks**
  - [ ] Record L4T/JetPack (`cat /etc/nv_tegra_release`), CUDA, cuDNN and TensorRT versions
  - [ ] Python venv with `--system-site-packages` (keeps ROS 2 `rclpy`): NVIDIA's PyTorch wheel for this JetPack, `ultralytics`, `transformers` from git (Moonshine Streaming needs it)
  - [ ] Set the highest `nvpmodel` mode and `jetson_clocks`; record the mode number used for every test
- **Done when**: `setup_jetson.sh` rebuilds the venv, `torch.cuda.is_available()` is true, `yolo predict model=yolo26s.pt` runs on the GPU and Moonshine transcribes a sample WAV

## M3 Benchmark scripts
- **Branch / folder**: `code-edge_benchmark` → `code/edge_benchmark/`
- **Phase**: 2
- **Depends on**: M2
- **Output**: `bench.py`, `results/*.csv`
- **Tasks**
  - [ ] `bench.py --kind yolo|moonshine|lightnav --model <path> --inputs <dir> --runs 200 --warmup 20 --config <name>`
  - [ ] CSV columns: `config, model_size_mb, latency_mean_ms, latency_p95_ms, hz, peak_ram_mb, power_mode`; RAM from `tegrastats` during the run
  - [ ] Fixed input sets: 200 test images (O3), 50 WAV commands (O10), 10 clips (O6)
  - [ ] In-ROS rates: `ros2 topic hz /detections` and `vln/response` during a live run, written to the same CSV
- **Done when**: one command per model writes a CSV row, and repeated runs differ by < 10 %

## M4 LightNav-0 placement decision
- **Branch / folder**: `research-edge_ai` → `research/edge_ai/`
- **Phase**: 1–2
- **Depends on**: M1, M2, O6
- **Output**: `research/edge_ai/lightnav_placement.md`; decision written into [project.md](project.md#models-and-tools)
- **Tasks**
  - [ ] On the Orin Nano with ROS 2, Nav2, Moonshine and YOLO26 running: try LightNav-0 with the `hf` backend in bf16 (expected to fail: ~10 GB weights), then with 4-bit weights
  - [ ] For each attempt that loads: peak RAM, Hz, and waypoint difference to the PC bf16 output on the 10 clips (O6)
  - [ ] Rule: on-board only if total RAM < 7 GB, ≥ 1 Hz and mean waypoint difference ≤ 0.1 m; otherwise serve from a GPU host (≥ 24 GB GPU) on the robot's Wi-Fi
- **Done when**: the decision and measurements are written up and the team agrees in S2

## M5 Deploy Moonshine and YOLO26 on the Jetson
- **Branch / folder**: `code-edge_deploy` → `code/edge_deploy/`
- **Phase**: 2
- **Depends on**: M2, M3, O2, O3
- **Output**: baseline models on the Jetson used by O2 and O3; baseline CSV rows
- **Tasks**
  - [ ] Moonshine Streaming Tiny FP32 in `speech_command` on the Jetson
  - [ ] YOLO26 `yolo26s.pt` and `yolo26n.pt` (PyTorch FP32) in `object_detection` on the Jetson
  - [ ] Check outputs equal PC outputs on 20 images / 10 WAVs
  - [ ] Benchmark with M3 (config names `moonshine_fp32`, `yolo26s_fp32`, `yolo26n_fp32`)
- **Done when**: both nodes run on the Jetson with matching outputs and their baseline rows are in the CSV

## M6 LightNav-0 serving
- **Branch / folder**: `code-edge_deploy` → `code/edge_deploy/`
- **Phase**: 2
- **Depends on**: M4, O6
- **Output**: `serve_lightnav.sh` (host or Jetson, per M4), README with how to start it before a mission
- **Tasks**
  - [ ] `lightnav-serve --task vln --model_path <ckpt> --backend vllm_local --port 8051` (or the M4 on-board setup)
  - [ ] Choose `--aspect_mode` for the LIMO camera: compare `stretch` and `keep` on the 10 clips, keep the better one
  - [ ] If on a host: fixed IP on the robot's Wi-Fi; measure round-trip time from `vln_client`
  - [ ] Closed-loop rate on the robot (`vln/response` Hz) with M3
- **Done when**: the server starts with one command, O7's stack connects, and the closed loop runs at ≥ 1 Hz

## M7 Optimization comparisons
- **Branch / folder**: `code-edge_optimization` → `code/edge_optimization/`
- **Phase**: 4
- **Depends on**: M5, M6, O3, O10
- **Output**: `export_yolo.sh`, comparison tables in `code/edge_optimization/README.md`
- **Tasks**
  - [ ] YOLO26 s and n: PyTorch FP32 vs TensorRT FP16 (`yolo export format=engine half=True`) vs TensorRT INT8 (`int8=True data=limo_objects.yaml`); mAP50 on O3's test set, latency, Hz, RAM, size
  - [ ] Moonshine: FP32 vs FP16; target-class accuracy on the speech test set, latency
  - [ ] LightNav-0: bf16 vs `fp8_llm_only` (if the host GPU supports fp8) or the 4-bit setup from M4; waypoint difference to bf16, Hz, memory
  - [ ] Pick the demo configuration per model: YOLO26 must give ≥ 10 Hz on `/detections` with mAP50 drop ≤ 0.05
- **Done when**: one table per model is written up and the chosen configurations are set as defaults in O2, O3 and M6

## M8 Deploy fine-tuned LightNav-0
- **Branch / folder**: `code-edge_deploy` → `code/edge_deploy/`
- **Phase**: 4
- **Depends on**: O9, M7
- **Output**: fine-tuned model served by `serve_lightnav.sh`; CSV rows
- **Tasks**
  - [ ] Serve the merged checkpoint from O9 with the precision chosen in M7
  - [ ] Check waypoints against O9's PC output on 10 test samples
  - [ ] Benchmark with M3
- **Done when**: the fine-tuned model drives O7's stack on the robot at ≥ 1 Hz

## M9 Evaluation protocol
- **Branch / folder**: `testing-evaluation` → `testing/evaluation/`
- **Phase**: 3–4
- **Depends on**: M1, T6, T9
- **Output**: `testing/evaluation/PROTOCOL.md`, `run_sheet.csv`, `compute_metrics.py`
- **Tasks**
  - [ ] Scenarios: 5 objects × 2 placements = 10 full missions; 2 missions without the target; 5 missions where the user stops twice during guiding
  - [ ] For each run log `/mission/state`, `/safety/intervention`, `/tf`, `/user/distance` in an `mcap` bag, plus tape-measured object and stop positions in `run_sheet.csv`
  - [ ] `compute_metrics.py`: command success, search success and time, localization error, return error, guide success, final distance to object, keep-up stop time, interventions per run, total mission time
  - [ ] Fix the *(target)* pass levels in [expected_result.md](expected_result.md)
- **Done when**: the team reviews the protocol, and `compute_metrics.py` gives a full table from one test bag

## M10 Evaluate and compare configurations
- **Branch / folder**: `testing-evaluation` → `testing/evaluation/`
- **Phase**: 5
- **Depends on**: M9, M8, T10, S5
- **Output**: `testing/evaluation/RESULTS.md` with tables and plots
- **Tasks**
  - [ ] Run the full protocol with the demo configuration
  - [ ] Final approach: pretrained vs fine-tuned LightNav-0 (from O10's robot trials)
  - [ ] Combine with the M7 tables (latency, Hz, RAM, size per configuration)
  - [ ] Compare results with the pass levels in [expected_result.md](expected_result.md)
- **Done when**: `RESULTS.md` reports every metric with pass/fail against the targets

---

# Shared
Everyone works on these. The owner keeps the issue moving.

## S1 Large files and data storage
- **Branch / folder**: `dev` (root `.gitignore`)
- **Owner**: Tofa
- **Phase**: 1
- **Tasks**
  - [ ] Add to `.gitignore`: `*.mcap`, `*.db3`, `*.pt`, `*.pth`, `*.safetensors`, `*.onnx`, `*.engine`, `datasets/`, `checkpoints/`, `recordings/`
  - [ ] Create one shared storage folder with `bags/`, `datasets/`, `checkpoints/`, `maps/`, `audio/`; write its location in [project.md](project.md)
- **Done when**: committing a `.pt` or `.mcap` file is ignored, and all three can read and write the shared folder

## S2 Agree interfaces and fixed values
- **Branch / folder**: `docs` → `docs/`
- **Owner**: Tofa (topics, Nav2, recording), Oscar (perception and LightNav-0), Mahmud (logs, LightNav-0 placement)
- **Phase**: 1–2
- **Depends on**: T2, M4
- **Tasks**
  - [ ] Confirm or change every row of the [interface table](project.md#interfaces-draft) and the [fixed values](#fixed-values)
  - [ ] Record the M4 placement decision
- **Done when**: all three agree and "draft" is removed from the interface table

## S3 Data collection sessions
- **Owner**: Tofa
- **Phase**: 3
- **Depends on**: T11
- **Tasks**
  - [ ] Book robot and room time; roles per session: driver, recorder (runs `record_demo.py`), checker (runs `check_bag.py`)
  - [ ] Collect in the same sessions: the approach demos (T12), the 200 detection images (O3), the 60 speech commands (O10)
- **Done when**: T12 is closed and both test sets are on shared storage

## S4 System integration on the robot
- **Owner**: Tofa
- **Phase**: 5
- **Depends on**: T10, O7, M8
- **Tasks**
  - [ ] `ros2 launch mission_control limo_mission.launch.py` starts bring-up, localization, Nav2, safety, speech, detection, localization, user tracking, LightNav-0 stack and mission control
  - [ ] Run 3 full missions together and fix timing, memory and topic problems
- **Done when**: 3 full missions in a row succeed from that one launch command

## S5 Robot testing sessions
- **Owner**: Mahmud
- **Phase**: 5
- **Depends on**: S4, M9
- **Tasks**
  - [ ] Schedule the protocol runs; roles: user, safety (e-stop), logger (`run_sheet.csv`)
- **Done when**: every run in [PROTOCOL.md](../testing/evaluation/PROTOCOL.md) is done and logged

## S6 Individual documentation
- **Owner**: each person
- **Phase**: all
- **Tasks**
  - [ ] Tofa: `research/ros2_navigation/`, `testing/limo_navigation/`, READMEs of Tofa's `code/` packages
  - [ ] Oscar: `research/vla_navigation/`, `testing/perception/`, `testing/nav_model/`, READMEs of Oscar's `code/` packages
  - [ ] Mahmud: `research/edge_ai/`, `testing/evaluation/`, READMEs of Mahmud's `code/` folders
- **Done when**: every package README says what it does, how to launch it and its parameters, and each person's research and results are written up

## S7 Final demonstration
- **Branch / folder**: `management` → `management/`
- **Owner**: all
- **Phase**: 6
- **Depends on**: M10
- **Output**: `management/demo_script.md`, backup video on shared storage
- **Tasks**
  - [ ] Script per [expected_result.md](expected_result.md#demo-scenario): object placements, commands, who is the user, fallback (backup video)
  - [ ] Rehearse 3 times on the robot
- **Done when**: 2 of the 3 rehearsals run without help, and the backup video exists

## S8 Final presentation
- **Branch / folder**: `management` → `management/`
- **Owner**: all (equal parts)
- **Phase**: 6
- **Depends on**: M10, O10, T13
- **Output**: slides in `management/`
- **Tasks**
  - [ ] Slides: problem, mission, system, models, data, fine-tuning, edge optimization, results vs targets, demo
  - [ ] Each person presents their own part
- **Done when**: slides are finished and rehearsed once in full
