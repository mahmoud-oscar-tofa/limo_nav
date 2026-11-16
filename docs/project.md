# LIMO-NAV
Prompt-directed target search and human guiding on an AgileX LIMO Pro (Jetson Orin Nano, ROS 2).

The user says an instruction such as *"Find a water bottle"*. The robot remembers where it started, drives around the mapped room looking for the object with its camera, works out where the object is on the map, drives back to the user, tells them it found it and then leads them to the object at walking speed. If the user falls behind, the robot stops and waits for them.

What the finished system should do, step by step and with pass criteria, is in [expected_result.md](expected_result.md). All issues are in [issues.md](issues.md).

# Scope
**Core**
- Spoken English command → target object
- Map of the test area made beforehand with slam_toolbox; Nav2 navigation on that map
- Search by driving to pre-set search points on the map and spinning with YOLO26 running
- Object position on the map from the YOLO26 box + depth camera
- Return to the saved start pose, alert the user, guide them to the object
- Keep-up: stop and wait when the user falls behind
- Final approach to the object with LightNav-0, fine-tuned on our own 30–60 demonstrations
- Moonshine and YOLO26 optimized on the Jetson Orin Nano; LightNav-0 on the Jetson if it fits (M4), otherwise on a GPU host
- LiDAR safety layer that can always stop the robot
- Evaluation: mission success per phase, safety interventions, latency/Hz/memory

**Optional**
- Frontier exploration instead of pre-set search points

# Models and tools
Only these are used.

| Job | Model / tool | How we use it |
| --- | ------------ | ------------- |
| Voice to text | [Moonshine Streaming Tiny](https://huggingface.co/moonshine-ai/moonshine-streaming-tiny) (`moonshine-ai/moonshine-streaming-tiny`) | 34M parameters, English, 16 kHz mono input. Loaded with `transformers` (`MoonshineStreamingForConditionalGeneration`), FP16 on the Jetson GPU |
| Object detection | [YOLO26](https://huggingface.co/Ultralytics/YOLO26) (`yolo26s.pt`, fallback `yolo26n.pt`) | Ultralytics, COCO classes (incl. `bottle`, `cup`, `chair`, `backpack`, `laptop`, `person`). Exported to TensorRT on the Jetson. AGPL-3.0 |
| Vision-language-action | [LightNav-0](https://huggingface.co/LightOriginsHQ/LightNav-0) + [code](https://github.com/lightrobo/LightNav-0) | 4B (Qwen3-VL). Input: RGB history at 4 fps + instruction. Output: 10 robot-local waypoints `[forward_m, lateral_m, yaw_rad]` and a stop flag. Served with `lightnav-serve --task vln`; the robot runs the repo's `robot_deploy` packages `vln_client` and `vln_mpc` plus our LIMO adapter |
| SLAM | [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) | Mapping mode once to build the map; localization mode during missions |
| Navigation | Nav2 | `navigate_to_pose` and `spin` actions, Regulated Pure Pursuit controller, collision monitor |

**LightNav-0 memory:** the repo states about 10 GB of bf16 weights and roughly 15 GB in use with vLLM; the Orin Nano has 8 GB shared by CPU and GPU. Its only built-in quantization is `fp8_llm_only`. M4 tests whether a quantized LightNav-0 fits on the Orin Nano. If not, LightNav-0 is served from a GPU host (≥ 24 GB GPU) on the same Wi-Fi and the robot connects to it with `vln_client`, the setup the repo's `robot_deploy` is designed for.

**LightNav-0 fine-tuning:** the repo ships inference and serving code only, no training code. O8 writes a LoRA fine-tuning script on top of `transformers` + `peft`.

**YOLO26 classes:** only COCO classes are detected, so demo objects are COCO classes and the spoken target word maps to one of them (O2).

**LightNav-0 instructions** follow the repo's prompt guide: `Go to the <object> in front and stop.`

# Team
| Who | Role | Owns |
| --- | ---- | ---- |
| Tofa | Mapping, ROS 2 & robot navigation | Sensors, SLAM map, Nav2, safety, teleop, search, LIMO adapter for LightNav-0, mission state machine (return, alert, guide, keep-up), demo recording |
| Oscar | Vision-language model & perception | Moonshine speech-to-target, YOLO26 detection, object localization, user tracking, LightNav-0 robot stack, dataset, fine-tuning |
| Mahmud | Edge AI optimization & evaluation | Jetson setup, benchmarks, LightNav-0 placement and serving, TensorRT/FP16/INT8, mission evaluation |

Everyone: data collection, integration, robot testing, own documentation, final demo and presentation.

# Mission
```
 IDLE ──speech──► COMMAND ──► SEARCH ──target confirmed──► LOCALIZE ──► RETURN ──► ALERT ──► GUIDE ──► APPROACH ──► ARRIVED
                  Moonshine,   Nav2 to search points,      YOLO26 box   Nav2 to    WAV      Nav2 at     LightNav-0
                  target word, Nav2 spin with YOLO26       + depth →    start      sound    guiding     final 1.5 m
                  save start                               map point    pose                speed,
                  pose                                                                      stop & wait
                                                                                            for user
 Any state ──► FAILED (unknown target / not found / blocked) ──► return to start pose and play "failed" sound
```

# System
```
 microphone ─► speech_command ─/mission/instruction, /mission/target_class─────────────────┐
               (Oscar, Moonshine)                                                           ▼
 RGB-D camera ─┬─► object_detection ─/detections─► object_localization ─/mission/target_pose─► mission_control ─► Nav2 actions
               │   (Oscar, YOLO26)                 (Oscar)                                    (Tofa)              │
               │                                                                              ▲   │                │
 LiDAR ──────┬─┼─► user_tracking ─/user/distance──────────────────────────────────────────────┘   │ vln/instruction│
             │ │   (Oscar)                                                                        │ mpc/enable     │
             │ └─► vln_client ◄──WebSocket──► lightnav-serve (LightNav-0; Jetson or GPU host, Mahmud)               │
             │     (Oscar)    ─vln/response─► vln_mpc ─mpc/cmd_vel─► limo_vln_adapter ─/nav/vla_cmd_vel─┐          │
             │                                (Oscar)                (Tofa)                           ▼          ▼
 gamepad ────┼─► teleop_twist_joy ─/nav/teleop_cmd_vel──────────────────────────────────────────► twist_mux ◄─/nav/nav2_cmd_vel
             │   (Tofa)                                                                          (Tofa, limo_safety)
             └─► slam_toolbox (localization), Nav2 costmaps, collision_monitor ◄─/cmd_vel_mux────────────┘
                                                               │
                                                               └─/cmd_vel─► LIMO base
 intervention_logger (Tofa) ─/safety/intervention─┐
 mission_control ─/mission/state──────────────────┴─► evaluation logs (Mahmud)
```

# Interfaces (draft)
Agreed and finalized in issue **S2**; real sensor topic names are confirmed in **T2**.

| Topic / action | Type | From | To |
| -------------- | ---- | ---- | -- |
| `/camera/color/image_raw` | `sensor_msgs/Image` | camera driver | object_detection, vln_client, recording |
| `/camera/depth/image_raw` (aligned to color) + `/camera/color/camera_info` | `sensor_msgs/Image`, `sensor_msgs/CameraInfo` | camera driver | object_localization, user_tracking |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR driver | slam_toolbox, Nav2, collision_monitor, user_tracking |
| `/odom` | `nav_msgs/Odometry` | LIMO base | Nav2, vln_mpc, recording |
| `/tf` `map → odom → base_link` | TF | slam_toolbox, LIMO base | everyone |
| `/mission/instruction` | `std_msgs/String` (raw transcript) | speech_command | mission_control |
| `/mission/target_class` | `std_msgs/String` (COCO class name) | speech_command | object_detection, mission_control |
| `/detections` | `vision_msgs/Detection2DArray` | object_detection | object_localization, user_tracking |
| `/mission/target_pose` | `geometry_msgs/PoseStamped` (map) | object_localization | mission_control |
| `/user/distance` | `std_msgs/Float32` (m, NaN = not seen) | user_tracking | mission_control |
| `navigate_to_pose`, `spin` | Nav2 actions | mission_control | Nav2 |
| `vln/instruction` | `std_msgs/String` (empty = stop) | mission_control | vln_client |
| `vln/server_url` | `std_msgs/String` | launch / mission_control | vln_client |
| `vln/response`, `vln/status` | `std_msgs/String` (JSON / `IDLE`·`RUNNING`·`ERROR`) | vln_client | vln_mpc, mission_control |
| `vln/mode` | `std_msgs/String` (`objnav`) | launch | vln_mpc |
| `mpc/enable` | `std_msgs/Bool` | mission_control | vln_mpc |
| `mpc/cmd_vel` | `geometry_msgs/TwistStamped` | vln_mpc | limo_vln_adapter |
| `/nav/vla_cmd_vel`, `/nav/nav2_cmd_vel`, `/nav/teleop_cmd_vel` | `geometry_msgs/Twist` | limo_vln_adapter, Nav2, teleop | twist_mux |
| `/cmd_vel_mux` | `geometry_msgs/Twist` | twist_mux | collision_monitor, intervention_logger |
| `/cmd_vel` | `geometry_msgs/Twist` | collision_monitor | LIMO base, intervention_logger |
| `/safety/intervention` | `std_msgs/String` (JSON: stamp, source, reason, v_in, v_out) | intervention_logger | evaluation |
| `/mission/state` | `std_msgs/String` (state name) | mission_control | evaluation |

**Demonstration format** (LightNav-0 fine-tuning): one rosbag (`mcap`) per approach with `/camera/color/image_raw/compressed`, `/odom`, `/tf`, `/tf_static`, `/cmd_vel`, `/detections` and `vln/instruction`, plus a row in `material/demonstrations/index.csv`: `traj_id, instruction, target_class, start_x, start_y, start_yaw, success, bag_path`. Bags, datasets, audio and model weights are **not** stored in git (S1).

# Repository map
Folders follow branch names (see [branching.md](branching.md)); each branch has its own worktree in `.worktrees/` (see [worktrees.md](worktrees.md)). ROS 2 packages under `code/` use the folder name as the package name.

| Folder | Branch | Owner |
| ------ | ------ | ----- |
| `research/ros2_navigation/` | `research-ros2_navigation` | Tofa |
| `code/limo_bringup/` | `code-limo_bringup` | Tofa |
| `code/limo_mapping/` | `code-limo_mapping` | Tofa |
| `code/limo_nav2/` | `code-limo_nav2` | Tofa |
| `code/limo_safety/` | `code-limo_safety` | Tofa |
| `code/limo_teleop/` | `code-limo_teleop` | Tofa |
| `code/target_search/` | `code-target_search` | Tofa |
| `code/limo_vln_adapter/` | `code-limo_vln_adapter` | Tofa |
| `code/mission_control/` | `code-mission_control` | Tofa |
| `code/demo_recording/` | `code-demo_recording` | Tofa |
| `code/limo_exploration/` (optional) | `code-limo_exploration` | Tofa |
| `material/demonstrations/` | `material-demonstrations` | Tofa (all collect) |
| `testing/limo_navigation/` | `testing-limo_navigation` | Tofa |
| `research/vla_navigation/` | `research-vla_navigation` | Oscar |
| `code/speech_command/` | `code-speech_command` | Oscar |
| `code/object_detection/` | `code-object_detection` | Oscar |
| `code/object_localization/` | `code-object_localization` | Oscar |
| `code/user_tracking/` | `code-user_tracking` | Oscar |
| `code/lightnav_robot/` | `code-lightnav_robot` | Oscar |
| `code/nav_dataset/` | `code-nav_dataset` | Oscar |
| `code/nav_model/` | `code-nav_model` | Oscar |
| `testing/perception/` | `testing-perception` | Oscar |
| `testing/nav_model/` | `testing-nav_model` | Oscar |
| `research/edge_ai/` | `research-edge_ai` | Mahmud |
| `code/edge_deploy/` | `code-edge_deploy` | Mahmud |
| `code/edge_optimization/` | `code-edge_optimization` | Mahmud |
| `code/edge_benchmark/` | `code-edge_benchmark` | Mahmud |
| `testing/evaluation/` | `testing-evaluation` | Mahmud |
| `docs/` | `docs` | all |
| `management/` | `management` | all |

# Phases
Issues in [issues.md](issues.md) are tagged with their phase.

1. **Research & setup**: research, robot bring-up, Jetson environment, LightNav-0 placement, interfaces agreed
2. **Building blocks**: map + Nav2 + safety + teleop; speech → target; YOLO26 detection; LightNav-0 baseline on the robot; speech and detection on the Jetson
3. **Data**: approach demonstrations recorded; LightNav-0 dataset built and split by trajectory; speech and detection test sets
4. **Fine-tune & optimize**: LightNav-0 fine-tuned; TensorRT/FP16/INT8; object localization; user tracking; search
5. **Mission integration & evaluation**: full mission state machine on the robot; all configurations evaluated
6. **Demo**: final demonstration, presentation, documentation

# Deliverables
| Who | Deliverables |
| --- | ------------ |
| Tofa | SLAM map, Nav2 setup, safety layer, search / return / guide / keep-up mission, LIMO adapter, recorded demonstrations, navigation tests |
| Oscar | Speech-to-target node, YOLO26 detection, object localization, user tracking, LightNav-0 robot stack, preprocessing pipeline, fine-tuned LightNav-0, validation results |
| Mahmud | Jetson deployment of Moonshine and YOLO26, LightNav-0 serving, optimization comparisons, benchmarking scripts, mission evaluation results |
| All | Final demonstration, presentation, individual research/implementation/results docs |
