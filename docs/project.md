# LIMO-NAV
Prompt-directed target search and human guiding on an AgileX LIMO Pro (Jetson Orin Nano, ROS 2).

The user says an instruction such as *"Find a water bottle"*. The robot remembers where it started, drives around the mapped room looking for the object with its camera, works out where the object is on the map, drives back to the user, tells them it found it and then leads them to the object at walking speed. If the user falls behind, the robot stops and waits for them.

What the finished system should do, step by step and with pass criteria, is in [expected_result.md](expected_result.md). All issues are in [issues.md](issues.md).

# Scope
**Core**
- Spoken command → target object (English)
- Map of the test area made beforehand with SLAM; Nav2 navigation on that map
- Search by driving to pre-set search points on the map and scanning with the camera
- Object detection, then the object's position on the map from the depth camera
- Return to the saved start position, alert the user, guide them to the object
- Keep-up: stop and wait when the user falls behind
- Short-range language-guided final approach with a vision-language-action model, fine-tuned on our own 30–60 demonstrations
- All models running on the Jetson Orin Nano (FP16 / quantized)
- LiDAR safety layer that can always stop the robot
- Evaluation: mission success per phase, safety interventions, latency/Hz/memory

**Optional**
- Frontier exploration instead of pre-set search points
- Mapping live during the mission instead of beforehand

# Models
Only these models are used.

| Job | Model | Notes |
| --- | ----- | ----- |
| Voice to text | [Moonshine Streaming Tiny](https://huggingface.co/moonshine-ai/moonshine-streaming-tiny) | 34M parameters, streaming speech recognition for edge devices, English only |
| Vision-language-action | [LightNav-0](https://huggingface.co/LightOriginsHQ/LightNav-0) | 4B (Qwen3-VL), bf16. Input: 4 fps RGB history + text instruction. Output: 10 robot-local waypoints `[forward_m, lateral_m, yaw_rad]`. Does object navigation and person tracking. About 8 GB of weights in bf16, so it **must** be quantized to fit next to everything else on the Orin Nano (max 8 GB shared CPU/GPU memory); see M4 |
| Object detection | [YOLO26](https://huggingface.co/Ultralytics/YOLO26) | Sizes n/s/m/l/x; detection, segmentation, pose, tracking. Trained on COCO (80 classes, incl. `bottle`, `cup`, `chair`, `person`). AGPL-3.0 licence |
| SLAM | [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) | 2D LiDAR SLAM: builds and saves the map, then localizes on it |
| Navigation | Nav2 | Planning, control, recoveries, collision monitor |

YOLO26 only knows COCO classes, so a target word from the user must map to a COCO class. Demo objects are chosen from those classes, or YOLO26 is fine-tuned on our own objects (O3).

# Team
| Who | Role | Owns |
| --- | ---- | ---- |
| Tofa | Mapping, ROS 2 & robot navigation | Sensors, SLAM map, Nav2, safety, teleop, search, return, guiding and keep-up, mission state machine, demo recording |
| Oscar | Vision-language model & perception | Speech-to-target, YOLO26 detection, object position on the map, user tracking, LightNav-0 dataset, fine-tuning and inference node |
| Mahmud | Edge AI optimization & evaluation | Jetson setup, memory budget, deploying and optimizing all three models, benchmarks, mission evaluation |

Everyone: data collection, integration, robot testing, own documentation, final demo and presentation. Each person carries about a third of the work.

# Mission
```
 IDLE ──speech──► COMMAND ──► SEARCH ──target seen──► LOCALIZE ──► RETURN ──► ALERT ──► GUIDE ──► ARRIVED
                  (transcribe,  (Nav2 to search      (YOLO26 box +  (Nav2 to   (sound/  (Nav2 at walking
                   extract       points, rotate,      depth → map    start      voice)   speed + LightNav-0
                   target, save  YOLO26 scanning)     position)      pose)               final approach;
                   start pose)                                                           stop & wait if user
                                                                                         falls behind)
 Any state ──► FAILED (target not found / unknown target / blocked) ──► return to user and report
```

# System
```
 microphone ──► speech_command ──/mission/instruction, /mission/target_class──┐
                (Oscar)                                                        ▼
 RGB + depth ─┬─► object_detection ──/detections──► object_localization ──► mission_control ──Nav2 actions──► Nav2 ──┐
 camera       │   (Oscar, YOLO26)                    (Oscar)  /mission/      (Tofa)                                   │
              │                    ──/user/state───────────────target_pose──►   │                                    │
              │                                                                 │ enable + instruction               │
              └─► nav_inference ──/nav/vla_waypoints──► vla_control ──/nav/vla_cmd_vel──────────────┐                │
                  (Oscar, LightNav-0)                    (Tofa)                                     ▼                ▼
 gamepad ──► limo_teleop ──/nav/teleop_cmd_vel──────────────────────────────────────────────► limo_safety ◄── /nav/nav2_cmd_vel
             (Tofa)                                                                         (Tofa: mux + collision
 LiDAR ──/scan──► slam_toolbox (map, localization), Nav2, limo_safety                         monitor) ──/cmd_vel──► LIMO base
                                                                                                │
                                                       /safety/intervention, /mission/state ───► evaluation (Mahmud)
```

- **speech_command** listens, transcribes with Moonshine, extracts the target and maps it to a YOLO26 class
- **object_detection** runs YOLO26 on the camera; reports the target and the user (`person`)
- **object_localization** turns a target box + depth into a position on the map
- **mission_control** runs the mission states, saves the start pose, sends Nav2 goals, switches LightNav-0 on for the final approach, checks the user while guiding
- **nav_inference** runs LightNav-0: camera history + instruction → 10 waypoints
- **vla_control** follows LightNav-0 waypoints with velocity limits
- **limo_safety** picks the command source (teleop > LightNav-0 > Nav2), runs the LiDAR collision monitor, is the only node publishing `/cmd_vel`, and logs every intervention
- **evaluation** reads `/mission/state` and `/safety/intervention` to score each run

# Interfaces (draft)
Agreed and finalized in issue **S2**; real sensor topic names are confirmed in **T2**.

| Topic / action | Type | From | To |
| -------------- | ---- | ---- | -- |
| camera color, e.g. `/camera/color/image_raw` | `sensor_msgs/Image` | camera driver | object_detection, nav_inference, recording |
| camera depth, e.g. `/camera/depth/image_raw` + `camera_info` | `sensor_msgs/Image`, `sensor_msgs/CameraInfo` | camera driver | object_localization |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR driver | slam_toolbox, Nav2, limo_safety |
| `/map`, `/tf` (`map → odom → base_link`) | `nav_msgs/OccupancyGrid`, TF | slam_toolbox | Nav2, mission_control, object_localization |
| `/mission/instruction` | `std_msgs/String` | speech_command | mission_control, nav_inference |
| `/mission/target_class` | `std_msgs/String` | speech_command | object_detection, mission_control |
| `/detections` | `vision_msgs/Detection2DArray` | object_detection | object_localization |
| `/user/state` | custom (seen, distance, bearing) | object_detection / user tracker | mission_control |
| `/mission/target_pose` | `geometry_msgs/PoseStamped` (map frame) | object_localization | mission_control |
| `navigate_to_pose` | Nav2 action | mission_control | Nav2 |
| `/nav/vla_enable` | `std_msgs/Bool` | mission_control | nav_inference |
| `/nav/vla_waypoints` | `nav_msgs/Path` (base frame) | nav_inference | vla_control |
| `/nav/nav2_cmd_vel`, `/nav/vla_cmd_vel`, `/nav/teleop_cmd_vel` | `geometry_msgs/Twist` | Nav2, vla_control, limo_teleop | limo_safety |
| `/cmd_vel` | `geometry_msgs/Twist` | limo_safety | LIMO base |
| `/safety/intervention` | `std_msgs/String` (or custom) | limo_safety | evaluation |
| `/mission/state` | `std_msgs/String` | mission_control | evaluation |

**Demonstration format** (for LightNav-0 fine-tuning): one rosbag per short approach trajectory with the color image, `/odom`, `/tf`, `/cmd_vel` and the instruction, plus metadata: trajectory id, instruction, target object, start pose, success. Bags, datasets, maps of private rooms and model weights are **not** stored in git (see S1).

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
| `code/vla_control/` | `code-vla_control` | Tofa |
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
| `code/nav_model/` | `code-nav_model` | Oscar |
| `code/nav_dataset/` | `code-nav_dataset` | Oscar |
| `code/nav_inference/` | `code-nav_inference` | Oscar |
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

1. **Research & setup**: research, robot bring-up, Jetson environment, memory budget, interfaces agreed
2. **Building blocks**: map + Nav2 + safety + teleop; speech → target; YOLO26 detection; LightNav-0 baseline; speech and detection running on the Jetson
3. **Data**: approach demonstrations recorded; LightNav-0 dataset built and split by trajectory; detection test images
4. **Fine-tune & optimize**: LightNav-0 fine-tuned and quantized; object position on the map; user tracking
5. **Mission integration & evaluation**: full mission state machine on the robot; all configurations evaluated
6. **Demo**: final demonstration, presentation, documentation

# Deliverables
| Who | Deliverables |
| --- | ------------ |
| Tofa | SLAM map, Nav2 setup, safety controller, search / return / guide / keep-up mission, recorded demonstrations, navigation tests |
| Oscar | Speech-to-target node, YOLO26 detection, object localization, user tracking, LightNav-0 baseline, preprocessing pipeline, fine-tuned LightNav-0, validation results |
| Mahmud | Jetson deployment of Moonshine, YOLO26 and LightNav-0, optimization comparisons, benchmarking scripts, mission evaluation results |
| All | Final demonstration, presentation, individual research/implementation/results docs |
