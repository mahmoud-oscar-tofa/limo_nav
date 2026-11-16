# Issues
Every issue needed to finish LIMO-NAV, grouped by person. The goal is the behaviour in [expected_result.md](expected_result.md); the system design is in [project.md](project.md).

Create each issue on GitHub following [scrum.md](scrum.md), then make its branch and worktree following [worktrees.md](worktrees.md).

Each issue lists:
- **Branch / folder**: where the work goes (folder = branch with `-` → `/`)
- **Phase**: see [project.md](project.md#phases)
- **Depends on**: issues that must be done first
- **Done when**: how to tell it is finished

IDs: **T** = Tofa, **O** = Oscar, **M** = Mahmud, **S** = shared.

# Order at a glance
| Phase | Tofa | Oscar | Mahmud | Shared |
| ----- | ---- | ----- | ------ | ------ |
| 1 Research & setup | T1, T2 | O1 | M1, M2, M4 | S1, S2 |
| 2 Building blocks | T3, T4, T5, T6, T13 | O2, O3, O6 | M3, M5, M6 | S2 |
| 3 Data | T11, T12 | O7, O9 (perception tests start) | M9 (start) | S3 |
| 4 Fine-tune & optimize | T7, T8 | O4, O5, O8, O10 | M7, M8, M9 | |
| 5 Mission integration & evaluation | T9, T10, T13 | O9, O10 | M10 | S4, S5 |
| 6 Demo | T14 (optional) | | | S6, S7, S8 |

# Coverage
Each step of the mission and each part of the task distribution has issues:

| Requirement | Issues |
| ----------- | ------ |
| Listen, transcribe, extract target | O2 (Moonshine), M5 (on Jetson) |
| Save start 2D position on the map | T3 (map), T4 (localization), T9 (save pose) |
| Search: pre-mapped search points (frontier optional) | T7, T14 |
| Scan the room with object detection | O3 (YOLO26), T7 (rotate-scan), M5 |
| Object 3D position on the map | O4 |
| Return to start with LiDAR + Nav2 | T4, T9, T10 |
| Alert the user | T10 |
| Guide at human-following speed | T10, T4 (speed profile) |
| Final language-guided approach (VLA) | O6–O8, O10 (LightNav-0), T8, M6–M8 |
| Keep up: stop and wait for the user | O5 (user tracking), T10 |
| LiDAR safety | T5 |
| Teleop + 30–60 demonstrations | T6, T11, T12, S3 |
| Fine-tuning with collected demos, split by trajectory | O7, O8 |
| Jetson deployment, FP16, quantization, Hz/latency/memory/size | M2–M8 |
| Evaluation: target selection, success, interventions, configurations | O9, M9, M10, T13 |
| Integration, testing, documentation, demo, presentation | S1–S8 |

---

# Tofa: Mapping, ROS 2 & Robot Navigation
Deliverables: SLAM map, Nav2 setup, safety controller, search / return / guide / keep-up mission, recorded demonstrations, navigation tests.

## T1 Research: ROS 2, LiDAR, SLAM, Nav2 and motion control
- **Branch / folder**: `research-ros2_navigation` → `research/ros2_navigation/`
- **Phase**: 1
- [ ] ROS 2 basics used here: nodes, topics, actions, launch, parameters, TF, rosbag, RViz2
- [ ] 2D LiDAR data and obstacle detection on the LIMO
- [ ] slam_toolbox: mapping mode vs localization mode
- [ ] Nav2: planners, controllers, costmaps, behaviour trees, collision monitor, speed limits
- [ ] Search strategies: fixed search points vs frontier exploration
- [ ] Human-guiding robots: guiding speed, keeping distance to the follower
- **Done when**: notes with sources are in `research/ros2_navigation/` and citations are in `CITATIONS.bib`

## T2 Robot bring-up: sensors and RViz2
- **Branch / folder**: `code-limo_bringup` → `code/limo_bringup/`
- **Phase**: 1
- **Depends on**: T1
- [ ] Confirm ROS 2 version and driver packages on the LIMO Pro
- [ ] One launch file for base, LiDAR, RGB-D camera (color + depth + camera_info) and microphone access
- [ ] List real topic names, types and rates; update the interface table in [project.md](project.md#interfaces-draft)
- [ ] TF tree: `base_link`, LiDAR and camera frames correct (needed for O4)
- [ ] RViz2 config showing scan, camera, depth, odometry and TF
- **Done when**: one command starts all sensors and the saved RViz2 config shows live data from each

## T3 Map the test area with slam_toolbox
- **Branch / folder**: `code-limo_mapping` → `code/limo_mapping/`
- **Phase**: 2
- **Depends on**: T2, T6
- [ ] slam_toolbox config for the LIMO LiDAR
- [ ] Drive the test area under teleop and save the map
- [ ] Localization-mode launch on the saved map
- **Done when**: a clean map of the test area is saved and the robot localizes on it after a restart

## T4 Nav2 setup
- **Branch / folder**: `code-limo_nav2` → `code/limo_nav2/`
- **Phase**: 2
- **Depends on**: T3
- [ ] Nav2 params for the LIMO footprint and motion model
- [ ] Planner, controller and costmaps tuned for indoor rooms
- [ ] Two speed profiles: normal (search/return) and guiding (walking pace)
- [ ] Nav2 output goes to `/nav/nav2_cmd_vel` (through the safety layer, T5)
- [ ] Recoveries for blocked paths
- **Done when**: `navigate_to_pose` goals on the map are reached reliably in both speed profiles

## T5 LiDAR safety layer
- **Branch / folder**: `code-limo_safety` → `code/limo_safety/`
- **Phase**: 2
- **Depends on**: T2
- [ ] Command mux: teleop > LightNav-0 > Nav2; only this node publishes `/cmd_vel`
- [ ] Nav2 collision monitor (or own node): slow zone and stop zone from `/scan`
- [ ] Emergency stop (button or topic)
- [ ] Publish every intervention on `/safety/intervention` (time, reason, distance, active source)
- **Done when**: driving at an obstacle from any source slows then stops the robot at the set distances, and each stop is logged

## T6 Teleoperation
- **Branch / folder**: `code-limo_teleop` → `code/limo_teleop/`
- **Phase**: 2
- **Depends on**: T2
- [ ] Gamepad or keyboard teleop publishing `/nav/teleop_cmd_vel`
- [ ] Deadman button: no command unless held
- [ ] Human takeover during autonomy counts as an intervention (with T5)
- **Done when**: the robot can be driven smoothly by hand through the safety layer, and releasing the deadman stops it

## T7 Target search behaviour
- **Branch / folder**: `code-target_search` → `code/target_search/`
- **Phase**: 4
- **Depends on**: T4, O3
- [ ] Define search points on the map (file per map)
- [ ] Visit points in order with Nav2; at each point rotate slowly to scan with YOLO26
- [ ] Stop as soon as the target is confirmed (several frames above a confidence threshold)
- [ ] Report "not found" after the last point
- **Done when**: the robot finds a placed target in the test room and stops searching, or reports "not found" when it is absent

## T8 LightNav-0 waypoint follower
- **Branch / folder**: `code-vla_control` → `code/vla_control/`
- **Phase**: 4
- **Depends on**: T5, O10
- [ ] Follow `/nav/vla_waypoints` (robot-local `[forward, lateral, yaw]` chunk) and publish `/nav/vla_cmd_vel`
- [ ] Speed and acceleration limits, smoothing
- [ ] Timeout: stop if no new waypoints arrive in time
- [ ] Stop condition when the object is reached (with O4 distance or LightNav-0 output)
- **Done when**: with LightNav-0 running, the robot does a smooth final approach and stops in front of the object

## T9 Mission state machine
- **Branch / folder**: `code-mission_control` → `code/mission_control/`
- **Phase**: 5
- **Depends on**: T4, T7, O2, O4
- [ ] States: IDLE → COMMAND → SEARCH → LOCALIZE → RETURN → ALERT → GUIDE → ARRIVED, plus FAILED
- [ ] On a command: save the start pose from localization (map frame)
- [ ] Start search (T7), take the target pose from O4, return with Nav2
- [ ] Failure handling from [expected_result.md](expected_result.md#failure-behaviour)
- [ ] Publish `/mission/state` for evaluation
- **Done when**: a spoken command runs the full mission up to returning to the start pose, and every failure case ends in its expected behaviour

## T10 Return, alert, guide and keep-up
- **Branch / folder**: `code-mission_control` → `code/mission_control/`
- **Phase**: 5
- **Depends on**: T9, T8, O5
- [ ] Alert when back at the user (sound or voice through the robot's speaker)
- [ ] Guide: Nav2 to the stored object pose with the guiding speed profile, then switch to LightNav-0 (T8) for the final approach
- [ ] Keep-up: read `/user/state`; stop and wait when the user is beyond the keep-up distance; resume when they are back; alert again after a time limit
- [ ] Arrival signal at the object
- **Done when**: the robot leads a person to the object at walking pace, stops and waits when they fall behind, and resumes when they catch up

## T11 Demonstration recording pipeline
- **Branch / folder**: `code-demo_recording` → `code/demo_recording/`
- **Phase**: 3
- **Depends on**: T2, T6, S2
- [ ] Agree the recorded topics and metadata with Oscar (S2, O7)
- [ ] Launch file or script that starts a recording with an instruction and trajectory id, and stops it
- [ ] Metadata per trajectory: id, instruction, target object, start pose, success
- [ ] Check after each recording: all topics present, rates fine, no gaps
- **Done when**: one demo can be recorded and Oscar's pipeline (O7) can read it

## T12 Collect 30–60 approach demonstrations
- **Branch / folder**: `material-demonstrations` → `material/demonstrations/` (index and metadata only; bags are stored outside git, see S1)
- **Phase**: 3
- **Depends on**: T11, S3
- [ ] Collection plan: target objects, instructions, start distances and angles, lighting
- [ ] Teleop short approaches to objects; record at least 30 (aim for 60)
- [ ] Keep some objects and start positions for testing only
- [ ] Index of all trajectories and where their bags are stored
- **Done when**: at least 30 checked demos are stored and listed in the index

## T13 Navigation tests
- **Branch / folder**: `testing-limo_navigation` → `testing/limo_navigation/`
- **Phase**: 2 (safety, Nav2) and 5 (mission)
- **Depends on**: T4, T5; T10 for mission tests
- [ ] Safety: stop distance at different speeds and angles, moving obstacle
- [ ] Nav2: goal accuracy, return-to-start accuracy, both speed profiles
- [ ] Guiding and keep-up: stop time when the user falls behind, resume
- [ ] Results table and short write-up
- **Done when**: test procedure and results are in `testing/limo_navigation/`

## T14 (Optional) Frontier exploration
- **Branch / folder**: `code-limo_exploration` → `code/limo_exploration/`
- **Phase**: 6, only if time is left
- [ ] Frontier exploration as an alternative to fixed search points
- **Done when**: the robot searches an unmapped part of the room and finds the target

---

# Oscar: Vision-Language Model & Perception
Deliverables: speech-to-target node, YOLO26 detection, object localization, user tracking, LightNav-0 baseline, preprocessing pipeline, fine-tuned LightNav-0, validation results.

## O1 Research: LightNav-0, YOLO26, Moonshine, object localization
- **Branch / folder**: `research-vla_navigation` → `research/vla_navigation/`
- **Phase**: 1
- [ ] LightNav-0: inputs (4 fps RGB history + instruction), outputs (10 waypoints), tasks (object navigation, tracking), fine-tuning options for a 4B model (e.g. LoRA) and GPU needs
- [ ] YOLO26: sizes, COCO classes, tracking, fine-tuning on own objects
- [ ] Moonshine Streaming Tiny: streaming use, accuracy, latency
- [ ] Object 3D position from a box + depth image; user tracking options
- [ ] Short comparison with other vision-language navigation work (e.g. LeLaN, ViNT) for the report
- **Done when**: notes are in `research/vla_navigation/` and citations are in `CITATIONS.bib`

## O2 Speech command node (Moonshine)
- **Branch / folder**: `code-speech_command` → `code/speech_command/`
- **Phase**: 2
- **Depends on**: O1, T2
- [ ] Microphone input with voice activity detection or push-to-talk
- [ ] Transcribe with Moonshine Streaming Tiny; publish `/mission/instruction`
- [ ] Extract the target word and map it (with synonyms) to a YOLO26 class; publish `/mission/target_class`
- [ ] "Unknown target" and "please repeat" replies
- **Done when**: spoken commands for every demo object give the correct target class, and unknown words are rejected

## O3 Object detection node (YOLO26)
- **Branch / folder**: `code-object_detection` → `code/object_detection/`
- **Phase**: 2
- **Depends on**: O1, T2
- [ ] Choose demo objects from the COCO classes, or fine-tune YOLO26 on our own objects if needed
- [ ] ROS 2 node: camera → `/detections` (target class and `person`)
- [ ] Confidence threshold and confirmation over several frames
- [ ] Model file as a parameter, so Mahmud can swap in optimized versions (M5, M7)
- **Done when**: the node detects every demo object in the test room at a steady rate

## O4 Object localization on the map
- **Branch / folder**: `code-object_localization` → `code/object_localization/`
- **Phase**: 4
- **Depends on**: O3, T2, T3
- [ ] Depth at the target box (median over the box) → 3D point in the camera frame
- [ ] Transform to the map frame with TF; average over several frames
- [ ] Publish `/mission/target_pose` and an RViz2 marker
- **Done when**: the stored object position is within the target error from [expected_result.md](expected_result.md#3-target-localization)

## O5 User tracking for keep-up
- **Branch / folder**: `code-user_tracking` → `code/user_tracking/`
- **Phase**: 4
- **Depends on**: O3, T2
- [ ] Choose the method with Tofa: the user walks behind the robot, so use LiDAR tracking of the person behind, YOLO26 `person` when the robot turns to check, LightNav-0 tracking, or a mix
- [ ] Publish `/user/state` (seen, distance, bearing)
- [ ] Handle losing the user (timeout → "lost")
- **Done when**: `/user/state` reports the following user's distance reliably during a guided walk

## O6 LightNav-0 baseline
- **Branch / folder**: `code-nav_model` → `code/nav_model/`
- **Phase**: 2
- **Depends on**: O1
- [ ] Environment setup and weights download script (weights not in git)
- [ ] Run offline prediction on clips with object-navigation instructions on a PC
- [ ] Record LIMO camera clips and run the pretrained model on them; note failures
- [ ] Document the waypoint output and how it maps to the LIMO; update `/nav/vla_waypoints` in [project.md](project.md#interfaces-draft)
- [ ] Give Mahmud the model and sample inputs for deployment (M6)
- **Done when**: baseline predictions on LIMO clips are written up; this is the "before fine-tuning" reference

## O7 Dataset pipeline for LightNav-0
- **Branch / folder**: `code-nav_dataset` → `code/nav_dataset/`
- **Phase**: 3
- **Depends on**: O6, T11, S2
- [ ] Read demo bags and metadata
- [ ] Resample images to 4 fps at the model's input size; build the history the model expects
- [ ] Target waypoints from odometry in LightNav-0's format (10 steps, robot-local)
- [ ] Split **by trajectory** into train / validation / test (frames from one trajectory never end up in two splits)
- [ ] Dataset stats: frames, trajectories, objects, instructions per split
- **Done when**: one command turns the recorded bags into a ready dataset with a trajectory-level split

## O8 Fine-tune LightNav-0
- **Branch / folder**: `code-nav_model` → `code/nav_model/`
- **Phase**: 4
- **Depends on**: O7, T12
- [ ] Training script with a config file (LoRA or frozen layers, learning rate, epochs, augmentation)
- [ ] Decide where training runs (GPU size needed for a 4B model) and how long it takes
- [ ] Train, save checkpoints and training curves
- [ ] Hand the best checkpoint to Mahmud (M8)
- **Done when**: a fine-tuned checkpoint exists, training can be repeated from the config, and curves are saved

## O9 Perception and model validation
- **Branch / folder**: `testing-perception` → `testing/perception/` and `testing-nav_model` → `testing/nav_model/`
- **Phase**: 3–5
- **Depends on**: O2, O3, O4, O6, O8
- [ ] Speech: transcription and target extraction accuracy over a set of spoken commands
- [ ] Detection: precision/recall for each demo object in the test room
- [ ] Localization: position error against measured object positions
- [ ] LightNav-0: waypoint error and final-approach success, pretrained vs fine-tuned, on the test split
- [ ] Results tables, plots and example predictions
- **Done when**: validation results for speech, detection, localization and LightNav-0 are written up

## O10 LightNav-0 ROS 2 inference node
- **Branch / folder**: `code-nav_inference` → `code/nav_inference/`
- **Phase**: 4–5
- **Depends on**: O6, S2
- [ ] Subscribe to the color image and `/mission/instruction`; run only while `/nav/vla_enable` is true
- [ ] Keep the 4 fps frame history; publish `/nav/vla_waypoints`
- [ ] Same preprocessing as training (shared code with O7)
- [ ] Model path and backend as parameters, so Mahmud can swap in quantized versions or a fallback server (M4, M7)
- [ ] Publish inference time per call for benchmarking (M3)
- **Done when**: with a bag playing, the node publishes waypoints at a steady rate, and switching the model needs no code change

---

# Mahmud: Edge AI Optimization & Evaluation
Deliverables: Jetson deployment of Moonshine, YOLO26 and LightNav-0, optimization comparisons, benchmarking scripts, mission evaluation results.

## M1 Research: Jetson deployment, FP16, quantization, evaluation metrics
- **Branch / folder**: `research-edge_ai` → `research/edge_ai/`
- **Phase**: 1
- [ ] Jetson Orin Nano: JetPack version, memory (shared CPU/GPU), power modes
- [ ] Deployment paths: PyTorch, ONNX Runtime, TensorRT (YOLO26 export), LLM/VLM runtimes for a 4B Qwen3-VL model
- [ ] FP16, INT8 and 4-bit quantization: how, expected speed-up, accuracy loss
- [ ] Metrics for search, navigation and human guiding in the literature (success rate, SPL, time, interventions)
- **Done when**: notes and a recommended deployment path per model are in `research/edge_ai/` and citations are in `CITATIONS.bib`

## M2 Configure the Jetson inference environment
- **Branch / folder**: `code-edge_deploy` → `code/edge_deploy/`
- **Phase**: 1
- **Depends on**: M1, T2
- [ ] Check JetPack, CUDA, cuDNN and TensorRT versions on the LIMO
- [ ] Install the runtimes so they work next to ROS 2 and Nav2
- [ ] Setup script or Dockerfile so the environment can be rebuilt
- [ ] Choose and document the power mode used for all tests
- **Done when**: the setup is scripted and a test network runs on the GPU

## M3 Benchmarking scripts
- **Branch / folder**: `code-edge_benchmark` → `code/edge_benchmark/`
- **Phase**: 2
- **Depends on**: M2
- [ ] Measure latency (mean, p95), frequency (Hz), GPU/total memory and model size on disk for each model
- [ ] Warm-up runs, fixed number of runs, same inputs every time
- [ ] Also measure rates inside ROS 2 (timing topics from O3, O10)
- [ ] Save results as CSV with model and configuration name
- **Done when**: one command benchmarks a given model file and writes a CSV row

## M4 Memory budget and LightNav-0 fit plan
- **Branch / folder**: `research-edge_ai` → `research/edge_ai/`
- **Phase**: 1–2
- **Depends on**: M1, O1
- [ ] Estimate memory for ROS 2 + Nav2 + Moonshine + YOLO26 + LightNav-0 together
- [ ] LightNav-0 in bf16 is about 8 GB of weights: pick the quantization level that fits (INT8 / 4-bit)
- [ ] Fallback if it does not fit or is too slow: run LightNav-0 on a laptop GPU with its WebSocket server, Jetson runs the rest
- **Done when**: the team agrees on a written plan for where and how each model runs

## M5 Deploy Moonshine and YOLO26 on the Jetson
- **Branch / folder**: `code-edge_deploy` → `code/edge_deploy/`
- **Phase**: 2
- **Depends on**: M2, O2, O3
- [ ] Moonshine Streaming Tiny running on the Jetson for O2
- [ ] YOLO26 (pick the size) running on the Jetson for O3; FP32 baseline
- [ ] Check outputs match PC outputs on the same inputs
- [ ] Benchmark both with M3
- **Done when**: both run on the Jetson inside their ROS 2 nodes, with baseline benchmarks recorded

## M6 Deploy pretrained LightNav-0 on the Jetson
- **Branch / folder**: `code-edge_deploy` → `code/edge_deploy/`
- **Phase**: 2
- **Depends on**: M4, O6
- [ ] Run pretrained LightNav-0 at the quantization level from M4 (or on the fallback server)
- [ ] Check waypoints against the PC baseline (O6) on the same clips
- [ ] Benchmark with M3
- **Done when**: pretrained LightNav-0 runs in the agreed setup, with outputs checked and benchmarks recorded

## M7 Optimization comparisons
- **Branch / folder**: `code-edge_optimization` → `code/edge_optimization/`
- **Phase**: 4
- **Depends on**: M5, M6
- [ ] YOLO26: FP32 vs FP16 (TensorRT) vs INT8 if supported; mAP on our test images vs speed
- [ ] LightNav-0: available precisions (e.g. INT8 vs 4-bit); waypoint error vs speed and memory
- [ ] Moonshine: FP32 vs FP16; transcription accuracy vs latency
- [ ] Write down anything that is not supported and why
- **Done when**: a comparison table per model (speed, memory, size, accuracy) is written up

## M8 Deploy fine-tuned LightNav-0
- **Branch / folder**: `code-edge_deploy` → `code/edge_deploy/`
- **Phase**: 4
- **Depends on**: O8, M7
- [ ] Quantize and deploy the fine-tuned checkpoint
- [ ] Benchmark with M3 and compare with the pretrained deployment
- **Done when**: fine-tuned LightNav-0 runs on the robot through the O10 node

## M9 Evaluation protocol and metrics
- **Branch / folder**: `testing-evaluation` → `testing/evaluation/`
- **Phase**: 3–4
- **Depends on**: M1, T5, T9
- [ ] Scenarios: objects, positions, commands, distractors, user behaviour (following, lagging), number of runs
- [ ] Metrics per phase from [expected_result.md](expected_result.md): command, search success and time, localization error, return error, guide success, keep-up stops, final distance to object, safety interventions
- [ ] Fix the *(target)* pass levels in [expected_result.md](expected_result.md)
- [ ] Scripts that compute the metrics from `/mission/state`, `/safety/intervention` and run logs
- [ ] Run sheet for logging robot trials
- **Done when**: protocol, pass levels and metric scripts are reviewed by the team

## M10 Evaluate and compare configurations
- **Branch / folder**: `testing-evaluation` → `testing/evaluation/`
- **Phase**: 5
- **Depends on**: M9, M8, T10, S5
- [ ] Run the full mission protocol on the robot
- [ ] Compare pretrained vs fine-tuned LightNav-0 and the optimization levels on the final approach
- [ ] Combine robot metrics with benchmarks (latency, Hz, memory, size)
- [ ] Tables and plots; pick the configuration for the demo
- **Done when**: evaluation results and the comparison are written up in `testing/evaluation/`

---

# Shared
Everyone works on these. The owner keeps the issue moving.

## S1 Large files and data storage
- **Branch / folder**: `dev` (root `.gitignore`)
- **Owner**: Tofa
- **Phase**: 1
- [ ] Ignore rosbags (`*.db3`, `*.mcap`), datasets, audio recordings and model weights (`*.pt`, `*.pth`, `*.safetensors`, `*.onnx`, `*.engine`) in `.gitignore`
- [ ] Choose a shared storage place for bags, datasets, maps and checkpoints, and write it in [project.md](project.md)
- **Done when**: large files cannot be committed by accident and everyone can reach the shared storage

## S2 Agree interfaces
- **Branch / folder**: `docs` → `docs/`
- **Owner**: Tofa (topics, Nav2, recording), Oscar (perception and model I/O), Mahmud (timing and logs)
- **Phase**: 1–2
- **Depends on**: T2, O6
- [ ] Finalize topic names, message types and rates in [project.md](project.md#interfaces-draft)
- [ ] Finalize the demo recording format and metadata
- [ ] Finalize the `/user/state`, `/mission/state` and intervention log formats
- **Done when**: all three agree and the interface table in [project.md](project.md) is no longer marked draft

## S3 Data collection sessions
- **Owner**: Tofa
- **Phase**: 3
- **Depends on**: T11
- [ ] Book robot and room time with everyone
- [ ] Roles per session: driver, instruction/metadata, checking recordings
- [ ] Also collect spoken commands (O9) and detection test images (O3, M7)
- **Done when**: T12 is done and test sets for speech and detection exist

## S4 System integration on the robot
- **Owner**: Tofa
- **Phase**: 5
- **Depends on**: T10, O10, M8
- [ ] Full stack on the LIMO from one launch file: bring-up, localization, Nav2, safety, speech, detection, localization, user tracking, LightNav-0, mission control
- [ ] Fix timing, CPU/GPU/memory load and topic issues together
- **Done when**: a full mission runs on the robot from one launch file

## S5 Robot testing sessions
- **Owner**: Mahmud
- **Phase**: 5
- **Depends on**: S4, M9
- [ ] Schedule and run the evaluation trials together (one person acts as the user)
- **Done when**: all trials needed for M10 and T13 are done

## S6 Individual documentation
- **Branch / folder**: each person's `research-*` and `testing-*` folders
- **Owner**: each person
- **Phase**: all
- [ ] Tofa: research, implementation and results for mapping, Nav2, safety and the mission
- [ ] Oscar: research, implementation and results for speech, detection, localization and LightNav-0
- [ ] Mahmud: research, implementation and results for deployment, optimization and evaluation
- **Done when**: each person's part is documented in the repo

## S7 Final demonstration
- **Branch / folder**: `management` → `management/`
- **Owner**: all
- **Phase**: 6
- **Depends on**: M10
- [ ] Demo script following [expected_result.md](expected_result.md#demo-scenario): room, objects, commands, fallback plan
- [ ] Rehearse on the robot
- [ ] Record a backup video of complete runs
- **Done when**: the demo runs reliably in rehearsal and a backup video exists

## S8 Final presentation
- **Branch / folder**: `management` → `management/`
- **Owner**: all (equal parts)
- **Phase**: 6
- **Depends on**: M10, O9, T13
- [ ] Slides: problem, mission, system, models, data, fine-tuning, edge optimization, results, demo
- [ ] Each person presents their own part
- **Done when**: slides are finished and rehearsed
