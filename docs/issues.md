# Issues
Every issue needed to finish LIMO-NAV, grouped by person. Create each one on GitHub following [scrum.md](scrum.md), then make its branch and worktree following [worktrees.md](worktrees.md).

Each issue lists:
- **Branch / folder**: where the work goes (folder = branch with `-` → `/`)
- **Phase**: see [project.md](project.md#phases)
- **Depends on**: issues that must be done first
- **Done when**: how to tell it is finished

IDs: **T** = Tofa, **O** = Oscar, **M** = Mahmud, **S** = shared.

# Order at a glance
| Phase | Tofa | Oscar | Mahmud | Shared |
| ----- | ---- | ----- | ------ | ------ |
| 1 Research & setup | T1, T2 | O1 | M1, M2 | S1, S2 |
| 2 Baseline | T3, T4, T5, T9 | O2, O3 | M3, M4 | S2 |
| 3 Data | T6, T7 | O4 | M7 (start) | S3 |
| 4 Fine-tune & optimize | | O5, O6, O7 | M5, M6, M7, M8 | |
| 5 Integration & evaluation | T8, T9 | O7 | M9 | S4, S5 |
| 6 Demo | T10 (optional) | | | S6, S7, S8 |

---

# Tofa: Mapping, ROS 2 & Robot Navigation
Deliverables: ROS 2 navigation pipeline, safety controller, recorded demonstrations, navigation tests.

## T1 Research: ROS 2, LiDAR, spatial perception and motion control
- **Branch / folder**: `research-ros2_navigation` → `research/ros2_navigation/`
- **Phase**: 1
- [ ] ROS 2 basics used here: nodes, topics, launch files, parameters, rosbag, RViz2
- [ ] 2D LiDAR: `LaserScan` data, range/angle, noise, blind spots on the LIMO
- [ ] Local mapping and obstacle detection from a scan (sectors, costmaps)
- [ ] LIMO motion control and velocity limits
- [ ] Short note on SLAM and exploration (optional scope)
- **Done when**: notes with sources are in `research/ros2_navigation/` and citations are in `CITATIONS.bib`

## T2 Robot bring-up: sensors and RViz2
- **Branch / folder**: `code-limo_bringup` → `code/limo_bringup/`
- **Phase**: 1
- **Depends on**: T1
- [ ] Confirm ROS 2 version and driver packages on the LIMO Pro
- [ ] Launch base, LiDAR and RGB camera with one launch file
- [ ] List real topic names, types and rates; update the interface table in [project.md](project.md#interfaces-draft)
- [ ] TF tree: base, LiDAR and camera frames correct
- [ ] RViz2 config showing scan, camera image, odometry and TF
- **Done when**: one command starts all sensors and the saved RViz2 config shows live LiDAR and camera data

## T3 Velocity control node
- **Branch / folder**: `code-limo_navigation` → `code/limo_navigation/`
- **Phase**: 2
- **Depends on**: T2
- [ ] Node that takes a motion command and publishes `/nav/model_cmd_vel`
- [ ] Max linear/angular speed and acceleration limits as parameters
- [ ] Smoothing so commands do not jerk the robot
- [ ] Timeout: stop if no command arrives for a set time
- **Done when**: a test publisher's commands drive the robot within the configured limits, and the robot stops when the publisher stops

## T4 LiDAR safety controller
- **Branch / folder**: `code-limo_safety` → `code/limo_safety/`
- **Phase**: 2
- **Depends on**: T2
- [ ] Only node that publishes `/cmd_vel`
- [ ] Picks the command source: teleop first, otherwise model
- [ ] Slow zone and stop zone in front of the robot from `/scan` (distances as parameters)
- [ ] Emergency stop (button or topic)
- [ ] Publish every intervention on `/safety/intervention` (time, reason, distance) for evaluation (M7)
- **Done when**: driving at an obstacle under teleop or model command slows and then stops the robot at the set distances, and each stop is logged

## T5 Teleoperation
- **Branch / folder**: `code-limo_teleop` → `code/limo_teleop/`
- **Phase**: 2
- **Depends on**: T2
- [ ] Gamepad or keyboard teleop publishing `/nav/teleop_cmd_vel`
- [ ] Deadman button: no command unless held
- [ ] Human takeover while the model drives counts as an intervention (with T4)
- **Done when**: the robot can be driven smoothly by hand through the safety controller, and releasing the deadman stops it

## T6 Demonstration recording pipeline
- **Branch / folder**: `code-demo_recording` → `code/demo_recording/`
- **Phase**: 3
- **Depends on**: T2, T5, S2
- [ ] Agree the recorded topics and metadata with Oscar (S2)
- [ ] Launch file or script that starts a recording with an instruction and trajectory id, and stops it
- [ ] Metadata per trajectory: id, instruction, target object, start pose, success
- [ ] Check after each recording: all topics present, rates fine, no gaps
- **Done when**: one demo can be recorded and Oscar's pipeline (O4) can read it

## T7 Collect 30–60 navigation demonstrations
- **Branch / folder**: `material-demonstrations` → `material/demonstrations/` (index and metadata only; bags are stored outside git, see S1)
- **Phase**: 3
- **Depends on**: T6, S3
- [ ] Collection plan: target objects, instructions, start positions, rooms, lighting
- [ ] Record at least 30 (aim for 60) trajectories with the team
- [ ] Keep some objects and start positions for testing only
- [ ] Index of all trajectories and where their bags are stored
- **Done when**: at least 30 checked demos are stored and listed in the index

## T8 Integrate AI navigation outputs with robot movement
- **Branch / folder**: `code-limo_navigation` → `code/limo_navigation/`
- **Phase**: 5
- **Depends on**: T3, T4, O7
- [ ] Subscribe to `/nav/model_output` and convert it into velocity commands (velocities directly, or waypoints → velocities)
- [ ] Goal-reached / stop condition
- [ ] Launch file that starts bring-up, inference, navigation and safety together
- **Done when**: the robot drives toward an instructed object using the model and can be stopped by safety or teleop at any time

## T9 Navigation tests
- **Branch / folder**: `testing-limo_navigation` → `testing/limo_navigation/`
- **Phase**: 2 (safety, control) and 5 (end-to-end)
- **Depends on**: T3, T4, T5; T8 for end-to-end
- [ ] Safety tests: stop distance at different speeds, obstacle angles, moving obstacle
- [ ] Velocity control tests: limits, timeout, smoothing
- [ ] End-to-end tests with the model driving
- [ ] Results table and short write-up
- **Done when**: test procedure and results are in `testing/limo_navigation/`

## T10 (Optional) SLAM / exploration
- **Branch / folder**: `code-limo_mapping` → `code/limo_mapping/`
- **Phase**: 6, only if time is left
- [ ] Run a 2D SLAM package on the LIMO and save a map of the test area
- **Done when**: the map is saved and shown in RViz2

---

# Oscar: Vision-Language Model & Fine-Tuning
Deliverables: pretrained baseline, fine-tuned model, preprocessing pipeline, validation results.

## O1 Research: LeLaN, ViNT, vision-language-action navigation
- **Branch / folder**: `research-vla_navigation` → `research/vla_navigation/`
- **Phase**: 1
- [ ] LeLaN, ViNT and related vision-language(-action) navigation models: inputs, outputs, model size
- [ ] What each needs for fine-tuning: data amount, data format, GPU memory, training time
- [ ] Which ones can realistically run on a Jetson Orin Nano (check with Mahmud, M1)
- [ ] Recommendation of which model to use
- **Done when**: comparison and recommendation are in `research/vla_navigation/` and citations are in `CITATIONS.bib`

## O2 Select, load and test a pretrained navigation model
- **Branch / folder**: `code-nav_model` → `code/nav_model/`
- **Phase**: 2
- **Depends on**: O1
- [ ] Pick the model with the team (based on O1 and M1)
- [ ] Environment setup and weights download script (weights not in git)
- [ ] Run inference on sample images + instructions on a PC
- [ ] Document the exact output (velocities or waypoints, units, rate) and update `/nav/model_output` in [project.md](project.md#interfaces-draft)
- [ ] Give Mahmud the model and a sample input for deployment (M4)
- **Done when**: a script gives sensible outputs for test images + instructions, and the output format is documented

## O3 Pretrained baseline on robot images
- **Branch / folder**: `testing-nav_model` → `testing/nav_model/`
- **Phase**: 2
- **Depends on**: O2, T2
- [ ] Record a few test images or bags from the LIMO camera
- [ ] Run the pretrained model on them and check target direction and commands
- [ ] Write down where it fails (lighting, distance, unknown objects)
- **Done when**: baseline results on LIMO camera data are written up; this is the "before fine-tuning" reference

## O4 Data preprocessing pipeline
- **Branch / folder**: `code-nav_dataset` → `code/nav_dataset/`
- **Phase**: 3
- **Depends on**: O2, T6, S2
- [ ] Read demo bags and metadata
- [ ] Sync RGB images with actions (`/cmd_vel`, or waypoints from odometry) and the instruction
- [ ] Resize and normalize to the model's input format
- [ ] Split **by trajectory** into train / validation / test (frames from one trajectory never end up in two splits)
- [ ] Dataset stats: frames, trajectories, objects, instructions per split
- **Done when**: one command turns the recorded bags into a ready dataset with a trajectory-level split

## O5 Fine-tune the model
- **Branch / folder**: `code-nav_model` → `code/nav_model/`
- **Phase**: 4
- **Depends on**: O4, T7
- [ ] Training script with a config file (learning rate, epochs, frozen layers, augmentation)
- [ ] Decide where training runs (PC GPU or cloud) and how long it takes
- [ ] Train, save checkpoints and training curves
- [ ] Hand the best checkpoint to Mahmud (M8)
- **Done when**: a fine-tuned checkpoint exists, training can be repeated from the config, and curves are saved

## O6 Validate fine-tuned vs pretrained
- **Branch / folder**: `testing-nav_model` → `testing/nav_model/`
- **Phase**: 4
- **Depends on**: O3, O5
- [ ] Offline metrics on the test split: action error, target direction accuracy
- [ ] Same metrics for the pretrained baseline
- [ ] Results table, plots and example predictions
- **Done when**: validation results comparing baseline and fine-tuned model are written up

## O7 ROS 2 inference interface
- **Branch / folder**: `code-nav_inference` → `code/nav_inference/`
- **Phase**: 4–5
- **Depends on**: O2, S2
- [ ] ROS 2 node: subscribes to the camera image and `/nav/instruction`, publishes `/nav/model_output`
- [ ] Same preprocessing as training (shared code with O4)
- [ ] Model file and backend as parameters, so Mahmud can swap in FP16/quantized versions (M5, M6)
- [ ] Publishes inference time per frame for benchmarking (M3)
- **Done when**: with a bag playing, the node publishes model outputs at a steady rate, and switching the model file needs no code change

---

# Mahmud: Edge AI Optimization & Evaluation
Deliverables: edge-deployed model, benchmarking scripts, comparisons, evaluation results.

## M1 Research: Jetson deployment, FP16, quantization, navigation metrics
- **Branch / folder**: `research-edge_ai` → `research/edge_ai/`
- **Phase**: 1
- [ ] Jetson Orin Nano: JetPack version, GPU memory, power modes
- [ ] Deployment options: PyTorch on Jetson, ONNX, TensorRT
- [ ] FP16 and INT8 quantization: how it works, expected speed-up, accuracy loss
- [ ] Navigation metrics used in the literature: success rate, SPL, target selection, interventions
- **Done when**: notes and a recommended deployment path are in `research/edge_ai/` and citations are in `CITATIONS.bib`

## M2 Configure the Jetson inference environment
- **Branch / folder**: `code-edge_deploy` → `code/edge_deploy/`
- **Phase**: 1
- **Depends on**: M1, T2
- [ ] Check JetPack, CUDA, cuDNN and TensorRT versions on the LIMO
- [ ] Install PyTorch / ONNX Runtime / TensorRT for Jetson so it works next to ROS 2
- [ ] Setup script or Dockerfile so the environment can be rebuilt
- [ ] Choose and document the power mode used for all tests
- **Done when**: the setup is scripted and a test network runs on the GPU

## M3 Benchmarking scripts
- **Branch / folder**: `code-edge_benchmark` → `code/edge_benchmark/`
- **Phase**: 2
- **Depends on**: M2
- [ ] Measure latency (mean, p95), inference frequency (Hz), GPU memory and model size on disk
- [ ] Warm-up runs, fixed number of runs, same inputs every time
- [ ] Also measure end-to-end Hz in ROS 2 (using the timing topic from O7)
- [ ] Save results as CSV with the configuration name
- **Done when**: one command benchmarks a given model file and writes a CSV row

## M4 Deploy pretrained model on the Jetson (FP32 baseline)
- **Branch / folder**: `code-edge_deploy` → `code/edge_deploy/`
- **Phase**: 2
- **Depends on**: M2, O2
- [ ] Run the pretrained model on the Jetson
- [ ] Check outputs match the PC outputs from O2 on the same inputs
- [ ] Benchmark with M3
- **Done when**: the pretrained model runs on the Jetson with matching outputs and its FP32 benchmark is recorded

## M5 FP16 optimization
- **Branch / folder**: `code-edge_optimization` → `code/edge_optimization/`
- **Phase**: 4
- **Depends on**: M4
- [ ] Convert to FP16 (e.g. TensorRT or half-precision PyTorch)
- [ ] Compare outputs with FP32 (action error, target agreement)
- [ ] Benchmark with M3
- **Done when**: an FP16 model runs in the O7 node, and its speed and accuracy against FP32 are recorded

## M6 Quantization investigation
- **Branch / folder**: `code-edge_optimization` → `code/edge_optimization/`
- **Phase**: 4
- **Depends on**: M5
- [ ] Check whether the model's layers support INT8 on the Jetson
- [ ] If yes: calibrate with a sample of our dataset, convert, benchmark, check accuracy
- [ ] If no: write down why
- **Done when**: there is either an INT8 model with benchmark and accuracy results, or a written explanation of why INT8 is not supported

## M7 Evaluation protocol and metrics
- **Branch / folder**: `testing-evaluation` → `testing/evaluation/`
- **Phase**: 3–4
- **Depends on**: M1, T4
- [ ] Test scenarios: objects, instructions, start positions, distractor objects, number of runs
- [ ] Metrics: navigation success, target selection accuracy, safety interventions per run, time to goal
- [ ] Scripts that compute the metrics from run logs and `/safety/intervention`
- [ ] Run sheet for logging robot trials
- **Done when**: the protocol and metric scripts are reviewed by the team

## M8 Deploy fine-tuned model on the Jetson
- **Branch / folder**: `code-edge_deploy` → `code/edge_deploy/`
- **Phase**: 4
- **Depends on**: O5, M5
- [ ] Deploy the fine-tuned checkpoint in FP32, FP16 (and INT8 if M6 works)
- [ ] Benchmark each with M3
- **Done when**: all fine-tuned variants run on the Jetson through the O7 node

## M9 Evaluate and compare configurations
- **Branch / folder**: `testing-evaluation` → `testing/evaluation/`
- **Phase**: 5
- **Depends on**: M7, M8, T8, S5
- [ ] Run the protocol on the robot for pretrained vs fine-tuned × FP32 / FP16 / (INT8)
- [ ] Combine robot metrics with benchmarks (latency, Hz, memory, size)
- [ ] Comparison tables and plots; pick the configuration for the demo
- **Done when**: evaluation results and the comparison are written up in `testing/evaluation/`

---

# Shared
Everyone works on these. The owner keeps the issue moving.

## S1 Large files and data storage
- **Branch / folder**: `dev` (root `.gitignore`)
- **Owner**: Tofa
- **Phase**: 1
- [ ] Ignore rosbags (`*.db3`, `*.mcap`), datasets and model weights (`*.pt`, `*.pth`, `*.onnx`, `*.engine`) in `.gitignore`
- [ ] Choose a shared storage place for bags, datasets and checkpoints, and write it in [project.md](project.md)
- **Done when**: large files cannot be committed by accident and everyone can reach the shared storage

## S2 Agree interfaces
- **Branch / folder**: `docs` → `docs/`
- **Owner**: Oscar (model input/output), Tofa (topics, recording format), Mahmud (timing and intervention logs)
- **Phase**: 1–2
- **Depends on**: T2, O2
- [ ] Finalize topic names, message types and rates in [project.md](project.md#interfaces-draft)
- [ ] Finalize the demo recording format and metadata
- [ ] Finalize the intervention log format
- **Done when**: all three agree and the interface table in [project.md](project.md) is no longer marked draft

## S3 Data collection sessions
- **Owner**: Tofa
- **Phase**: 3
- **Depends on**: T6
- [ ] Book robot and room time with everyone
- [ ] Roles per session: driver, instruction/metadata, checking recordings
- **Done when**: T7 is done

## S4 System integration on the robot
- **Owner**: Tofa
- **Phase**: 5
- **Depends on**: T8, O7, M8
- [ ] Full stack running on the LIMO: bring-up, inference on the Jetson, navigation, safety
- [ ] Fix timing, CPU/GPU load and topic issues together
- **Done when**: the full system runs on the robot from one launch file

## S5 Robot testing sessions
- **Owner**: Mahmud
- **Phase**: 5
- **Depends on**: S4, M7
- [ ] Schedule and run the evaluation trials together
- **Done when**: all trials needed for M9 and T9 are done

## S6 Individual documentation
- **Branch / folder**: each person's `research-*` and `testing-*` folders
- **Owner**: each person
- **Phase**: all
- [ ] Tofa: research, implementation and results for ROS 2, safety and navigation
- [ ] Oscar: research, implementation and results for the model, dataset and fine-tuning
- [ ] Mahmud: research, implementation and results for deployment, optimization and evaluation
- **Done when**: each person's part is documented in the repo

## S7 Final demonstration
- **Branch / folder**: `management` → `management/`
- **Owner**: all
- **Phase**: 6
- **Depends on**: M9
- [ ] Demo script: instructions, objects, setup, fallback plan
- [ ] Rehearse on the robot
- [ ] Record a backup video
- **Done when**: the demo runs reliably in rehearsal and a backup video exists

## S8 Final presentation
- **Branch / folder**: `management` → `management/`
- **Owner**: all (equal parts)
- **Phase**: 6
- **Depends on**: M9, O6, T9
- [ ] Slides: problem, system, data, model, edge optimization, results, demo
- [ ] Each person presents their own part
- **Done when**: slides are finished and rehearsed
