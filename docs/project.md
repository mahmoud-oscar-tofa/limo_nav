# LIMO-NAV
Edge-optimized language-guided object navigation on an AgileX LIMO Pro (Jetson Orin Nano, ROS 2).

The robot gets a short language instruction such as *"go to the red chair"*, looks through its RGB camera and drives to that object. A vision-language navigation model (e.g. LeLaN) picks the target and the motion, the model runs on the robot's Jetson, and a LiDAR safety layer stops the robot before it hits anything.

# Scope
**Core**
- Short-range navigation to an object named in a language instruction
- Pretrained model, then fine-tuned on our own 30–60 demonstrations
- Model runs on the Jetson Orin Nano (optimized with FP16, and quantization if supported)
- LiDAR safety controller that can always override the model
- Evaluation: navigation success, target selection, safety interventions, latency/Hz/memory

**Optional** (not required to pass)
- Full SLAM
- Autonomous exploration

# Team
| Who    | Role                                | Owns |
| ------ | ----------------------------------- | ---- |
| Tofa   | Mapping, ROS 2 & robot navigation   | Sensors, velocity control, safety, teleop, recording, navigation tests |
| Oscar  | Vision-language model & fine-tuning | Model choice, dataset pipeline, fine-tuning, ROS 2 inference node |
| Mahmud | Edge AI optimization & evaluation   | Jetson setup, deployment, FP16/quantization, benchmarks, evaluation |

Everyone: data collection, integration, robot testing, own documentation, final demo and presentation. Each person carries about a third of the work.

All issues are in [issues.md](issues.md).

# System
```
                       instruction (text)
                              │
                              ▼
 RGB camera ──image──► nav_inference ──model output──► limo_navigation ──model cmd_vel──┐
                       (Oscar; runs on                (Tofa; velocity                     │
                        Jetson via Mahmud)             limits, smoothing)                 ▼
                                                                                    limo_safety ──/cmd_vel──► LIMO base
 gamepad/keyboard ──► limo_teleop ─────────────────────────teleop cmd_vel─────────►  (Tofa)
                      (Tofa)                                                          ▲    │
                                                                                      │    │
 LiDAR ──/scan────────────────────────────────────────────────────────────────────────┘    │
                                                                                           ▼
                                                                    intervention events ──► evaluation (Mahmud)
```

- **nav_inference** turns camera image + instruction into a motion command (velocities or waypoints, depending on the model chosen)
- **limo_navigation** turns that output into a safe, smooth velocity command for the LIMO
- **limo_teleop** lets a human drive; it always has priority over the model
- **limo_safety** is the only node that publishes `/cmd_vel`. It slows or stops the robot when the LiDAR sees an obstacle too close, and logs every intervention
- **evaluation** reads the logs to compute success, target selection and intervention metrics

# Interfaces (draft)
These are the contracts between the three parts. They are agreed and finalized in issue **S2**; real sensor topic names are confirmed in **T2**.

| Topic | Type | From | To |
| ----- | ---- | ---- | -- |
| camera image, e.g. `/camera/color/image_raw` | `sensor_msgs/Image` | camera driver | nav_inference, recording |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR driver | limo_safety, recording |
| `/odom` | `nav_msgs/Odometry` | LIMO base | limo_navigation, recording |
| `/nav/instruction` | `std_msgs/String` | operator / test script | nav_inference, recording |
| `/nav/model_output` | `geometry_msgs/Twist` or waypoints (decided in O2) | nav_inference | limo_navigation |
| `/nav/model_cmd_vel` | `geometry_msgs/Twist` | limo_navigation | limo_safety |
| `/nav/teleop_cmd_vel` | `geometry_msgs/Twist` | limo_teleop | limo_safety, recording |
| `/cmd_vel` | `geometry_msgs/Twist` | limo_safety | LIMO base, recording |
| `/safety/intervention` | `std_msgs/String` (or custom) | limo_safety | evaluation |

**Demonstration format** (recording → dataset pipeline): one rosbag per trajectory, holding the camera image, `/scan`, `/odom`, `/nav/instruction` and the driven `/cmd_vel`. Each bag also gets a metadata entry: trajectory id, instruction, target object, start pose, success yes/no. Bags and model weights are **not** stored in git (see S1).

# Repository map
Folders follow branch names (see [branching.md](branching.md)); each branch has its own worktree in `.worktrees/` (see [worktrees.md](worktrees.md)).

| Folder | Branch | Owner |
| ------ | ------ | ----- |
| `research/ros2_navigation/` | `research-ros2_navigation` | Tofa |
| `code/limo_bringup/` | `code-limo_bringup` | Tofa |
| `code/limo_navigation/` | `code-limo_navigation` | Tofa |
| `code/limo_safety/` | `code-limo_safety` | Tofa |
| `code/limo_teleop/` | `code-limo_teleop` | Tofa |
| `code/demo_recording/` | `code-demo_recording` | Tofa |
| `material/demonstrations/` | `material-demonstrations` | Tofa (all collect) |
| `testing/limo_navigation/` | `testing-limo_navigation` | Tofa |
| `research/vla_navigation/` | `research-vla_navigation` | Oscar |
| `code/nav_model/` | `code-nav_model` | Oscar |
| `code/nav_dataset/` | `code-nav_dataset` | Oscar |
| `code/nav_inference/` | `code-nav_inference` | Oscar |
| `testing/nav_model/` | `testing-nav_model` | Oscar |
| `research/edge_ai/` | `research-edge_ai` | Mahmud |
| `code/edge_deploy/` | `code-edge_deploy` | Mahmud |
| `code/edge_optimization/` | `code-edge_optimization` | Mahmud |
| `code/edge_benchmark/` | `code-edge_benchmark` | Mahmud |
| `testing/evaluation/` | `testing-evaluation` | Mahmud |
| `docs/` | `docs` | all |
| `management/` | `management` | all |

ROS 2 packages under `code/` use the folder name as the package name (lowercase, `_`).

# Phases
Order of work. Issues in [issues.md](issues.md) are tagged with their phase.

1. **Research & setup**: research topics, robot bring-up, Jetson environment, interfaces agreed
2. **Baseline**: pretrained model runs offline and on the Jetson; robot drives safely under teleop
3. **Data**: recording pipeline, 30–60 demonstrations collected, dataset built and split by trajectory
4. **Fine-tune & optimize**: fine-tuned model, FP16/quantized versions, benchmarks
5. **Integration & evaluation**: model drives the robot through the safety layer; all configurations compared on the robot
6. **Demo**: final demonstration, presentation, documentation

# Deliverables
| Who | Deliverables |
| --- | ------------ |
| Tofa | ROS 2 navigation pipeline, safety controller, recorded demonstrations, navigation tests |
| Oscar | Pretrained baseline, fine-tuned model, preprocessing pipeline, validation results |
| Mahmud | Edge-deployed model, benchmarking scripts, comparisons, evaluation results |
| All | Final demonstration, presentation, individual research/implementation/results docs |
