# Expected result
What the finished LIMO-NAV system does in the final demonstration, and how we check that it works. The system design is in [project.md](project.md); the work to get here is in [issues.md](issues.md).

Numbers marked *(target)* are our proposed pass levels. They are fixed in the evaluation protocol (M9) and measured in M10.

# Demo scenario
- One indoor room (or room + corridor) that was mapped beforehand with slam_toolbox
- The 5 demo objects (COCO classes `bottle`, `cup`, `backpack`, `laptop`, `chair`, see [issues.md](issues.md#fixed-values)) placed around the room; some out of sight from the start position
- The user stands next to the robot at a start position and speaks an English command
- Nothing on the robot is remote-controlled during the run; a team member holds the emergency stop

# What happens, step by step

## 1. Command
**User sees:** they say *"Find a water bottle"*. The recognized target (`bottle`) appears on `/mission/target_class` and the robot starts moving.

**Robot does:**
- Moonshine Streaming Tiny transcribes the speech on the Jetson
- The target word is extracted and mapped to a YOLO26 class (`water bottle` → `bottle`)
- The robot saves its current map position as the start pose

**Pass when:**
- Command transcribed correctly in ≥ 90 % of tries in a quiet room *(target)*
- Target class extracted correctly for every supported object word and its common synonyms
- An unknown object word gives a clear "unknown target" reply, not a wrong search
- Start pose saved within 0.1 m of the robot's localized position *(target)*

## 2. Search
**User sees:** the robot drives off on its own, stops at points in the room and turns to look around.

**Robot does:**
- Nav2 drives the robot at 0.5 m/s through 6–10 pre-set search points on the map
- At each point the robot spins 360° at 0.5 rad/s while YOLO26 scans the camera image for the target class
- The search stops as soon as the target is confirmed: confidence ≥ 0.5 in ≥ 5 of the last 10 frames

**Pass when:**
- The target is found in ≥ 80 % of runs where it is in the room *(target)*
- Search finishes within 3 minutes for one room *(target)*
- No collisions; any LiDAR safety stop is logged
- If the target is not found after all search points, the robot goes to the failure behaviour (see below)

## 3. Target localization
**User sees:** nothing new; the robot may stop briefly. A marker for the object appears on the map in RViz2.

**Robot does:**
- The YOLO26 box and the depth image give the object's 3D position relative to the camera
- That position is transformed into the map frame and averaged over several frames
- The object's map position is stored as the guide goal

**Pass when:**
- Stored object position is within 0.3 m of the real position *(target)*

## 4. Return
**User sees:** the robot drives back to them.

**Robot does:**
- Nav2 (LiDAR localization on the saved map) drives to the saved start pose

**Pass when:**
- Robot stops within 0.3 m of the start pose *(target)*
- No collisions

## 5. Alert
**User sees and hears:** the robot plays `found.wav`: *"I found it, follow me"*.

**Pass when:**
- The alert is given every time the robot arrives back with a found target

## 6. Guide
**User sees:** the robot drives toward the object at walking pace and the user follows it.

**Robot does:**
- Nav2 drives at 0.35 m/s to a point 1.5 m in front of the stored object position, facing it
- For the last 1.5 m, the fine-tuned LightNav-0 gets `Go to the bottle in front and stop.` and the camera images, and drives the final approach at ≤ 0.3 m/s (LightNav-0 runs on the Jetson or on a GPU host, decided in M4)
- The robot stops in front of the object and plays `arrived.wav`

**Pass when:**
- Robot ends within 0.5 m of the object, facing it *(target)*
- The whole guided route stays at guiding speed and is collision-free
- The user reaches the object without help in ≥ 80 % of runs *(target)*

## 7. Keep up with the user
**User sees:** if they stop or fall behind, the robot stops and waits; when they catch up, it continues.

**Robot does:**
- While guiding, it tracks the user's distance on `/user/distance` (O5)
- If the user is more than 1.5 m behind or not seen, the robot stops and waits
- When the user is back within 1.0 m, guiding resumes
- While waiting, it plays `follow.wav` every 10 s

**Pass when:**
- The robot stops within 2 s of the user falling behind *(target)*
- It never drives on while the user is out of range
- It resumes when the user catches up, without a new command

# Failure behaviour
| Situation | Expected behaviour |
| --------- | ------------------ |
| Speech not understood | Robot plays `repeat.wav` and keeps listening |
| Target word not a known class | Robot plays `unknown.wav`; stays idle |
| Target not found after all search points | Robot returns to the start pose and plays `failed.wav` |
| Path blocked | Nav2 recovers or re-plans; if it cannot, the robot returns and reports |
| Obstacle or person too close | LiDAR safety layer slows or stops the robot, logs an intervention, then continues when clear |
| User lost during guiding | Robot stops, plays `follow.wav` every 10 s and waits |
| Emergency stop pressed | Robot stops at once and does nothing until released |

# On-robot performance
Moonshine and YOLO26 run on the Jetson Orin Nano together with ROS 2 and Nav2. LightNav-0 runs on the Jetson if it fits after quantization (M4); otherwise on a GPU host on the robot's Wi-Fi, connected through `vln_client`.

| Item | Expected *(target)* |
| ---- | ------------------- |
| YOLO26 detection rate | ≥ 10 Hz |
| Speech: end of command → target ready | ≤ 2 s |
| LightNav-0 waypoint rate during final approach | ≥ 1 Hz |
| Total memory of all on-board nodes | < 7 GB, no swapping |
| Optimization | YOLO26 TensorRT FP16/INT8 and Moonshine FP16 faster than their FP32 baselines, with the accuracy loss measured (M7) |

# Results we hand in
- Video of complete runs: command → search → localize → return → alert → guide → keep-up → arrival
- Success rate per phase and for the whole mission, over the trials in the evaluation protocol
- Pretrained vs fine-tuned LightNav-0 on the final approach
- Speed, memory and accuracy for each model in each optimization (baseline / FP16 / quantized)
- Safety interventions per run
- Each person's research, implementation and results documentation

# Not expected
- Several rooms or floors, stairs, doors that must be opened
- Moving or hidden (inside a container) target objects
- Objects outside the YOLO26 classes, unless O3 fine-tunes for them
- Non-English commands
- Frontier exploration and live mapping (optional extras only)
