# LIMO-NAV: Project Report

Interactive object search and guide navigation on the AgileX LIMO Pro (NVIDIA Jetson Orin Nano, ROS 2).

Repository: https://github.com/mahmoud-oscar-tofa/limo_nav

## 1. Summary

The goal was a robot that receives a spoken request, finds the object and guides the user to it. The full mission was not achieved. The final working result is **mapping a room with the LiDAR and depth camera**.

## 2. Original idea

The user gives a spoken English command, such as "Find a water bottle". The robot would then:

1. Transcribe the command and save its starting position.
2. Search the room with its camera.
3. Detect the object and place it on the map using depth data.
4. Return to the user.
5. Guide the user to the object at walking speed, without losing them.

## 3. System pipeline (designed architecture)

```mermaid
flowchart LR
  S[LiDAR, IMU, depth camera] --> R[Robot: SLAM, Nav2, detection, mission control, safety]
  R --> B[Robot base and wheels]
  U[Phone or laptop web interface] <-- HTTP --> R
  V[Laptop with GPU: LightNav-0] <-- websocket --> R
```

LightNav-0 runs on a separate laptop because the Orin Nano does not have enough memory to run it next to the other components.

## 4. Models

| Model | Purpose in the repository |
| --- | --- |
| YOLO26n-seg | Object detection and segmentation |
| Moonshine Streaming Tiny | Speech to text |
| LightNav-0 | Vision-language navigation |
| LeLaN | Language-guided navigation, tested on the Jetson |
| OWL-ViT | Open-vocabulary detection, tried as an alternative |

Mapping and navigation use slam_toolbox and Nav2. Being integrated or tested does not mean a model works in the final result.

## 5. LightNav-0 evaluation

**Approach.** `LightOriginsHQ/LightNav-0` was tested in Google Colab (Tesla T4) on 12 test photos (bottle, shoe, toilet paper, nothing). Pruning and 4-bit NF4 quantization were applied with the LIMO Pro in mind, including latency measurement and visualization.

**Results.**

- The baseline was not good enough to detect objects reliably.
- 30% pruning (zero-shot) produced incoherent output.
- 4-bit NF4 stayed close to the baseline. Because the baseline itself performed poorly, the quantized version was not good either.

**Obstacles.**

- `device_map="auto"` caused a CPU offload error at 4-bit. This was solved with `device_map={"": 0}` and freeing VRAM.
- The Colab GPU limit prevented rerunning the adapted notebook and saved models.
- There was too little time between exams to solve this further.

**Conclusion.** 4-bit NF4 largely keeps the behaviour of the baseline and saves memory for edge deployment. The weak baseline still needs improvement, followed by validation on the Jetson Orin Nano.

## 6. What went wrong

- **Time:** the project had to be done between exams.
- **Robot:** we had many problems with the robot itself.
- **Hardware:** the robot could not move around the chairs used at school.
- **Model quality:** the LightNav-0 baseline was not reliable enough.
- **Compute limits:** memory on the Jetson and the GPU limit in Colab restricted testing.

## 7. Final result

The robot maps the room using the LiDAR and depth camera. The web interface shows the map, the robot, a path, labelled objects and the camera view.

<img width="1920" height="1020" alt="image" src="https://github.com/user-attachments/assets/d4d469b9-c833-4563-9d9c-84bf795db178" />
<img width="1920" height="1020" alt="image" src="https://github.com/user-attachments/assets/7de8921e-ccf0-434c-9c2e-cd842c859f32" />


Object search, returning to the user, guiding and voice control do not work as a complete mission.

## 8. Possible next steps

1. Solve navigation around chairs and other thin obstacles.
2. Get reliable navigation on the saved map.
3. Add and test object search and localization.
4. Add the return and guiding phases, then voice commands.
5. Improve and validate the vision-language model on the Jetson.
