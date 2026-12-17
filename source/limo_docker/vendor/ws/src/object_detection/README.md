# object_detection

YOLO26 on the LIMO's colour camera (issue O3). Publishes what it sees for target search, mission
control and `object_localization`.

| Topic | Type | |
| --- | --- | --- |
| `/camera/color/image_raw/compressed` (in) | `sensor_msgs/CompressedImage` | `image_topic`; a topic without `/compressed` is read as a raw `Image` |
| `/mission/target_class` (in) | `std_msgs/String` | also detected, even if it is not in `classes` |
| `/detections` | `vision_msgs/Detection2DArray` | boxes in image pixels; class name as `id` and as hypothesis `class_id`; the image's stamp and frame |
| `/detections/classes` | `std_msgs/String` | JSON list of the classes the model knows, latched |
| `/detections/image` | `sensor_msgs/Image` | the image with the boxes, only while something subscribes |

Every detection carries the object's colour as a second hypothesis, `color:red` with score 0 (`color.py`: the most
frequent colour in the middle of the box; red, orange, yellow, green, blue, purple, pink, brown, black, grey, white).

Only the newest image is processed: when inference is slower than the camera, frames are skipped,
never queued, so `/detections` is never late.

## Parameters

| Name | Default | |
| --- | --- | --- |
| `model_path` | `yolo26n-seg.onnx` | a bare name is looked for in `$LIMO_MODELS` (robot image: `/opt/limo/models`); `.onnx` runs on ONNX Runtime (CPU), `.pt` / `.engine` on Ultralytics (M5's TensorRT engine) |
| `conf` | `0.4` | minimum score |
| `imgsz` | `416` | network input size (an ONNX export with a fixed size uses its own; the robot image exports at 416) |
| `reduce` | `2` | camera JPEGs are decoded at 1/2 (or 1/4, 1/8) size; boxes are published in the camera's full pixels |
| `classes` | empty: all the model knows (80 COCO classes) | names to publish |
| `max_rate` | `10.0` | Hz at most (the robot's `objects` job uses 5) |
| `threads` | `2` | CPU threads for ONNX Runtime; the rest stays free for SLAM and Nav2 |

## Run

```bash
ros2 launch object_detection detection.launch.py                       # robot: model from $LIMO_MODELS
ros2 launch object_detection detection.launch.py model:=/path/yolo26s.onnx use_sim_time:=true
```

The model is not in git (issue S1). The robot image exports it while building (`source/limo_docker`,
stage `model`). By hand: `pip install ultralytics onnx onnxslim`, then
`yolo export model=yolo26n-seg.pt format=onnx imgsz=416`.

## Tests

`python3 -m pytest test` (letterbox and both YOLO output layouts, no model needed).

## Status

- `yolo26n.onnx` gives the same boxes as the PyTorch model on Ultralytics' test image (91 ms per frame on a laptop CPU).
- In the simulation it detects the small house's chairs at about 3 Hz on the laptop, with the sim running alongside.
- Not run on the robot yet: the speed on the Jetson's CPU, and mAP50 on LIMO camera images (O3's test set), are still to be measured.
