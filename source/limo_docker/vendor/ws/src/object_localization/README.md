# object_localization

Puts the detections of `object_detection` on the map with the depth camera (issue O4), and keeps a
map of every demo object it has seen.

For each box: the depth of the object in the inner 50 % of the box (0.3–4.0 m), back-projected with
the camera intrinsics, moved half the object's size further along the ray (the camera sees the front,
the map wants the centre), and moved to `map` with TF at the image's own time.

The depth is not O4's plain median. A chair's box also holds the table or wall seen between its legs,
often more pixels than the chair, and the median then put chairs on the table behind them. It is the
nearest 10 cm depth band that holds at least 15 % of the window's valid pixels (with its neighbours),
and the median within that band. The colour box is carried over to
the depth image through normalised image coordinates, so the two cameras may differ in resolution
and field of view (on the Orbbec Dabai the depth image is not registered to the colour one).

| Topic | Type | |
| --- | --- | --- |
| `/detections`, `/camera/depth/image_raw`, `/camera/color/camera_info`, `/camera/depth/camera_info` (in) | | depth `16UC1` in mm (Orbbec) or `32FC1` in m (Gazebo) |
| `/mission/target_class` (in) | `std_msgs/String` | the class to localize for the mission |
| `/objects` | `vision_msgs/Detection3DArray` | latched, `map` frame: each object seen at least `min_hits` times; `id` like `chair_2`, hypothesis `class_id`, `score`, position and size |
| `/detections/frame` (in) | `sensor_msgs/CompressedImage` | the image the detections were made on |
| `/objects/photos` | `sensor_msgs/CompressedImage` | a picture of each object (320 px, the last 200 latched), again when there is a clearly better view; `frame_id` is its key, which the object names with a hypothesis `photo:<key>` |
| `/objects/markers` | `visualization_msgs/MarkerArray` | the same for RViz2 |
| `/mission/target_pose` | `geometry_msgs/PoseStamped` | the target, once 5 sightings in a row agree within 0.2 m; facing it from the robot |
| `/target/distance` | `std_msgs/Float32` | target distance from the robot; NaN after 1 s unseen |
| `/mission/target_color` (in) | `std_msgs/String` | only a target of about this colour counts; empty: any |
| `/objects/tag` (in) | `std_msgs/String` | JSON `{"class", "color", "x", "y"}`: put this on the map at once and keep it (a mission found it) |
| `/map/event` (in) | `std_msgs/String` | a separate part of the map was joined: its objects move along, doubles become one |
| `/objects/clear` | `std_srvs/Empty` | start the object map again |

An object's colour is what most sightings said; it travels as a second hypothesis `color:red` with score 0.

How the object map stays clean:
- A sighting within `merge_dist` (0.5 m, or the object's size) of an object of the same class refines it; anything else is a new object.
- An object is only published after `min_hits` (2) sightings, so one wrong detection never shows up.
- Unconfirmed objects are forgotten after `forget_unconfirmed` (30 s).
- The depth images of the last 4 s are kept (10 a second): the detections of an image can come 2 s after it.
- An object is dropped after `max_misses` (8) frames in which the camera clearly looked at its spot (in view, at most 3 m, nothing closer in front of it) and did not see it, for example because it was taken away.
- With no `map -> base_footprint` for 5 s (mapping stopped, a new map started), the object map starts empty.

## Run

```bash
ros2 launch object_localization localization.launch.py [use_sim_time:=true]
```

The robot's `objects` job starts it together with `object_detection`. The connector's `objects()`
and `live()` give the object map to the laptop, which draws it on the live view (View → Objects found).

`save_objects <file.yaml>` writes the object map to a file (the robot's `save_map` job saves it as
`maps/<map>.objects.yaml`), so the navigation test can drive to the objects when localizing on that
map later, before the camera has seen them again. Their pictures go to `maps/<map>.photos/`.

## Tests

`python3 -m pytest test` (depth window, back-projection, merging, misses, target rule).

## Status

Simulation, real YOLO26 on the sim camera, mapping with `explore` (fast, 6 min) in the small house:
5 of its 8 chairs on the map, 0.03–0.24 m from their true positions. The other objects found were
YOLO26 taking other furniture for demo classes on the Gazebo renders (the round trash bin as a cup,
a tablet as a laptop); their positions were right (0.12 m for the bin). With the plain median, only
2 chairs were within 0.5 m.

Not run on the robot yet. O4's "done when" (mean error ≤ 0.3 m over 10 placements against
tape-measured positions) is still to be measured there.
