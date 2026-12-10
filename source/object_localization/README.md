# object_localization

Puts the detections of `object_detection` on the map with the depth camera (issue O4), and keeps a
map of every demo object it has seen.

For each box: the median depth over the inner 50 % of the box (0.3–4.0 m), back-projected with the
camera intrinsics, moved to `map` with TF at the image's own time. The colour box is carried over to
the depth image through normalised image coordinates, so the two cameras may differ in resolution
and field of view (on the Orbbec Dabai the depth image is not registered to the colour one).

| Topic | Type | |
| --- | --- | --- |
| `/detections`, `/camera/depth/image_raw`, `/camera/color/camera_info`, `/camera/depth/camera_info` (in) | | depth `16UC1` in mm (Orbbec) or `32FC1` in m (Gazebo) |
| `/mission/target_class` (in) | `std_msgs/String` | the class to localize for the mission |
| `/objects` | `vision_msgs/Detection3DArray` | latched, `map` frame: each object seen at least `min_hits` times; `id` like `chair_2`, hypothesis `class_id`, `score`, position and size |
| `/objects/markers` | `visualization_msgs/MarkerArray` | the same for RViz2 |
| `/mission/target_pose` | `geometry_msgs/PoseStamped` | the target, once 5 sightings in a row agree within 0.2 m; facing it from the robot |
| `/target/distance` | `std_msgs/Float32` | target distance from the robot; NaN after 1 s unseen |
| `/objects/clear` | `std_srvs/Empty` | start the object map again |

How the object map stays clean:
- A sighting within `merge_dist` (0.5 m, or the object's size) of an object of the same class refines it; anything else is a new object.
- An object is only published after `min_hits` (3) sightings, so one wrong detection never shows up.
- Unconfirmed objects are forgotten after 10 s.
- An object is dropped after `max_misses` (8) frames in which the camera clearly looked at its spot (in view, at most 3 m, nothing closer in front of it) and did not see it, for example because it was taken away.
- With no `map -> base_footprint` for 5 s (mapping stopped, a new map started), the object map starts empty.

## Run

```bash
ros2 launch object_localization localization.launch.py [use_sim_time:=true]
```

The robot's `objects` job starts it together with `object_detection`. The connector's `objects()`
and `live()` give the object map to the laptop, which draws it on the live view (View → Objects found).

## Tests

`python3 -m pytest test` (depth window, back-projection, merging, misses, target rule).

## Status

Tested in the simulation with the real YOLO26 on the sim camera. Not run on the robot yet. O4's
"done when" (mean error ≤ 0.3 m over 10 placements against tape-measured positions) is still to be measured there.
