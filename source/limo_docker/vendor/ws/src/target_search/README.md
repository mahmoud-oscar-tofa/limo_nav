# target_search (T7)

Find an object by visiting pre-mapped search points with Nav2 and turning a full circle at each
(`spin_angle`). mission_control sets `spin_angle` 0 (`search_spin`): the robot stands still for
`look_time` (4 s) at each spot instead, no turning on the spot, and sees other angles from more views.

- `in_range` (optional): also required before FOUND. mission_control passes "a `/mission/target_pose`
  in the last 3 s", so a target seen beyond the depth camera's range keeps the search going.
- Confirmed when the target class has confidence ≥ 0.5 in at least 5 of the last 10 frames on
  `/detections` (`target_search.confirm`). Checked all the time, also while driving: Nav2 is
  cancelled at once.
- `run(..., color='red')`: only an object of about that colour counts.
- After the last point, or with no points at all (`load_points('none')`, what a mission without a map uses), it
  explores on its own with limo_mapping's `Scout`: the edges of the map, then floor the camera has not
  seen, never the same spot over and over, until nothing is left.
- A point Nav2 cannot reach is skipped (the robot looks from where it stands instead). So is a point
  the robot gets stuck on: not 0.25 m closer in 30 s, or more than `point_time` (120 s) on the way
  (`target_search.progress`; Nav2's own recoveries could otherwise go on for minutes).
- Result: `FOUND` (with the index of the point, so a search can continue there), `NOT_FOUND`,
  `CANCELLED`, or `TIMEOUT` when `run(..., deadline=t)` passes node time `t`.

```python
from target_search.search import TargetSearch, load_points
search = TargetSearch(navigator, load_points('search_points_test_area.yaml'))
result, index = search.run('bottle')
```

## Search points

`config/search_points_test_area.yaml`: fill in after mapping the test area: 6–10 points from which
every place an object can stand is in view (camera ≈ 70° wide, objects detected up to ≈ 4 m).
`config/search_points_small_house.yaml` is the set for the simulation.

## Try it

With Nav2 running:

```bash
ros2 run target_search search_once bottle --points <file.yaml>
```
