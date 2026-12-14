# Two tracks, one robot: which strategy is used where

Branch `testing-integration` is `Mahmoud_Dev` merged with `dev`. Where the integration track (this
folder, `code/edge_*`, `code/demonstrations`) and the package track (`source/*`) solved the same
problem in different ways, this table records which approach the robot uses now and why.
Every unit suite of both tracks runs from the app (Tests page → `test_units`) or with
`testing/limo_navigation/scripts/run_suites.py`.

| Problem | Integration track | Package track | Used now | Why |
| --- | --- | --- | --- | --- |
| Final approach to the object | LeLaN (`code/edge_*`) | LightNav-0 (`source/lightnav_robot`), Nav2 fallback | **LightNav-0**, LeLaN kept as the comparison | The project proposal names LightNav-0. The fallback covers the case where the GPU server is unreachable. |
| Scans that are all invalid | Interlock: no motion while every scan value is invalid (Nav2's collision monitor lets commands through then) | None | **Adopted**: `limo_safety/scan_guard` locks twist_mux (priority 89) while the scan is stale or has almost no valid return anywhere (not just ahead: a hall with nothing within 12 m in front is fine) | A real gap in Nav2. Teleop (100) and recovery (90) still get through. |
| Where to look next | Rank free viewpoints by the unseen and frontier space they reveal (`search_course.next_view`) | Fixed search points per map | **Both**: fixed points first, then up to 6 ranked viewpoints on the Nav2 costmap (`target_search/viewpoints.py`) | A new map has no search points, and the ranked views keep the search going after the fixed points run out. |
| Confirming the target | Two settled frames, within 0.20 m of each other | 5 of 10 frames at confidence ≥ 0.5, also while driving, then depth localization averaged | **Package track** | It works without stopping. Averaging the poses already removes unstable locations. |
| Map | Fresh SLAM for every run | Saved map, global relocalization, live map edits, Hough wall straightening | **Package track** | The object map and the app need a map frame that stays the same across runs. Relocalization fixes a wrong or kidnapped pose. |
| Reading the request | Regex on "find / go to X (and come back)" | `speech_command/parse.py`, shared by speech and the app | **Package track** | One parser for voice and typed text, limited to the detector's classes. |
| Colour or side of the object | Report-only red/blue and left/center/right evidence on single images | None | **Not adopted** | LightNav-0 receives the whole sentence ("the red chair"). The colour check only knows two colours and is not part of a mission. |
| Limits on a run | 8 m travel budget, maximum radius from home, 10 s stationary check before starting | Per-goal progress check (`target_search/progress.py`), mission deadline, stall guard (stops when wheels turn but the scan does not move) | **Package track** | The fixed budget fits the demo course but not every room. The stall guard catches being stuck regardless of distance. |

## What was not compared on the robot

These comparisons use the sim and the recorded data in `PROJECT_RECOVERY/`. LightNav-0 against LeLaN
on the real robot, and the scan guard on the real LiDAR, still need a run with someone holding the
e-stop.
