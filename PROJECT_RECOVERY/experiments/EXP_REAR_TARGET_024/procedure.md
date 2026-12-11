# Operator test of a measured rear landmark

On limo003367, leave the robot where it is. Bring the black box and a tape measure. Use a flat box face at least 30 cm wide that crosses the horizontal laser plane. Start with the area directly behind the robot clear of the test box. Run from any directory on the original Jetson.

```bash
python3 -B /home/student/limo_nav_mahmoud_session/PROJECT_RECOVERY/experiments/EXP_REAR_TARGET_024/run.py
```

The program prompts for a five-second baseline, then pauses with the scanner released. Place the box 50–70 cm directly behind the scanner with its flat face perpendicular to that line. Measure from the scanner center, enter the actual centimeters, and step clear. Use the same robot pose throughout. The program performs a second five-second observation and prints the result path. The guarded 023 subprocedure checks ownership before both captures and verifies release after each. It exposes only the LiDAR to the isolated process. If interrupted or a check fails, the program stops and preserves the attempt folder. Check scan.stderr and postcheck.json there before repeating.

## How to read the result

The scorer checks a ±10° sector around the robot's rear axis, including both sides of the ±180° boundary. Each valid range is projected onto the rear axis. A scan supports the panel when three or more beams fall within 5 cm of the tape distance. The result is “observed” when at most 20% of baseline scans and at least 80% of panel scans support that distance. These are exploratory criteria for a scene change. The output also counts scans with any valid return at or below 6.5 cm, separately inside and outside the rear sector. An inconclusive result, or persistent close returns alongside the new landmark, still provides diagnostic evidence. The test cannot establish which close returns originate on the chassis or establish braking performance.

The session folder stores the measurement, operator observation, capture references and result with the input hashes. If reporting an interrupted test, send the printed attempt path and the error. A new run creates new folders. Review free-text notes before sharing.

## Rehearsal

Two offline checks cover the guided input sequence, scene comparison, rear-angle wraparound and cancellation between scans. Applied to the previously recorded 51 scans at a hypothetical panel distance of 60 cm, the scorer found zero supported scans, rear near returns in 46 scans and other near returns in all 51. A new physical baseline and panel pair is required for the landmark comparison.

```bash
python3 -B -m unittest discover -s PROJECT_RECOVERY/experiments/EXP_REAR_TARGET_024
```

[Previous scanner observation](../EXP_SCAN_WIDTH_023/procedure.md)
