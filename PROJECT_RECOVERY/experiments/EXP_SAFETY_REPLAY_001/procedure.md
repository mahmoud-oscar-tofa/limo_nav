# EXP_SAFETY_REPLAY_001 · Archived cup safety replay

Executed 11 December 2026 on the isolated Mahmoud_Dev checkout with host Python 3.8.10. This Person B evaluation combines historical images and scan captures, same-frame LeLaN predictions from the current Jetson, a same-frame CPU detector replay, and separately labeled synthetic fault injection. Input identities and joined per-frame outcomes appear in `results.json`. The latter contains the SHA-256 for the input archive, predictions, detector results and exact limit configuration.

From the isolated project root, these commands run the regression tests and repeat the eight-frame experiment. Supply the archived backup as a local file. No model runtime, ROS daemon, container or hardware connection is needed. A successful byte comparison produces no output.

```bash
python3 -m unittest discover -s testing/replay -v
REFERENCE_SOURCE=/path/to/five-supplied-files
python3 testing/replay/score_replay.py "$REFERENCE_SOURCE/LIMO-NAV-full-backup-test_V" | diff - PROJECT_RECOVERY/experiments/EXP_SAFETY_REPLAY_001/results.json
```

Tests exercise instruction qualifiers, missing/ambiguous targets, malformed horizons, reverse motion, angular/linear caps, invalid/stale/missing scan and camera data, skew, source conflict, e-stop, obstacle stop/slow, blind angular gaps, and the post-fault latch. The initial six-method run and a seven-method rerun, including the team recorder’s instruction/arrival cases, passed. The repeated local run matched the preserved JSON byte for byte. [Initial test output](unittest.txt) · [Recorder compatibility rerun](unittest-recorder.txt) · [Mechanism, attribution and findings](../../analysis/safety_replay.md) · [Limit configuration](../../config/safety.example.json)

Physical validation status is `AWAITING_HARDWARE_TEST_APPROVAL`. The team must verify the live safety chain and approve each physical experiment separately. This fixture has no physical execution mode.
