# Verification

From the checkout run `bash PROJECT_RECOVERY/scripts/run_offline_tests.sh`. With system Python on the audited Jetson supply `PYTHONPATH=/home/student/.local/share/limo-nav-offline-20261211/packages` to enable the MCAP tests. For another robot see SETUP_GUIDE.md. Keep test stdout/stderr and inspect skipped counts; an unavailable optional dependency can skip real CDR integration. Pure tests use generated messages/files and temporary folders. The dataset, edge and replay tests start no physical ROS stack. [Complete output](test_logs/20261211-final-offline-tests.txt)

| Verification | What it establishes |
|---|---|
| Edge estimator, telemetry, LightNav adapter fixtures and block comparison | Aggregation, scope matching, quantiles, input handling and precision comparison logic. Actual neural inference requires the separate recorded GPU runs. |
| Environment/graph/health suite | Distinguishes driver availability, permission errors, stream timing/invalid data and graph presence. Current physical sampling remained canceled. |
| ROS 2 CDR MCAP conversion and scoring | Generated binary messages flow through the normal importer. Grouping, duplicate bags/frames, short horizons, exact instruction, training-record validation and missing data are exercised. |
| Data collection planner | Generates a proposed recording command with distinct typed required roles. No recorder or publisher is run. |
| Replay safety | Eight prerecorded frames and synthetic clear/fault scenarios; stale/invalid input and latched stop checks. |
| Actual model tests | GPU public prompt-swap predictions, repeat blocks, historical RGB replay, ONNX export/engine build, full hybrid inference; CPU fixture training plus checkpoint reload. |
| Recovery | Source backup hashes/verification, local docs link checks, branch/base, source-only inventory and original master digests. |

Use `python3 PROJECT_RECOVERY/scripts/prepare_experiment.py NEW_ID --phase N --kind offline --objective ...` with an ID starting EXP_ to reserve a fresh folder and capture revision and status. Restore [saved artifacts](ARTIFACT_MANIFEST.md) and direct all rerun outputs to fresh paths. Recompute the two matched performance tables with compare_lelan_blocks.py using each experiment's blocks directory. `python3 PROJECT_RECOVERY/analysis/plot_edge.py /tmp/new-plot.png` regenerates the latency chart.

Physical validation requires a written approved test envelope, explicit physical presence, prechecks, emergency stop independent of SSH, guard and watchdog. Closure of EXP_SENSOR_001 is recorded. Do not execute live portions of diagnostic scripts as part of the regression suite. [Physical testing procedure](SAFETY_PROTOCOL.md)
