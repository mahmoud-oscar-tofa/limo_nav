# LIMO-NAV edge benchmarking and evaluation

**Mahmoud Asadi Heris (@MahmoudAsadiH)** is the project contributor responsible for edge AI deployment, inference benchmarking and trial evaluation (Person B). Mahmoud set up the classroom scene, measured the obstacle distances and supervised the stationary robot work. The contribution record identifies team responsibilities, upstream models and Codex-assisted implementation. [Contributor profile](https://github.com/MahmoudAsadiH) · [Contribution record](PROJECT_RECOVERY/TEAM_CONTRIBUTIONS.md)

**Final integration rehearsal.** Run the language-to-navigation demonstration with a saved image and a synthetic room on the Jetson. [Five-stage guide and acceptance tests](PROJECT_RECOVERY/FINAL_INTEGRATION.md)

**Resume from a new SSH session.** The handover has the exact branch name, clone and verification commands, machine-specific assets to restore, and the next supervised milestone. For a presentation, use the evidence guide for slide notes, comparable measurements and the boundaries of each claim. [New SSH handover](PROJECT_RECOVERY/HANDOVER_NEW_SSH.md) · [Presentation evidence](PROJECT_RECOVERY/PRESENTATION_EVIDENCE.md) · [11 December session record](PROJECT_RECOVERY/SESSION_RECORD_2026-12-11.md)

On the physical LIMO, eight sampled LeLaN decisions in one stationary RGB–LiDAR stream met the configured freshness and synchronization limits. All eight reported STOP. A private serial fixture verified the driver shutdown correction. A supervised floor approach and physical braking measurements are still outstanding. [Live stream](PROJECT_RECOVERY/experiments/EXP_STREAM_021/procedure.md) · [Driver test](PROJECT_RECOVERY/experiments/EXP_ROUTE_020/shutdown.md)

Person B's work on `Mahmoud_Dev` covers inference performance, device setup and trial scoring. From the repository root, these two commands run offline with Python 3.8+:

```sh
python3 code/edge_benchmark/bench.py --kind smoke --config cpu-smoke --output /tmp/limo-bench.csv
python3 testing/evaluation/compute_metrics.py testing/evaluation/examples/run_sheet.csv testing/evaluation/examples/events.csv
```

The first command writes a timing row for a fixed CPU workload. The second scores three synthetic missions, including target absence and a pause during guiding.

| Task | Start here |
| --- | --- |
| Benchmark local weights and compare configurations | [Runner and CSV definitions](code/edge_benchmark/README.md) · [Model commands and reference YOLO measurements](code/edge_benchmark/MODELS.md) |
| Capture the Jetson's installed software, memory and power mode | [Device checklist](code/edge_deploy/README.md) |
| Score recorded trials, including timing and safety interventions | [Evaluation protocol](testing/evaluation/PROTOCOL.md) · [ROS 2 MCAP import](testing/evaluation/MCAP.md) |
| Score the proposal’s visible-object approach trials | [Approach scoring and paired comparisons](testing/evaluation/APPROACH.md) · [Edge decision record](docs/edge_decisions.md) |

For the active robot audit, reproducible LeLaN measurements, test approvals and continuation instructions, start with the [recovery index](PROJECT_RECOVERY/README.md) and [operating agreement](AGENTS.md).

The [final physical test runbook](PROJECT_RECOVERY/experiments/EXP_FINAL_029/procedure.md) covers the supervised −180°/+180° sweep, nearest-box stand-off and return to the recorded home pose. Run `bash testing/integration/final_test.sh check` on the robot for current readiness.
