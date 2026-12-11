# LIMO-NAV edge benchmarking and evaluation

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
