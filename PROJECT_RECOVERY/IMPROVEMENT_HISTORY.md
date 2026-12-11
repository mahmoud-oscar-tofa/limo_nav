# Improvements with measured evidence

| Change | Baseline, verification and outcome | Remaining evidence |
|---|---|---|
| Added matched Jetson precision benchmark | Earlier runs proved off-robot CPU inference. Now two blocks per precision and scope show FP16 autocast 8.3% lower model-only mean with larger allocator peak. [Data](benchmark_results/README.md) | Physical loop timing and a team-trained model. |
| Cached language and exported the action policy | Opset 17 parse failure retained; opset 16 plus native FP16-enabled TensorRT produced 5.25× speedup versus same cached-input eager computation. Actual raw text/RGB hybrid predictions checked. [Build](experiments/EXP_EDGE_20261211_ONNX/) | Sustained operation, target quality, aggregate GPU memory and calibrated INT8. |
| Added defensive offline replay | Unchecked policy requests motion on an absent frame. Offline replay vetoed absent/unconfirmed/coverage failures and preserved latch state in counterexamples. [Results](analysis/safety_replay.md) | Prove complete safe command path and utility on supervised trials. |
| Added real MCAP schema checks and grouped supervision | Validated compressed RGB, text, planar actions, monotonic timestamps, no future command selection, complete horizons and duplicate/leakage checks. Actual fitter and checkpoint reload exercised on synthetic data. | Expert streams, real trajectory corpus, terminal supervision and held-out generalization. |
| Added intervention incidence | Previously scorer provided number per trial and per metre. Presence/absence incidence handles unknown coverage and Wilson intervals on observed trials. | Real trial observations. |
