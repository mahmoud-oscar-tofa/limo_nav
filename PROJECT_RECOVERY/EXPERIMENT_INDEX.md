# Experiment index

| ID | Input, experiment and status | Evidence |
|---|---|---|
| Historical · lab and assignment | Prior group's odometry, mapping, wall following and obstacle avoidance. Separate robot and course. | [Inventory and media](REFERENCE_INVENTORY.md) |
| Historical · detector timings | Reanalysis of 2 × 600 saved samples; historical model-only YOLO26n, two sessions. | [Recalculated metrics](evidence/references/historical_reanalysis.json) |
| Historical · cloud LeLaN | Earlier CPU GitHub runs, 4/8 initial turn matches, externally fine-tuned Mobiπ weights. | [Previous run report](../code/edge_benchmark/results/lelan_mobipi_public_bearings.md) |
| EXP_CUP_REPLAY_001 | SOFTWARE_VALIDATED. Historical eight-scene detector replay on current Jetson CPU. 1/7 labeled visible detections and one confirmed absence. | [Rows](experiments/EXP_CUP_REPLAY_001/results.json) · [Analysis](experiments/EXP_CUP_REPLAY_001/analysis.md) |
| EXP_EDGE_20261211_LELAN | SOFTWARE_VALIDATED. Current Jetson, complete LeLaN with real weights and saved images. 640 timed calls over two timing scopes, plus separate archival replay. | [Procedure and blocks](experiments/EXP_EDGE_20261211_LELAN/) · [Performance](benchmark_results/README.md) |
| EXP_EDGE_20261211_ONNX | SOFTWARE_VALIDATED for the measured fixed shapes and prompts. Preserved failed opset 17 import, successful opset 16 export, engine build and actual action inference. 320 matched cached-text head calls, plus hybrid raw prompt/RGB replay. | [Procedure, logs and outputs](experiments/EXP_EDGE_20261211_ONNX/) |
| EXP_SAFETY_REPLAY_001 | SOFTWARE_VALIDATED for the offline evaluator. Eight historical scan/image pairs with actual Jetson policy outputs; all vetoed. Synthetic counterexamples exercise allow, veto and latching. | [Raw results](experiments/EXP_SAFETY_REPLAY_001/results.json) · [Interpretation](analysis/safety_replay.md) |
| EXP_TRAIN_FIXTURE_001 | SOFTWARE_VALIDATED for the conversion, fit, save, restore and held-out path. Four deliberately synthetic trajectories, two training epochs on the actual model's action head. | [Recipe](experiments/EXP_TRAIN_FIXTURE_001/procedure.md) · [Training](experiments/EXP_TRAIN_FIXTURE_001/training.json) · [Held-out reload](experiments/EXP_TRAIN_FIXTURE_001/verified_held_out.json) |
| EXP_SENSOR_001 | Approved; canceled at precheck. No physical acquisition and no motion. | [Approval register](TEST_APPROVALS.md) · [Outcome](experiments/EXP_SENSOR_001/precheck-20261211T093752Z-3AqA4U/outcome.md) |

Use a new ID and a fresh destination for each experiment. Keep raw samples and original failed attempts. Date-based log directories contain UTC offsets; session reporting uses Asia/Shanghai.
