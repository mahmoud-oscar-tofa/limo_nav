# Change log

## 2026-12-11 · LIMO-NAV recovery and on-device inference

* Established independent Mahmoud_Dev checkout of 48ab43b and created AGENTS.md plus the recovery/reference/evidence package.
* Extended Person B's offline benchmark with shared LeLaN preprocessing, synchronized FP32/AMP blocks, fixed-shape ONNX export, TensorRT execution, raw-text hybrid inference and output comparison. Preserved unsuccessful engine import and the successful rebuild.
* Added host, Docker-image, graph and sensor freshness diagnostics, strictly offline replay of policy outputs and historical observations, dataset planner/converter, action-head training and held-out evaluation.
* Added intervention incidence, archived detector replay, traceable results/figure and portable source snapshot utility. Added tests where specific regressions could affect conclusions.
* Closed EXP_SENSOR_001 during prechecks. Preserved operator approval, evidence and exact termination point.
