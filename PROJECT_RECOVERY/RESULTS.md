# Verified results · 11 December 2026

**On-device inference.** An Orin Nano ran a real language-conditioned LeLaN policy on recorded RGB and text through PyTorch and TensorRT. The weights were Stanford's external Mobiπ simulation fine-tune. Each configuration yielded 24 finite planar action pairs. Both full-precision and optimized inference selected the correct initial turn for four of eight labeled public cases (two independent photographs with held-fixed prompt swaps and mirroring). This measures image bearing; it cannot measure physical approach.

| Measured interval | Configuration | Mean ms | P95 ms | Capacity Hz |
|---|---|---:|---:|---:|
| Full policy on prepared GPU inputs | PyTorch FP32 | 51.06 | 54.34 | 19.59 |
| Full policy on prepared GPU inputs | PyTorch FP16 autocast | 46.84 | 48.69 | 21.35 |
| Decoded RGB + text → CPU actions | PyTorch FP32 | 58.26 | 60.79 | 17.17 |
| Decoded RGB + text → CPU actions | PyTorch FP16 autocast | 53.82 | 57.11 | 18.58 |
| GPU RGB + cached text embedding → GPU actions | PyTorch FP32 | 30.59 | 32.42 | 32.69 |
| GPU RGB + cached text embedding → GPU actions | TensorRT, FP16 enabled | 5.82 | 6.08 | 171.75 |

Each row pools 160 calls over two blocks, 16 warmups per block. The 5.25× speedup compares only the bottom two rows. A separate raw-prompt + RGB test exercised the FP32 text encoder, cache, TensorRT engine and CPU output; it agreed with all eight full FP32 turn categories. Hybrid full-horizon deviations were at most 0.00109 m/s and 0.00473 rad/s. An initial-turn agreement with the baseline can still be wrong against ground truth.

The external checkpoint is 453,508,920 bytes, while the device-specific engine covering the vision/action portion is 54,315,010 bytes. Full-policy peak PyTorch allocator memory in model-only tests was 735.44 MB (FP32) and 867.93 MB (autocast). AMP decreased mean latency by 8.3% and increased peak allocated memory. TensorRT allocator peak remains unavailable for comparison; preserve measured buffers and distinguish engine bytes, runtime workspace and unified system RAM. The configured 15 W profile does not give measured power draw. Timing is single-stream offline capacity. The current hardware control-loop rate and live camera-to-command latency remain unknown.

[Latency figure](analysis/edge_latency.png) · [Raw policy comparisons](experiments/EXP_EDGE_20261211_LELAN/comparison.json) · [TensorRT matched comparisons](experiments/EXP_EDGE_20261211_ONNX/comparison.json) · [Device conditions and evidence](benchmark_results/README.md)

**Failure on archived observations.** LeLaN requested forward-left for all eight cup snapshots, including the labeled absent cup. The archived detector replicated only one of seven labeled visible cups at threshold 0.5. The separate replay vetoed all eight under conservative evidence requirements; an unknown target or unobserved swept area can correctly prevent motion but also prevents task completion. These outcomes do not establish collision avoidance in hardware. [Cup replay](experiments/EXP_CUP_REPLAY_001/analysis.md) · [Safety analysis](analysis/safety_replay.md)

**Training and physical evidence.** The action-head fitter updated an actual checkpoint on four synthetic trajectory files, reloaded it and produced finite held-out errors. No performance claim uses those toy labels. No real-demo fine-tune, matched physical trial, current collision rate, intervention rate, successful navigation rate or physical target selection accuracy is available. The approved stationary attempt was canceled at precheck and supplies zero new sensor records. [Training rehearsal](experiments/EXP_TRAIN_FIXTURE_001/procedure.md) · [Cancellation record](TEST_APPROVALS.md)
