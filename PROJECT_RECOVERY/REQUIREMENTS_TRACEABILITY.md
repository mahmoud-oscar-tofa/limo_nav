# Requirement, evidence and gap

| ID | Academic or operating requirement | Implementation and evidence | Remaining acceptance |
|---|---|---|---|
| A1 | Visible target, RGB + text → learned navigation actions | LeLaN on Jetson, public prompt swaps and historical RGB replay; 24 ordered velocity pairs. [Model experiment](experiments/EXP_EDGE_20261211_LELAN/) | Original pretrained baseline, independent held-out LIMO targets and live integration. |
| A2 | On-device motion translation and independent LiDAR safety | [System contracts](ARCHITECTURE.md), [offline tests](analysis/safety_replay.md), team branch snapshots and [prechecks](experiments/EXP_SENSOR_001/) | Verify current physical command chain/authority, watchdog and safe stops under new approvals. |
| A3 | Collect 30–60 real, synchronized RGB/text/expert action demonstrations | [Dataset and recorder contracts](dataset_manifests/README.md); synthetic MCAP conversion tested | Collect and audit the real corpus; stationary frames do not qualify. |
| A4 | Train/validation/held-out complete trajectories; fine-tune LeLaN | [Converter and supervised fitter](../code/demonstrations/); synthetic action-head rehearsal | Approve data and baseline, run real fit/held-out scoring, preserve weights and metadata. |
| A5 | FP32, FP16, investigate further quantization | [Timing blocks](experiments/EXP_EDGE_20261211_LELAN/), [research](REFERENCES.md) | Validate optimized local fine-tune under matched conditions. Investigate INT8 with representative calibration and precision parity. |
| M1–4 | Selection, navigation success, collisions, interventions | [Trial protocol](EXPERIMENT_PROTOCOL.md), [scorer](../testing/evaluation/score_approaches.py); missing-value and pairing regressions | Supervised repeated trials with complete trial logs, ground truth, endpoint and denominator. |
| M5–9 | Mean/p95 inference, Hz, model bytes, GPU memory | Measured for the frozen external model with raw samples, weights and allocator definition | Repeat for authors' pretrained checkpoint, local fine-tune and its optimized deployment. |
| A6 | Compare configurations under equivalent conditions | [Paired study](../testing/evaluation/APPROACH.md), matched benchmark blocks | Report rates, variation and failure causes on the same held-out physical scenarios. |
| G1 | Reproducibility, contributions, permission and portability | [Source inventory](REFERENCE_INVENTORY.md), [roles](TEAM_CONTRIBUTIONS.md), [setup](SETUP_GUIDE.md), [approvals](TEST_APPROVALS.md) | Verify second-device restoration or approved upstream sync; new approvals for hardware, Git and uploads. |

Every row stays open for its stated acceptance. The audit and individual file-based tests have their own bounded completion states. No academic deviation was granted.
