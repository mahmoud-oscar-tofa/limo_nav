# Evaluation protocol for visible-object approach

Freeze a configuration sheet before the first physical trial. Select a unique target instance, prompt, distractors, marked start pose, target distance, lighting, time budget, stopping radius, camera placement, battery/power mode and independently verified stop/watchdog. The existing scorer uses the first object within a proposed 0.30 m radius. The historical team recorder asks about a 0.50 m endpoint. Agree and freeze one definition for the final study; never pool previously scored radii. Target range, speed caps and test counts are not physical approvals.

Use the same held-out setups in an interleaved/randomized order across original pretrained FP32, local fine-tuned FP32 and optimized deployment of that same fine-tune. Pair rows by physical scenario and repeat ID. The 30–60 training demonstrations are separate from test trials. Prior project planning suggests 30 or more matched test setups; the PDF requires repeated trials and does not specify their count. Keep unsuccessful/aborted attempts and classify missing observation separately. Record the planned and achieved denominators. A human with synchronized observation annotates selection, contact, stop and takeover independently of the model prediction.

| Official measurement | Calculation and evidence |
|---|---|
| Target selection (%) | 100 × trials where the first approached object is the requested unique instance / trials with an observed selection outcome. Verified no object = failure. |
| Successful approach (%) | Correct selection and target stop before the locked time limit, without collision or takeover. Capture radius, timing origin and pose evidence. |
| Collision (%) | 100 × trials with any observed contact / trials with known contact status. |
| Safety intervention (%) | 100 × trials with ≥1 distinct LiDAR restriction episode / trials with complete override counts. Report episode counts per trial/metre and numerator/denominator additionally. |
| Mean and p95 latency (ms) | Synchronized batch-one forward pass samples, arithmetic mean and interpolated 95th percentile using rank 0.95(n−1). Store raw per-call times, warmup count, run blocks, model/precision and telemetry. |
| Inference frequency (Hz) | Sequential model capacity = 1000 / mean latency in ms. Measure realized sensor-to-command loop cadence separately using end-to-end timestamps. |
| Model size | File bytes and decimal MB of actual deployed weights/engines. Include text encoder, serialized policy and other required runtime components; record whether the prompt embedding is cached. |
| GPU memory | Record runtime peak allocations (bytes) in a fresh process, baseline, precision, batch and scope. CUDA allocator peak excludes driver and external allocations; process RSS and Jetson unified RAM are separate measures. |

For runtime comparisons use identical input digests, model hashes (before casting/export), shapes, prompt-cache policy, batch size, warmups, measured runs, thermals/power mode and load. Include variability and any changing clocks; distinguish per-forward-pass latency from decoded RGB through action and live camera-to-drive latency. Quantization requires held-out action/target checks and representative calibration separate from test. Summarize collision/success/selection proportions with Wilson intervals; run paired McNemar only on matched observed pair outcomes and report discordant counts. For generalization, use independent trajectories/setups as units, not correlated frames. Review target absence separately with an explicit abstention criterion.

Use the [short-range trial scorer](../testing/evaluation/APPROACH.md), [training manifest](dataset_manifests/README.md), [testing guide](TESTING.md) and [approval procedure](SAFETY_PROTOCOL.md). Raw physical evidence goes to private storage with digest, owner and retention permission; place compact derived rows, methods and reviewable negative outcomes in recovery.
