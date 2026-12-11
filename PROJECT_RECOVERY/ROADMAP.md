# Milestones and acceptance

| Phase | State | Evidence delivered | Remaining gate |
|---|---|---|---|
| 0 Audit | COMPLETED | Five reference contents, repository and robot audit, requirements, provenance and recovery structure | Repeat on each robot; off-robot retention needs authorization. |
| 1 Communication/sensors | BLOCKED | Host USB/driver metadata and bounded ROS discovery; EXP_SENSOR_001 canceled in prechecks | Reviewed sensor-only bring-up, independently verified interlocks, new one-test approval; then rates, frames, age and QoS. |
| 2 Independent safety | IN_PROGRESS | Existing team mux/monitor/watchdog and legacy guard paths inspected; offline replay evidence | Resolve actual routing, prove timeout behavior and independent stop under supervision. |
| 3 Mapping | COMPLETED (scope review) | Historical maps, SLAM/Nav2 sources and team boundary documented | Any optional new mapping is a separate scope/test. No current map validation claimed. |
| 4 Navigation | IN_PROGRESS | Physical units and first-action handoff defined, offline bounded-action checks | Coordinate with Tofa for sole command authority and stopped state. |
| 5 Perception | IN_PROGRESS | RGB-to-action and cup detector replay on labeled snapshots | More views, unseen objects and absence/ambiguity handling before motion. |
| 6 Text | IN_PROGRESS | Held-fixed prompts and target-dependent actions replayed | Reliable positive target identification, missing/ambiguous target abstention and user interface integration. |
| 7 VLA | IN_PROGRESS | Actual externally fine-tuned LeLaN on Jetson, published model/weight research | Obtain authors' pretrained artifact with provenance or approved deviation; resolve target-gating limitations. |
| 8 Data/training | IN_PROGRESS | Grouped trajectory conversion, action-head training path, synthetic rehearsal | 30–60 supervised real demonstrations, split and evaluate held-out trials with Person A. |
| 9 Edge deployment | IN_PROGRESS | FP32/AMP matched measurements and output checks on current Jetson | Benchmark local fine-tune under locked conditions, validate export precision and investigate calibration. |
| 10 Integration | IN_PROGRESS | Offline policy→action evidence, failure tests; current live topics unknown | Attach only after input/guard freshness and watchdog verification, then supervised end-to-end trial. |
| 11 Evaluation | IN_PROGRESS | Trial scorer, fixed metrics and reproducible offline records | Three deployment configurations, repeated matched supervised trials, all nine metrics and complete raw records. |

Critical path: recover the author weights in parallel with a reviewed sensor/guard configuration. Validate stationary sensing under a new approval, then seek separate supervised safety and teleop approvals. Only after controls and expert labels are validated, collect the corpus, fine-tune, benchmark the same held-out inputs and run matched physical trials. Optional voice, full SLAM and exploration do not block these milestones.
