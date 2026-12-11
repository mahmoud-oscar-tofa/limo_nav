# LIMO-NAV recovery

**Current milestone.** Real RGB/text LeLaN inference, FP32/FP16 benchmarking and a TensorRT export ran on the Orin Nano using the Stanford Mobiπ checkpoint. The original author checkpoint, real LIMO fine-tune and closed-loop trials remain open. The only approved stationary attempt was canceled at precheck. Start with [handover](HANDOVER.md), [results](RESULTS.md) and [current blockers](FAILURE_REGISTRY.md).

| Need | Source |
|---|---|
| User authority and academic scope | [Operating agreement](../AGENTS.md) · [Full specification](PROJECT_OPERATING_SPEC.md) · [Academic requirements](PROJECT_SPEC.md) · [Traceability](REQUIREMENTS_TRACEABILITY.md) |
| State and ownership | [Roadmap](ROADMAP.md) · [Progress](PROGRESS.md) · [Contributions](TEAM_CONTRIBUTIONS.md) · [Changes](CHANGELOG.md) |
| Restore a working checkout | [Setup](SETUP_GUIDE.md) · [Dependencies](DEPENDENCIES.md) · [Artifacts](ARTIFACT_MANIFEST.md) · [Reference inventory](REFERENCE_INVENTORY.md) · [Commands](COMMANDS.md) |
| Understand the robot and software | [Architecture](ARCHITECTURE.md) · [Robot configuration](ROBOT_CONFIGURATION.md) · [Environment audit](ENVIRONMENT_AUDIT.md) · [Compatibility](ENVIRONMENT_COMPATIBILITY.md) |
| Reproduce scientific results | [Benchmark measurements](benchmark_results/README.md) · [Plot](analysis/edge_latency.png) · [Experiment index](EXPERIMENT_INDEX.md) · [Scientific protocol](EXPERIMENT_PROTOCOL.md) · [Tests](TESTING.md) |
| Recover model and data workflow | [Model manifest](model_manifests/lelan.md) · [Dataset contract](dataset_manifests/README.md) · [Recording handoff](dataset_manifests/recording.md) |
| Continue safely | [Safety procedure](SAFETY_PROTOCOL.md) · [Approval register](TEST_APPROVALS.md) · [Troubleshooting](TROUBLESHOOTING.md) |
| Defend the engineering decisions | [Technical decisions](DECISIONS.md) · [Evidence-based changes](IMPROVEMENT_HISTORY.md) · [Research](REFERENCES.md) · [Phase reports](phase_reports/) |

The input archives, raw private assets, model binaries, engines and synthetic rehearsal checkpoint remain outside Git. Their manifests identify storage, hashes, versions and recovery paths. The user approved saving the reviewed code and compact evidence to origin/Mahmoud_Dev. The five original supplied files must stay local.
