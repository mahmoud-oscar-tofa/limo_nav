# Interfaces and integration state

| Stage | Contract and current boundary |
|---|---|
| Typed target + image | One explicit prompt and one timestamped RGB image per prediction. Public tests hold an image fixed and swap two prompts. LeLaN alone has no verified confidence signal for a missing, ambiguous or unsupported target. Withhold permission to drive when target identity/visibility is uncertain. |
| Learned policy | Frozen text encoder produces a prompt embedding. FiLM-conditioned visual encoder consumes 224×224 RGB, normalized with ImageNet statistics. Dense head predicts 24 pairs of forward v (m/s) and yaw rate w (rad/s). The model branch and variant must match the pinned weights. |
| Runtime | Process one batch of size one; cache the prompt embedding per instruction if the measured configuration does so. Log timestamp, input IDs, precision, complete action horizon and latency. Each new observation supersedes its earlier horizon. Never replay a horizon blind. |
| Requested velocity | Integration should submit only a fresh approved first pair to the configured AI input of the arbiter. The motion authority must reject missing/stale/nonfinite inputs, lost instructions, absent/ambiguous targets, source conflicts and stale camera/scan/odometry. No new hardware velocity publisher was introduced here. |
| Independent guard and base | Inspect actual mux, guard, watchdog, E-stop, subscribers and motor inhibition on each robot. An upstream watchdog cannot alone prevent retained motion on downstream link or process failure. A sensor-only DDS snapshot cannot validate motor shutdown. |
| Dataset path | Team recorder → reviewed single-trajectory MCAP → per-frame validated RGB/text/action windows → grouped split → LeLaN head fine-tune → fresh checkpoint and metadata. Independent simulator fixtures exercise data plumbing. |
| Evaluation | Separate offline latencies/bearings, safety replay and supervised approach trial sheets. Matched configurations use common prompt, start pose, distractors, runtime scope and power conditions. |

## Other branch contracts reviewed read-only

* `origin/source-limo_safety@31eccdd` contains twist_mux → /cmd_vel_mux → collision_monitor → /cmd_vel. Scan/depth polygons, timeout and watchdog are in the config, launch, and Python sources. The team watchdog emits a zero after command silence on the mux path. The historical lab guard path differs. Routes are claims about particular source revisions until observed on this robot.
* `origin/source-limo_vln_adapter@d0263b0` clamps a LightNav TwistStamped, publishes /nav/vla_cmd_vel, emits timeout zeros, and warns about stamp age. The warning path still passes the command. Direct adoption for a VLA that must reject stale input would need review.
* `origin/source-demo_recording@729bf49` includes the MCAP recorder, bag checker, TF and instruction publisher. The recorder can publish an instruction that downstream controllers act on. Configuration includes /cmd_vel; before a real collection distinguish requested expert actions, filtered commands and measured odometry by endpoint, and collect each separately. Save the guard decisions and exact prompt.
* The archived lab's navigation and mapping scripts and `origin/source-limo_mapping` are possible extensions; a historical arena map cannot establish present obstacles or pose.

Read [device configuration](ROBOT_CONFIGURATION.md) and [candidate comparison](REFERENCES.md) before integrating. The actuating integration belongs with Tofa and requires supervised validation.
