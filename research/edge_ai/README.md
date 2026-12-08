# Edge deployment and navigation metrics

The LIMO Pro’s 8 GB Orin Nano runs the robot software and inference workloads in the same memory pool. The deployment question is whether each model meets its timing and accuracy targets with the rest of the mission running. This note covers the measurements and comparisons specified in [issue #25]. Bibliographic entries are in [CITATIONS.bib](../../CITATIONS.bib).

## Jetson Orin Nano: memory and power

The camera buffers, ROS 2 nodes, CPU and integrated GPU share system RAM. Load the normal robot stack first. Record idle RAM, then run `tegrastats --interval 100` through model startup, warmup and inference. In each `RAM used/totalMB` sample, the first number is system memory in use. Report the highest sampled value, its increase over idle, and the 100 ms sampling interval. A short spike can fall between samples. On Jetson, `nvidia-smi` may report GPU memory as `N/A`. [AgileX LIMO Pro manual][agilex_limo] · [NVIDIA tegrastats guide][nvidia_tegrastats] · [LightNav Jetson field notes][lightnav_thor]

Record the active power mode with `nvpmodel -q`. The mode sets the power and performance limits. For a fixed-clock comparison, select a supported mode on the actual board, use `jetson_clocks` within that mode and record `jetson_clocks --show`. Keep the mode and cooling the same between runs. Log temperature and the input-power rail when available. Record the input-rail reading separately from the mode’s configured wattage. [NVIDIA Orin power and performance guide][nvidia_orin_power]

## YOLO26: TensorRT FP16 and INT8

Use the same YOLO26 checkpoint, batch size and input resolution for the PyTorch FP32 baseline and each TensorRT engine. With Ultralytics 8.4.0, FP16 export uses `model.export(format="engine", half=True)`. INT8 post-training export uses `model.export(format="engine", int8=True, data="limo_calibration.yaml")`. Build each engine on the deployment Jetson and save it under a distinct filename before the next export. [Ultralytics TensorRT guide, v8.4.0][ultralytics_trt]

INT8 calibration estimates activation ranges. Use representative LIMO camera frames covering the demo objects, backgrounds and lighting. Keep calibration images separate from the labeled test set. For YOLO26n and YOLO26s, measure held-out mAP50, mean and p95 latency, peak system RAM, engine size and live `/detections` rate. The project’s selection rule is at least 10 Hz with an absolute mAP50 drop of at most 0.05 from the FP32 baseline. [Ultralytics TensorRT guide][ultralytics_trt] · [Optimization criteria][issue31]

## Moonshine: FP16 speech inference

Use `AutoProcessor` and `MoonshineStreamingForConditionalGeneration` with the same Streaming Tiny checkpoint and 16 kHz mono recordings in both runs. First transcribe in FP32 on CUDA. For FP16, set the model to evaluation mode, move its weights and floating-point waveform tensors to CUDA FP16, and preserve integer attention masks and token IDs. Run greedy generation under `torch.inference_mode()` with the same token cap and decode with the same processor. Synchronize CUDA at the timing boundaries. [Transformers Moonshine Streaming guide][hf_moonshine] · [PyTorch CUDA timing][torch_cuda]

Compare the resulting **target class** for each labeled command, including rejection of unknown objects. Report whole-utterance processing latency. During the live test, also time the interval from the end of speech until the target is published. This includes voice-activity detection and the ROS node. [Speech acceptance test][issue16]

## LightNav-0: serving and memory budget

The `hf` backend uses Transformers and provides a reference waypoint trajectory. The in-process `vllm_local` backend serves repeated requests with a key/value cache. Upstream estimates approximately **10 GB** for the released 4B model’s bf16 weights and **15 GB** for one vLLM engine including cache and CUDA graphs. The explicit cache has a 2 GiB floor. In this implementation `--gpu_memory_utilization` affects the startup free-memory check; lowering the fraction does not shrink the checkpoint or its explicitly sized cache. The bf16 weights alone exceed the Orin Nano’s 8 GB. [LightNav configuration and sizing][lightnav_config]

On **AGX Thor**, upstream used a 0.60 engine memory fraction. A 1,024-entry vision cache fit alongside the engine, while 2,048 entries exceeded that budget. On a single-session replay with 640 × 360 images and a 64-frame history, median server latency was 268 ms in bf16 and 178 ms with `--quantization fp8_llm_only`. That option quantizes the language layers and keeps the vision encoder in bf16. These figures describe Thor. Orin Nano placement requires its own measurements. [LightNav AGX Thor field notes][lightnav_thor]

For a 4-bit `hf` trial, Transformers supports passing `BitsAndBytesConfig(load_in_4bit=True)` as the model’s `quantization_config`. The inspected LightNav loader explicitly requests bf16, so this trial needs a loader change and a JetPack-compatible bitsandbytes build. Validate a quantized operation on the board before loading the full checkpoint. With ROS 2, Nav2, Moonshine and YOLO26 active, record peak system RAM, waypoint rate and mean position difference to the PC bf16 predictions on the same ten clips. Issue #28 sets three on-board targets: **under 7 GB total RAM, at least 1 Hz, and at most 0.1 m mean waypoint difference**. The project fallback is a GPU host with at least 24 GB of GPU memory. [LightNav HF loader][lightnav_loader] · [Transformers 4-bit loading][hf_4bit] · [Jetson build requirements][bnb_jetson] · [Placement criteria][issue28]

## Navigation metrics

| Measure | Trial definition and calculation |
| --- | --- |
| Success rate | Fix the requested object, arrival radius, time limit and failure conditions before testing. Divide successful trials by attempted trials with known outcomes. Report the counts, including timeouts and takeovers as failures, and list trials with missing observations. |
| SPL (success weighted by path length) | For each trial, let **S** be 1 for success or 0 for failure, **L** the shortest traversable distance to the agreed goal region, and **P** the travelled distance. Average **S × L / max(L, P)** across trials with positive reference distances. A successful 4 m route with a 3 m shortest path scores 0.75. Use a mapped reference path and reliable odometry. |
| Time to goal | Time from issuing the instruction to the confirmed arrival and stop. Report the distribution for successful trials alongside the number of failures and the timeout used. |
| Interventions per run | Count distinct safety override episodes, then divide the total by the number of trials with complete safety logs, including failed trials. A sustained stop is one episode. Log the reason and report collisions separately. Treat missing safety logs as unknown. |

Use the same start poses, layouts, targets and time limits across configurations. For the expanded mission, score the search, return and guide phases separately so a failure can be traced to its phase. [Anderson et al., navigation evaluation][anderson_spl] · [LIMO-NAV evaluation protocol requirements][issue33]

[agilex_limo]: https://github.com/agilexrobotics/limo_pro_doc/blob/cfcba3a1e96653aa4af5869149f5a14920f199a8/Limo%20Pro%20Ros2%20Foxy%20user%20manual%28EN%29.md
[nvidia_tegrastats]: https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/AT/JetsonLinuxDevelopmentTools/TegrastatsUtility.html
[nvidia_orin_power]: https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html
[ultralytics_trt]: https://github.com/ultralytics/ultralytics/blob/v8.4.0/docs/en/integrations/tensorrt.md
[hf_moonshine]: https://github.com/huggingface/transformers/blob/main/docs/source/en/model_doc/moonshine_streaming.md
[torch_cuda]: https://docs.pytorch.org/docs/stable/notes/cuda.html#asynchronous-execution
[lightnav_config]: https://github.com/lightrobo/LightNav-0/blob/3015508b70fb6e30bbd66701e94c9b916dcb8df8/docs/CONFIGURATION.md
[lightnav_thor]: https://github.com/lightrobo/LightNav-0/blob/3015508b70fb6e30bbd66701e94c9b916dcb8df8/docs/JETSON_THOR.md
[lightnav_loader]: https://github.com/lightrobo/LightNav-0/blob/3015508b70fb6e30bbd66701e94c9b916dcb8df8/src/lightnav/inference/model.py
[hf_4bit]: https://github.com/huggingface/transformers/blob/4001bfd0a7a2bb1412308739784b617d325b798e/docs/source/en/quantization/bitsandbytes.md
[bnb_jetson]: https://github.com/bitsandbytes-foundation/bitsandbytes/blob/d5f8b7c5674cff350a2706606845d4f2eaab1ca7/docs/source/installation.mdx
[anderson_spl]: https://arxiv.org/abs/1807.06757
[issue #25]: https://github.com/mahmoud-oscar-tofa/limo_nav/issues/25
[issue16]: https://github.com/mahmoud-oscar-tofa/limo_nav/issues/16
[issue28]: https://github.com/mahmoud-oscar-tofa/limo_nav/issues/28
[issue31]: https://github.com/mahmoud-oscar-tofa/limo_nav/issues/31
[issue33]: https://github.com/mahmoud-oscar-tofa/limo_nav/issues/33
