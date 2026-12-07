# Research: LightNav-0, YOLO26, Moonshine, localization

Owner: Oscar. Issue O1. Sources are listed in `CITATIONS.bib` (keys in brackets below).

Checked on 3 December 2026. Model releases change quickly, so re-check versions and licences before the final demo.

## 1. LightNav-0

**What it is.** LightNav-0 is a compact navigation model from Light Origins. It is built on Qwen3-VL-4B-Instruct and adds no navigation-specific heads. It takes a compressed history of egocentric RGB frames and a language instruction, and outputs pointing tokens followed by three RVQ action tokens that decode to ten SE(2) waypoints [lightnav_paper, lightnav_hf].

**Repos and files.**
- Model weights: `LightOriginsHQ/LightNav-0` on Hugging Face, Apache-2.0 [lightnav_hf].
- Code: the LightNav-0 GitHub repo (inference, serving, evaluation). Its quick start uses `pip install -e ".[vllm,video]"` [lightnav_repo].
- The model card gives a different install line: `pip install "lightnav[vllm,video] @ git+https://github.com/lightrobo/LightNav-0"`. The two URLs differ (`lightorigins` vs `lightrobo`). **Open point:** confirm the correct repo before O6 starts.
- Action tokenizer bundle (`action_tokenizer/`, codebooks `codebook_l{0,1,2}.npy`, 3 × 256 codes, horizon 10) is in the model repo [lightnav_hf].

**Prompt templates and history.** Source file `src/lightnav/prompts.py` holds the prompt templates (per the issue description; file not yet read, so check it in the repo). Frame history is compressed by the SlowFast module (`slowfast.py`). Per the paper, the compressor runs after the vision transformer under pixel budgets of 256K, 576K and 1M [lightnav_paper]. Released frame input is 256 × 448 at 4 fps [lightnav_gguf].

**Pointing and action tokens.** Navigation output = dual-channel pointing tokens, then three RVQ action tokens `<act_l0_*>`, `<act_l1_*>`, `<act_l2_*>` [lightnav_paper]. Pointing token names (`<apos_*>`, `<opos_*>`) are taken from the issue description; confirm them in `prompts.py` or the tokenizer config.

**Config and deploy.** `eval_config.json` is in the repo. `robot_deploy` contains `vln_client` and `vln_mpc`, plus a prompt guide. Both are described in the issue and need a check in the repo.

**Fine-tuning needs (to check in the repo).**
- Training targets: pointing and action tokens (see above). Waypoint spacing must match the released checkpoint (the issue says the same spacing as the checkpoint, so measure it from the shipped `eval_config.json` or the decoder).
- GPU memory: the model is 4B parameters. LoRA on a 4B model with bf16 and gradient checkpointing is in the range that the O9 plan assumes (≥ 24 GB GPU). Verify with a real run.

**Size.** GGUF quantizations exist (BF16 about 8.9 GB; Q4_K_M about 2.7 GB) [lightnav_gguf]. This matters for M4 (on-board vs. GPU host).

**Licence.** Apache-2.0 for the model and repo [lightnav_hf, lightnav_gguf]. Keep `LICENSE` and a `NOTICE` when copying `robot_deploy` (see O7).

## 2. YOLO26

**What it is.** YOLO26 is the Ultralytics detector family used in this project, with COCO-pretrained detection, segmentation and pose models [yolo26_hf, yolo26_pypi].

**Sizes.** Detection models come in n, s, m, l and x. The issue plans on `yolo26s.pt` (default) and `yolo26n.pt` (M5 baseline). COCO has 80 classes; the demo classes `bottle`, `cup`, `backpack`, `laptop` and `chair` are all COCO classes [yolo26_hf].

**API (Ultralytics).**
- Load: `from ultralytics import YOLO; model = YOLO("yolo26s.pt")`.
- Predict: `model("image.jpg")` or CLI `yolo predict model=yolo26n.pt source=...`.
- Track: tracking works with Detection, Segmentation and Pose models [yolo26_gh].
- Train: `yolo train model=yolo26s.pt data=limo_objects.yaml epochs=50` (the command in O3).
- Validate: `model.val()` gives mAP50-95. mAP50 is also reported in the validation output.
- Export: `model.export(format="engine", half=True)` for TensorRT FP16, `int8=True` with calibration data for INT8. Export arguments and formats are on the Ultralytics export page [yolo26_export].

**Speed on the Jetson.** Ultralytics reports T4 TensorRT10 latency. Jetson numbers are not in the sources and need to be measured in M3/M7.

**Licence.** YOLO26 is listed as **AGPL-3.0** on the model card [yolo26_hf]. This matters for a project that is published or deployed: an enterprise licence exists from Ultralytics. **Open point:** check with the team and the course rules whether AGPL-3.0 is acceptable for this project.

**Ultralytics version.** The PyPI page shows several recent releases. Pin one exact version in `setup_jetson.sh` (M2).

## 3. Moonshine Streaming Tiny

**What it is.** Moonshine Streaming Tiny is an English streaming ASR model, based on Moonshine V2, with a sliding-window attention encoder for low time-to-first-token [moonshine_hf, moonshine_v2_card].

**Input.** 16 kHz mono float waveform, up to 30 s per clip [moonshine_synaptics].

**Size.** About 27–34 M parameters. Sources differ (27M on the Synaptics card, 34M on a derived model card). Use the size from the model file we download and measure it.

**Usage with transformers.**
```python
from transformers import AutoProcessor, MoonshineStreamingForConditionalGeneration
model = MoonshineStreamingForConditionalGeneration.from_pretrained("moonshine-ai/moonshine-streaming-tiny")
processor = AutoProcessor.from_pretrained("moonshine-ai/moonshine-streaming-tiny")
```
The model card says to install `transformers` from git ("Moonshine Streaming needs it" in M2). Pass audio with `sampling_rate=16000`.

**Caveats (from the model cards).**
- The Transformers code path does not yet do fully efficient streaming. It uses flash-attention sliding windows when available [moonshine_hf].
- Like other seq2seq ASR models it can hallucinate or repeat phrases on short or noisy audio [moonshine_hf]. The command filter in O2 (`find`, `where is`, `look for`) helps reduce this.
- English only [felixem_card].

**Generation length.** The model card says to limit `max_length`. Read the exact recommended value from the model card before O2 starts.

**Licence.** MIT on the Synaptics compiled model card and the derived cards [moonshine_synaptics, felixem_card]. Check the licence on the original `moonshine-ai` card before the final presentation.

## 4. Back-projection and transform to `map`

**Pinhole model.** A pixel `(u, v)` with depth `Z` back-projects to a 3D point in the camera frame with the intrinsics `fx, fy, cx, cy`:
- `X = (u - cx) * Z / fx`
- `Y = (v - cy) * Z / fy`
- `Z = Z`

This is the standard pinhole model, as used by `image_geometry::PinholeCameraModel` in ROS [ros_pinhole]. The intrinsics come from `/camera/color/camera_info` (a `sensor_msgs/CameraInfo` message), where `K = [fx 0 cx; 0 fy cy; 0 0 1]` [ros_pinhole, pinhole_formula]. Use the calibrated rectified intrinsics for the color stream, because depth is aligned to color in T2.

**Frames and TF.** The point is in the camera optical frame. Transform it to `base_link` and then `map` with TF2 (T2 publishes `base_link → camera_link` as a static TF; the optical-frame rotation must be correct). The transform chain `map → odom → base_link → camera_link` is handled by slam_toolbox and the robot driver.

**Depth.** Depth is in metres, aligned to colour (T2). Ignore zero values and values outside 0.3–4.0 m, as in the O4 plan.

## 5. Open points and next steps

1. Confirm the correct LightNav-0 repository (`lightorigins` vs `lightrobo`) and the exact install command.
2. Read `prompts.py`, `slowfast.py`, `eval_config.json` and `robot_deploy` in the LightNav-0 repo and fill in the exact prompt and token names.
3. Confirm the YOLO26 licence (AGPL-3.0) is acceptable for the project.
4. Confirm the Moonshine `max_length` recommendation and licence on the original card.
5. Measure the waypoint spacing used by the released checkpoint (needed for O8).

Once these are checked, O1 is closed when each section above has its sources (this file and `CITATIONS.bib`).