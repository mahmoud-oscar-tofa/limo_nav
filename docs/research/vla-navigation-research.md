# LIMO-NAV Technical Research: Vision-Language Navigation & Fine-Tuning Strategy

**Author:** Person A (Vision-Language Model & Fine-Tuning Track)  
**Target Platform:** AgileX LIMO Pro (NVIDIA Jetson Orin Nano 8GB, ROS 2)  
**Objective:** Short-range, language-conditioned object navigation (e.g., *"Find a water bottle"*)

---

## 1. Architecture Overview & Model Comparison

To solve short-range, open-vocabulary object navigation on an edge-compute platform, three distinct navigation architectures were evaluated: **ViNT** (pure visual goal-conditioned navigation), **LeLaN** (lightweight language-conditioned navigation), and **LightNav-0** (auto-regressive Vision-Language-Action foundation model).

### Architectural Breakdown

* **ViNT (Visual Navigation Transformer):**
  * **Backbone & Visual Encoders:** Dual EfficientNet-B0 encoders ($\psi$ for current/past observations, $\phi$ for goal images) tokenize RGB frames into 512-dimensional embeddings. Relative goal features are computed by fusing the current observation and target goal image tokens.
  * **Sequence Modeling:** A lightweight 4-layer decoder-only Transformer ($n_L = 4, n_H = 4, d_{FF} = 2048$) processes $P + 2$ positional-encoded tokens.
  * **Language Processing:** **None natively.** ViNT is strictly image-goal conditioned. Supporting natural language requires an external subgoal proposal module (e.g., pairing ViNT with an image-diffusion model or CLIP-based topological graph lookup).

* **LeLaN (Learning Language-conditioned Navigation):**
  * **Backbone & Visual Encoders:** Uses an EfficientNet-B0 encoder to process historical observations alongside a **ResNet-FiLM** (Feature-wise Linear Modulation) encoder for the current RGB frame.
  * **Language Processing:** Text prompts are encoded via a frozen **CLIP text encoder**. Visual-language grounding happens early via FiLM conditioning (modulating ResNet feature maps with text embeddings) followed by self-attention and Transformer fusion layers.
  * **Training Paradigm:** Distills navigation affordances from foundation models (SAM, CogVLM, GPT-3.5, and NoMaD) on action-free in-the-wild videos, yielding an ultra-compact edge policy.

* **LightNav-0 (`LightOriginsHQ/LightNav-0`):**
  * **Backbone & Visual Encoders:** Built on **Qwen3-VL-4B-Instruct** (~4B parameters). Incoming RGB frames pass through the Qwen3-VL Vision Transformer (ViT) followed by a **SlowFast token compressor** (operating under configurable pixel budgets of 256K–1M with timestamp tokens) to bound context length across temporal histories.
  * **Language & Spatial Reasoning:** Leverages full LLM auto-regressive reasoning. Before outputting motor commands, the model generates **dual-channel pointing tokens** (grounding affordance waypoints and target object coordinates in 2D pixel space).
  * **Action Decoding:** Emits three **Residual Vector-Quantized (RVQ)** action tokens (from a $3 \times 256$ codebook) which decode into a 10-step SE(2) local trajectory chunk $[x_{\text{fwd}}, y_{\text{lat}}, \Delta\psi]$.

### Comparative Matrix

| Feature / Metric | ViNT | LeLaN | LightNav-0 (`LightOriginsHQ/LightNav-0`) |
| :--- | :--- | :--- | :--- |
| **Core Architecture** | Dual EfficientNet-B0 + 4-layer Transformer Decoder | EfficientNet-B0 + ResNet-FiLM + CLIP + Transformer | Qwen3-VL-4B (ViT + SlowFast Compressor + LLM + RVQ) |
| **Visual Input Resolution** | $85 \times 64$ or $160 \times 120$ RGB | $224 \times 224$ RGB | $256 \times 448$ RGB (configurable pixel budgets) |
| **Temporal Context** | Current frame + $P=5$ past frames + 1 goal image | Current frame + historical observation stack | SlowFast compressed history stream at 4 Hz |
| **Language Input** | Not supported natively (requires external VLM/graph) | Free-form text via frozen CLIP text encoder | Full natural language prompt + spatial/direction cues |
| **Model Output** | Temporal distance $d$ + $H=5$ normalized $(x, y)$ waypoints | Continuous 2D velocity commands $(v, \omega)$ or local waypoints | Dual pointing tokens + 3 RVQ tokens $\rightarrow$ 10 SE(2) waypoints |
| **Parameter Count** | ~31M parameters | ~35M – 45M parameters | ~4.0B parameters (Qwen3-VL-4B backbone) |
| **Jetson Orin Nano (8GB) Real-Time Suitability** | **High** (>30 Hz in FP16), but lacks native text conditioning | **Optimal** (~20–40 Hz on Orin; explicitly benchmarked on Jetson Orin) | **Low / Constrained** (4B FP16 requires ~8GB VRAM alone; requires INT4/GGUF quantization or remote GPU offload via WebSocket) |

---

## 2. Fine-Tuning Requirements & Dataset Structure

With a constrained custom dataset of **30 to 60 teleoperated demonstrations**, training from scratch is impossible and naive fine-tuning will cause catastrophic forgetting.

### Data Extraction & Synchronization Pipeline (`rosbag2` $\rightarrow$ Training Format)

Raw ROS 2 bags (`.mcap` or `.db3`) recorded on the LIMO Pro must be processed into time-aligned trajectories before training:

1. **Topic Selection:**
   * RGB Stream: `/camera/color/image_raw` (Orbbec Astra / Dabai RGB stream)
   * Odometry / Ground Truth Pose: `/odom` (`nav_msgs/msg/Odometry`)
   * Teleop Commands (optional reference): `/cmd_vel` (`geometry_msgs/msg/Twist`)
2. **Temporal Synchronization & Downsampling:**
   * Use `rosbags` (Python library, zero ROS installation required on the training workstation) to read messages.
   * Downsample trajectories to a uniform control frequency matching the target model: **4 Hz** ($\Delta t = 0.25\text{s}$) for LightNav-0 or **10 Hz** ($\Delta t = 0.10\text{s}$) for LeLaN.
   * Associate each RGB frame timestamp $t_k$ with the nearest `/odom` pose $T_{w}^{r}(t_k) \in SE(2)$ via linear/SLERP interpolation within a max tolerance of $20\text{ms}$.
3. **Ego-Centric Trajectory Label Computation:**
   * Rather than regressing noisy raw joystick `/cmd_vel` spikes, compute clean future waypoints from odometry. For frame $t_k$, transform the next $H=10$ future robot poses $\{T_{w}^{r}(t_{k+1}), \dots, T_{w}^{r}(t_{k+10})\}$ into the current robot-local frame:
     $$\Delta T_{k \rightarrow k+i} = \left(T_{w}^{r}(t_k)\right)^{-1} T_{w}^{r}(t_{k+i}) = \begin{bmatrix} \Delta x_i, \Delta y_i, \Delta \psi_i \end{bmatrix}$$
   * **Action Tokenization (LightNav-0):** Map each $(10, 3)$ waypoint chunk through the pre-trained `action_tokenizer` RVQ codebooks (`codebook_l0..l2.npy`) via nearest-neighbor Euclidean lookup to obtain ground-truth discrete RVQ token IDs.
   * **Pointing Labels (LightNav-0):** Run an off-the-shelf open-vocabulary detector (e.g., GroundingDINO or YOLO26) offline on the training frames to extract 2D bounding-box centers $(u_{\text{obj}}, v_{\text{obj}})$ for the target object and project the $t_{k+5}$ waypoint onto the image plane via camera intrinsics $K$ for $(u_{\text{aff}}, v_{\text{aff}})$.
4. **Directory & Manifest Structure (JSONL / Parquet):**
   ```text
   limo_nav_dataset/
   ├── episodes/
   │   ├── ep_0001/
   │   │   ├── rgb/                # 000000.jpg ... 000085.jpg (undistorted, 16:9 or padded)
   │   │   └── trajectory.parquet  # timestamp, x, y, yaw, future_waypoints_10x3, rvq_tokens
   │   └── ...
   └── train_manifest.jsonl        # {"episode_id": "ep_0001", "instruction": "Find a water bottle", "frames": [...]}
   ```

### Fine-Tuning Strategy for 30–60 Demonstrations

* **Preventing Overfitting:**
  * **For LightNav-0 (4B VLM):** **Freeze the Vision Tower (ViT)** completely so open-vocabulary object recognition does not degrade. Apply **LoRA (Low-Rank Adaptation)** strictly to the LLM attention and MLP projection layers (`q_proj`, `k_proj`, `v_proj`, `o_proj`, `gate_proj`, `up_proj`, `down_proj`) while keeping the embedding rows for the RVQ action tokens trainable.
  * **For LeLaN (~40M):** Freeze the CLIP text encoder and EfficientNet/ResNet backbones; fine-tune only the FiLM conditioning layers, Transformer fusion blocks, and action prediction MLP head.
  * **Data Augmentation:** Apply heavy photometric jitter (brightness, contrast, hue) and random horizontal image flipping—**remembering to negate lateral waypoints ($\Delta y \rightarrow -\Delta y$), yaw ($\Delta\psi \rightarrow -\Delta\psi$), and mirror directional words ("left" $\leftrightarrow$ "right")** in the prompt. Mix 30–60 LIMO episodes at a **1:4 ratio** with public indoor navigation samples (e.g., GO Stanford / R2R subset) to preserve generalization.
* **Loss Functions & Recommended Hyperparameters:**
  * **LightNav-0:** Standard Auto-Regressive Cross-Entropy Loss computed exclusively on the assistant response tokens (pointing coordinates + 3 RVQ action tokens), masking out system/user prompt tokens.
    * *LoRA Config:* `r = 16`, `lora_alpha = 32`, `lora_dropout = 0.1`
    * *Optimizer:* AdamW (`weight_decay = 0.05`, `lr = 1e-4` with cosine decay and 10% warmup)
    * *Batch Size / Schedule:* Effective batch size `16` (batch `2` $\times$ `8` gradient accumulation steps), `3–5 epochs` maximum (early stopping on a 10-episode held-out validation split).
  * **LeLaN:** Weighted multi-task loss combining smooth L1 / MSE waypoint regression ($\mathcal{L}_{\text{goal}}$), obstacle collision penalty ($\mathcal{L}_{\text{col}}$), and temporal velocity smoothness ($\mathcal{L}_{\text{smooth}}$), trained with AdamW (`lr = 3e-4`, `weight_decay = 1e-2`, `15–20 epochs`).

---

## 3. Integration Trade-Off: End-to-End VLA vs. Modular Pipeline

### Architectural Comparison

1. **End-to-End VLA (LightNav-0 / LeLaN $\rightarrow$ Controller):**
   * *Pipeline:* RGB Frames + Instruction $\rightarrow$ Neural Policy $\rightarrow$ Local SE(2) Waypoints $\rightarrow$ Pure Pursuit / DWB velocity tracker $\rightarrow$ `/cmd_vel`.
   * *Pros:* Handles relational spatial semantics (*"the bottle next to the backpack"*), requires no manual coordinate transforms or depth calibration during inference, and naturally learns smooth approach trajectories.
   * *Cons:* **Safety-blind to low obstacles** outside the narrow camera FOV or transparent/reflective surfaces; high latency on Jetson Orin Nano (4B VLM inference takes ~350–800 ms per step even quantized, limiting control loops to ~1–2 Hz); black-box failure modes during live evaluation.

2. **Modular Pipeline (Moonshine STT + YOLO26 + Depth $\rightarrow$ ROS 2 Nav2):**
   * *Pipeline:* Voice (`Moonshine`) $\rightarrow$ Target Class Extraction $\rightarrow$ `YOLO26` 2D Detection $\rightarrow$ Aligned Depth (`/camera/depth/image_raw`) + Camera Intrinsics $K$ $\rightarrow$ `tf2` Transform to `map`/`odom` (`PoseStamped`) $\rightarrow$ **ROS 2 Nav2** (`navigate_to_pose`).
   * *Pros:* Sub-50 ms perception latency (>20 FPS on Jetson Orin Nano with TensorRT FP16); deterministic metric 3D goal coordinates; native integration with Nav2 costmaps, recovery behaviors, and **2D LiDAR (EAI X2L)** collision avoidance.
   * *Cons:* Limited to object classes supported by the detector (unless paired with an open-vocabulary detector or VLM fallback); fails if depth sensor returns `NaN` on glossy/transparent objects (e.g., clear plastic water bottles).

### Architectural Recommendation for the LIMO Pro

**Recommended Approach: Modular Pipeline (`Moonshine + YOLO26 + RGB-D + Nav2`) as the Primary Production System, with LightNav-0 / LeLaN as a Research / Hybrid Fallback.**

* **Compute & Memory Realism:** The Jetson Orin Nano has **8 GB of unified CPU/GPU RAM**. Running ROS 2, Nav2, LiDAR drivers, RGB-D camera nodes, Moonshine STT, and a 4B-parameter VLM simultaneously on-device causes severe memory swapping or OOM crashes unless LightNav-0 is offloaded over Wi-Fi to an external workstation GPU via WebSocket. A modular TensorRT FP16 stack (`YOLO26` + `Moonshine`) consumes <2.2 GB VRAM total and runs cleanly on-device at real-time rates.
* **2D LiDAR Safety Integration:** The AgileX LIMO Pro is equipped with an EAI X2L 2D LiDAR mounted low on the chassis. Feeding raw end-to-end neural waypoints directly into `/cmd_vel` bypasses obstacle inflation layers. Routing the 3D-projected object pose into **Nav2's `NavigateToPose` action server** guarantees that the local planner (DWB / Regulated Pure Pursuit) dynamically avoids chair legs, walls, and people using the 2D LiDAR costmap while approaching the target.
* **Handling Transparent Bottles (Edge Case):** Because stereo/structured-light depth cameras often drop pixels on clear water bottles, project the 2D bounding-box bottom-center pixel $(u, v_{\max})$ onto the ground plane ($Z = 0$) using camera extrinsics as a fallback whenever median bounding-box depth is invalid (`NaN` or $0$).

---

## 4. Action Plan & Baseline Recommendation

### Primary Baseline Recommendation

* **For On-Device Edge Execution & Reliability:** **Modular `YOLO26` (TensorRT FP16) + Depth Projection + ROS 2 Nav2** is recommended as the primary system baseline to guarantee deterministic demos and LiDAR-safe navigation.
* **For the End-to-End Neural Navigation Baseline:** **LeLaN** is recommended as the primary *on-device* neural baseline (runs at >20 Hz natively on Orin Nano without network dependencies), while **LightNav-0** should be deployed as a **client-server VLA baseline** (running inference on an external RTX GPU via LightNav-0's built-in WebSocket server `ws://<gpu-host>:8050` and streaming SE(2) waypoints to the LIMO Pro).

### Pre-Training & Edge Deployment Checklist

#### 1. Training Workstation Environment (x86_64 Linux + CUDA GPU $\ge$ 24GB VRAM for LightNav-0 LoRA)
- [ ] **Python & PyTorch:** Python `3.11` with `torch>=2.5.0` and `torchvision` compiled against CUDA `12.4+`.
- [ ] **Core Hugging Face & LoRA Stack:**
  ```bash
  pip install "transformers>=4.49.0" "peft>=0.14.0" "accelerate>=1.2.0" "bitsandbytes>=0.45.0" safetensors
  ```
- [ ] **ROS Bag Extraction (No ROS 2 install needed on training server):**
  ```bash
  pip install rosbags opencv-python-headless scipy pyarrow pandas
  ```
- [ ] **LightNav-0 Specific Dependencies:** Clone `lightorigins/LightNav-0` and verify `action_tokenizer/` (`codebook_l0.npy`, `codebook_l1.npy`, `codebook_l2.npy`) and `eval_config.json` are downloaded alongside the checkpoint.

#### 2. Jetson Orin Nano (8GB) Edge Hardware & Software Constraints
- [ ] **JetPack & CUDA Alignment:** Verify JetPack version (`cat /etc/nv_tegra_release` — JetPack 6.x / L4T R36.x recommended for Python 3.10+ and CUDA 12.2/12.6). **Never** install standard PyPI PyTorch wheels on Jetson; install NVIDIA's pre-built `aarch64` Jetson wheels (`jp6/cu126`).
- [ ] **Power Mode & Swap Configuration:**
  - Set Jetson power mode to maximum (`sudo nvpmodel -m 0 && sudo jetson_clocks`).
  - Configure at least **8 GB of NVMe swap** (`fallocate -l 8G /swapfile`) to prevent OOM kills during model initialization and ROS 2 compilation.
- [ ] **Precision & Quantization:**
  - Export `YOLO26` and `LeLaN` backbones to **TensorRT FP16** (`half=True`)—Orin Nano lacks native FP8 Tensor Cores, and FP32 halves throughput while doubling VRAM usage.
  - If running `LightNav-0` locally on the Orin Nano instead of WebSocket offloading, use **4-bit quantization (AWQ / GGUF Q4_K_M)** and cap the SlowFast visual pixel budget to `256K` to stay within the ~5.5 GB usable GPU memory ceiling (accounting for Ubuntu + ROS 2 overhead).
- [ ] **Camera Aspect Ratio & Calibration:** Ensure `camera_info` (`/camera/color/camera_info`) intrinsics match the exact inference resolution (e.g., $640 \times 480$ or $256 \times 448$), and pass `--aspect_mode keep` if using LightNav-0 so non-16:9 Orbbec frames are padded rather than distorted.
