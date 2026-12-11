# Resume Mahmoud's LIMO-NAV work from a new SSH session

**State at 11 December 2026, Asia/Shanghai.** The last real observation on `limo003367` produced eight frame-bound LeLaN decisions using a continuing camera stream and live LiDAR. All eight passed the configured timing checks and returned STOP. All four observation processes exited and released the sensors. The next physical milestone is a supervised bench check of the actual chassis stop and loss-of-command behavior. First establish which independent stop is available on this particular unit and how the lab contains the chassis for that check. [Stationary commissioning report](phase_reports/stationary_commissioning.md) · [Chassis readiness](analysis/chassis_stop_readiness.md) · [Observed release](experiments/EXP_STREAM_021/live-20261211T123010Z-82q3cr1p/postcheck.json)

**Later scanner-only commissioning result.** A scanner-only test on limo003367 obtained 51 full-width scans with 63–87 valid rear returns per scan. All 51 triggered the existing turn stop on a near return (0.03–0.06 m). The forward gap remained above 5° on every scan. The source of those near returns and physical braking are open. On the next login, replay both records and identify the origin of the close returns before proposing a mask. The next drive-capable milestone still requires a supervised contained bench and a verified local stop. [Stock-profile replay](experiments/EXP_COVERAGE_022/procedure.md) · [Expanded-profile physical test](experiments/EXP_SCAN_WIDTH_023/procedure.md)

Mahmoud completed the stationary rear-target test. At the entered 60 cm, 0/51 baseline scans and 0/52 panel scans met the three-beam target criterion. Close rear returns persisted in 47/51 and 50/52 scans. The operator first described almost 100 cm, so actual placement is uncertain. Replay at 100 cm also gave zero supported scans. Both release checks passed. [Recorded outcome](experiments/EXP_REAR_TARGET_024/procedure.md#operator-run-on-11-december)

The [five-stage final integration plan](FINAL_INTEGRATION.md) includes one command to rehearse text grounding, YOLO and LeLaN, mapping, obstacle handling and Nav2 navigation. The [025 experiment](experiments/EXP_INTEGRATION_025/procedure.md) verified a detected cup, three rejected requests, a generated map, direct and detour paths, and an impassable barrier. Model inference used archived real images. Tracking and mapping used a synthetic room. The physical integration milestone remains open.

The [black-box round trip and real dashboard](experiments/EXP_BOX_RETURN_026/procedure.md) add a bounded out-of-view search, stop at the box and return to the saved start in simulation. The real camera viewer runs over SSH port 8766. Physical driving is pending commissioning.

On this Jetson, start a five-minute live sensor session with `LIMO_SENSOR_SECONDS=300 bash testing/integration/final_test.sh sensors` from the private checkout. Open the dashboard on the laptop's forwarded port 18766. The terminal prints rates, acquisition ages and the matched detector observation. The mission command requires a running chassis, navigation and mapping graph. [Full terminal and viewer commands](experiments/EXP_FINAL_029/procedure.md#start-the-live-dashboard-and-sensor-streams)

## 1. Find the correct checkout

A new terminal or Remote-SSH window on the **same Jetson** can reuse the files on its disk. The previous shell's environment, current directory, GUI session and running processes are session-specific. On a **different computer**, start with the published Git branch and replay the numeric records. GPU inference, camera capture and chassis work each require additional hardware or assets. Use your existing authorized SSH access or the lab's current connection instructions. Credentials and connection endpoints belong with the lab.

On the December test Jetson the private checkout was `/home/student/limo_nav_mahmoud_session`. The separate `/home/student/limo_nav` checkout held the five original supplied files and was used by other sessions. Both checkouts share the host's devices and Docker daemon. Open the private checkout in your IDE. Run the following in a fresh shell on that host.

```bash
cd /home/student/limo_nav_mahmoud_session
hostname
id -un
pwd -P
stat -c '%U %a %n' .
git rev-parse --show-toplevel
git branch --show-current
git remote get-url origin
git status --short --branch
git worktree list
git log -1 --format='%H %s'
```

The expected host for the recorded hardware is `limo003367`, the local worktree owner was `student`, the branch is **`Mahmoud_Dev`** with that capitalization, and the repository is **`https://github.com/mahmoud-oscar-tofa/limo_nav.git`**. Preserve local changes and any occupied workspace. The earlier published base `2c283be2e0b202f9082fa290ce66c932dfc38791` appears in the historical prechecks. To find the current published revision, compare the first field from the remote query with the local HEAD. If they differ, examine local work and the remote history before deciding which tree to work in.

```bash
git ls-remote --heads origin refs/heads/Mahmoud_Dev
git rev-parse HEAD
```

On a different authorized computer, or when the only existing checkout is occupied, create a private clone in a new directory. A newly generated parent avoids collisions. This fetches the project source and published numeric evidence and leaves the branch selected. Run all subsequent commands from its root.

```bash
resume_parent=$(mktemp -d "$HOME/limo-nav-resume.XXXXXXXX")
git clone --branch Mahmoud_Dev --single-branch https://github.com/mahmoud-oscar-tofa/limo_nav.git "$resume_parent/project"
cd "$resume_parent/project"
git branch --show-current
git status --short --branch
git log -1 --format='%H %s'
```

Some **private ROS fixtures** also read the team's safety YAML from a historical Git object. The three portable replay checks below work without that object. To reproduce EXP_REARM_015 from a single-branch clone, acquire the team ref **in your private clone** if the object is absent. This fetch leaves the working branch and teammates' worktrees intact. Verify the pinned file before running the isolated test. EXP_STOP_DDS_011 and EXP_STOP_INTERLOCK_012 accept a repository path containing the same object. [Fixture inputs](experiments/EXP_REARM_015/procedure.md)

```bash
team_yaml=31eccddbd87135e599020cf522773e7e8b20f2d9:source/limo_safety/config/collision_monitor.yaml
if ! git cat-file -e "$team_yaml"; then
    git fetch origin refs/heads/source-limo_safety
fi
git cat-file -e "$team_yaml"
```

## 2. Verify evidence before starting services

These commands read repository files. A workstation with Python 3.8+ can use them without model weights, a robot connection, a ROS graph or a GPU. Python's default assertion checks must be enabled.

```bash
python3 -B PROJECT_RECOVERY/experiments/EXP_TARGET_019/verify.py fixture live-20261211T122615Z
python3 -B PROJECT_RECOVERY/experiments/EXP_STREAM_021/verify.py \
  PROJECT_RECOVERY/experiments/EXP_STREAM_021/live-20261211T123010Z-82q3cr1p
python3 -B PROJECT_RECOVERY/experiments/EXP_SOURCE_017/replay.py | sha256sum
```

Expected results are `fixture verified` and `live-20261211T122615Z verified` for 019, eight timely decisions, 51 accepted scans and zero publications for 021, and SHA-256 `c09348e7f90dd3614a8bc37b0c47298751c84010604f37c1816bbf3f72b32f23` for 017. The replay uses the original logged scan arrivals and decision times. It cannot supply fresh observations or reconstruct the discarded pixels. [019 verification](experiments/EXP_TARGET_019/verify.py) · [021 verification](experiments/EXP_STREAM_021/verify.py) · [Three cold starts and their replay](experiments/EXP_SHADOW_014/reproduce.md)

For the full file-based regression suite on the same Jetson, reuse the private packages from the previous session. On a different machine use its own compatible private package environment. Count reported test cases and check for skipped MCAP coverage before comparing totals. The publication run on 11 December passed 113 tests across seven discovery groups, including four tests of the publication guard. [Dependencies](DEPENDENCIES.md) · [Publication test transcript](test_logs/20261211-publication-tests.txt)

```bash
PYTHONPATH=/home/student/.local/share/limo-nav-offline-20261211/packages \
  bash PROJECT_RECOVERY/scripts/run_offline_tests.sh
```

## 3. Recover external assets when a task needs them

| Resource | Location on the December Jetson | Recovery on a different host |
|---|---|---|
| Five original supplied references | `/home/student/limo_nav` held the two PDFs, two named ZIPs and the extensionless ZIP. | Keep these originals at their local location as Mahmoud requested. Their filenames, sizes and checksums are in the [reference manifest](evidence/references/sources.json). Most published evidence can be replayed independently. Work requiring original content needs access to a separately authorized local copy. |
| Original source weights for the executed model | `/home/student/limo-edge-artifacts.vaDkd2GH/lelan_finetuned.pth`. The same parent holds the pinned LeLaN and CLIP trees, private deps and public benchmark inputs. | The [model manifest](model_manifests/lelan.md) gives the Stanford download, full hash, sizes, pinned source revisions and preparation commands. This checkpoint was already fine-tuned outside the project. Mahmoud did not have the authors' original single-frame weights. The authors' baseline and this project's real-data fine-tune remain open. |
| Compact CLIP FP32 text encoder | `/home/student/.local/share/limo-hybrid-profile.vwga5JqU/text-eager/clip_text_fp32.pth` | Re-export the eager text state dictionary from the verified source weights and check parity. The earlier CPU-traced TorchScript artifact failed on CUDA. [Compact export and comparison](experiments/EXP_HYBRID_MEMORY_002/procedure.md) |
| Target-specific visual/action TensorRT engine | `/home/student/limo-edge-artifacts.vaDkd2GH/exports/try2/lelan.fp16.plan`; `lelan.onnx` is alongside it. | Follow the [opset 16 export and engine recipe](experiments/EXP_EDGE_20261211_ONNX/procedure.md), rebuild for the destination GPU/runtime and compare full action horizons on fixed inputs. Record hashes for the new build and use a new reviewed experiment for changed pins. |
| Archived YOLO26n ONNX and ORT | `/home/student/.local/share/limo-nav-reference-review-i5_gflxg/backup/Labo_ROS_Mahmoud_Tofa_Oscar/saved_image_test/detector.onnx` and `/home/student/.local/share/limo-nav-offline-20261211/packages` | The [archive manifest](ARTIFACT_MANIFEST.md) identifies the detector inside the private historical backup. See the [019 detector runner](experiments/EXP_TARGET_019/detector.sh) for its exact mounts. The archived detector gives bounding-box candidates; the separate Stanford policy predicts actions. |
| Input images, demonstrations and labels | Live RGB from these captures was processed in memory and discarded. Historical reference footage remains with the private original materials. | Logs preserve hashes, LiDAR ranges, scores, timing and predicted velocity pairs. The real 30–60-trajectory project dataset still needs collection. For development, regenerate the synthetic fixtures documented in the [dataset contract](dataset_manifests/README.md) and [training rehearsal](experiments/EXP_MASKED_TRAIN_001/procedure.md). |
| ROS, GPU and camera runtime | The measured system was an aarch64 Orin Nano, L4T 35.4.1, CUDA 11.4 and TensorRT 8.5.2. The system interpreter was Python 3.8.10. Jazzy ran in classroom/school containers and GPU inference in a separate NVIDIA-runtime image. | Inspect the [platform compatibility matrix](ENVIRONMENT_COMPATIBILITY.md) and [exact images, units and devices recorded before 021](experiments/EXP_STREAM_021/live-20261211T123010Z-82q3cr1p/precheck.json). Inventory available images with `docker image ls --no-trunc` and active containers with `docker ps` on an authorized host. An equivalent classroom stack on another machine requires access to the matching images or a separately validated compatible build. |

To verify the four principal binaries in place on the recorded Jetson, run the following. All four paths and digests were checked while preparing this handover. This is a read of ordinary files.

```bash
sha256sum --check <<'DIGESTS'
654fa4f4c26f01f1c99451c1d1ed3ef9f2a470f065cf1c3681b73673963f8a48  /home/student/limo-edge-artifacts.vaDkd2GH/lelan_finetuned.pth
020b4a47d81ed869a183ef3b78c382da3d894fcb18da5cd4477f05223a60cafa  /home/student/.local/share/limo-hybrid-profile.vwga5JqU/text-eager/clip_text_fp32.pth
a96727c4667b6ec8c1fc2c0f84d75ed788def1e5e6bb90e19ca1a282fe1d91d0  /home/student/limo-edge-artifacts.vaDkd2GH/exports/try2/lelan.fp16.plan
43449de95b7c7ccf81203966c61f482c57e9c3e40982603af84bd728e08be5bc  /home/student/.local/share/limo-nav-reference-review-i5_gflxg/backup/Labo_ROS_Mahmoud_Tofa_Oscar/saved_image_test/detector.onnx
DIGESTS
```

The policy launcher accepts `ARTIFACTS` and `TEXT_SOURCE` to locate existing verified assets. The detector launcher and camera/scanner prechecks include paths and identity checks tied to the measured host. The stored procedures include source hash checks. When porting, keep the original evidence intact, identify the new machine and mounts, record the changed sources, and exercise the device-free fixture before its stationary hardware run. Do not copy entire home directories, account configuration, private footage or weights into the Git checkout. [Policy entry point](experiments/EXP_SHADOW_014/policy.sh) · [Stream procedure and fixture](experiments/EXP_STREAM_021/procedure.md)

### Local recovery snapshot

The snapshot taken immediately after stationary commissioning is a fallback for the December lab system. It contains 810 source/evidence members including 246 checked files from the recent experiments. Its recorded Git base was `2c283be2e0b202f9082fa290ce66c932dfc38791`; it also includes the then-uncommitted commissioning work. It predates the new SSH and presentation documentation and the completed driver identity record. The newer publication snapshot with both guides and the published revision is in `/home/student/.local/share/limo-published-handover.AIk6fU6B/` on the original Jetson. Its SHA-256 is `135b8d53a7f182a8a9f3200f7087fa673a5c96d2e0d67cc8ebac35ba10a0ca0b`. This backup and its receipts reside on the same physical disk. The published branch is the route to portable source/evidence when that disk is unavailable.

```bash
snapshot_dir=/home/student/.local/share/limo-stationary-integration-recovery.TecZl5Mf
python3 -B PROJECT_RECOVERY/scripts/backup.py verify "$snapshot_dir/stationary-commissioning.tar.gz"
```

Use the published checkout as the working tree. For older states, verify the archive with trusted code, extract only into a new private staging directory and compare against its historical base. The [setup guide](SETUP_GUIDE.md) describes the restoration sequence.

## 4. Decisions that carry forward

| Topic | What the next session should inherit |
|---|---|
| Camera | The generic camera capture and the 320×240 YUYV attempt timed out. The Dabai DC1 worked at 640×480 MJPEG, 30 Hz. Buffer 0 could already be about 264 ms old at dequeue. Four MMAP buffers, fresh queue structures, a warm selector and validated JPEG decoding gave repeatable fresh samples. [First-buffer failure and three integrations](experiments/EXP_SHADOW_014/results.md) · [Cadence comparison](experiments/EXP_RGB_STREAM_016/procedure.md) |
| LiDAR and scene | The generic 115200-baud profile produced zero scans. The 230400-baud classroom Tmini Plus profile worked. The black box was placed ahead and the wall was on the left. Mahmoud measured **0.95–1.00 m to the box** and **0.35–0.40 m to the wall from the wheels** and accepted these references. Central scan medians were 1.080 m ahead and 0.500 m left. These distances refer to different origins. The automated landmark check remained inconclusive. [LiDAR result](experiments/EXP_SCAN_008/live-20261211T112332Z-5rw73q2y/outcome.md) · [Scene disposition](experiments/EXP_SCAN_009/live-20261211T113520Z-2yzahwos/outcome.md) · [Forward-camera preview](experiments/EXP_GUI_013/live-20261211T120058Z-97_erodf/outcome.md) |
| Target selection | LeLaN emitted 24 finite action pairs for “chair” on each of eight streamed samples. The accepted action count was zero. One weak right-edge detector candidate on sample 3 scored 0.256; zero exceeded the preset 0.50 threshold. The detector result arrived 32.28 ms after that sample's policy/scan decision. No independent chair label was available. [Chronology and decisions](experiments/EXP_STREAM_021/procedure.md) |
| Timing and coverage | Each result preserved the original camera timestamp and RGB hash. At decision time both sensor ages had to be ≤250 ms and absolute camera/first-ray LiDAR skew ≤50 ms. Six samples were timely at first evaluation; two waited for the next scan. The largest observed skew was about 49.84 ms. Each requested a turn into unobserved space. Eight sampled decisions spanned 2.211 s, and the 51 scans came from one five-second lease. [Raw timing and coverage](experiments/EXP_STREAM_021/live-20261211T123010Z-82q3cr1p/verified.json) |
| Software command route | The stock Nav2 monitor passed nonzero requests on all-invalid scans. The independent validity interlock produced zero in an isolated test. The stamped guard rejected pre-rearm and duplicate input; the source adapter retained camera generation time. [Original finding](experiments/EXP_STOP_DDS_011/procedure.md) · [Interlock](experiments/EXP_STOP_INTERLOCK_012/procedure.md) · [Rearm](experiments/EXP_REARM_015/procedure.md) · [Source binding](experiments/EXP_SOURCE_017/procedure.md) |
| Stock chassis driver | A private pseudo-terminal captured the expected motion/zero bytes from the actual classroom executable. SIGINT exposed a shutdown abort. A disposable patched build sent a final zero packet and exited 0. The installed chassis driver and firmware were outside that patch test. Wheel response, braking distance and behavior on forced process loss remain open. [Patch, failure history and final run](experiments/EXP_ROUTE_020/shutdown.md) |

## 5. Continue from the remaining work

1. **If tomorrow's machine has only the repository**, verify 019/021 using section 2 and work on report writing, dataset tooling, timing analysis, coverage geometry and target-evidence evaluation. The [experiment index](EXPERIMENT_INDEX.md), [results](RESULTS.md), [requirements matrix](REQUIREMENTS_TRACEABILITY.md) and [attribution record](TEAM_CONTRIBUTIONS.md) give the decision trail.
2. **If tomorrow's machine reaches the original robot**, inventory existing devices, owners and running services using read-only checks. Compare them to the stored precheck and avoid taking over an occupied camera or controller. The operator permits autonomous chassis-stationary camera/LiDAR observation and isolated compute when the procedure has no path to chassis actuation. Record a fresh attempt ID, scope, precheck, observations and release checks. Historical approvals and old sensor path names do not establish today's ownership. [Safety procedure](SAFETY_PROTOCOL.md) · [Operator amendments](TEST_APPROVALS.md)
3. **Before any drive-capable startup or wheel command**, acquire unit-specific evidence for the independent local stop or firmware command-loss timeout, arrange a contained bench setup, and predeclare the bounded test and stop criteria. Ask Mahmoud to watch and explicitly confirm readiness for that motion procedure. Motor wiring, installed driver identity, available stop and environment require on-site confirmation. A read-only session can prepare the protocol or investigate the timestamped, guarded route while physical prerequisites are pending. [Chassis readiness](analysis/chassis_stop_readiness.md)
4. **For the academic comparison**, the LeLaN authors' original single-frame artifact remains inaccessible to Mahmoud, and the Stanford checkpoint is an external fine-tune. Coordinate with Person A/course staff to locate the baseline or document an approved deviation. Collect the 30–60 supervised real demonstrations only after motion commissioning. Preserve complete trajectory splits, compare the required pretrained/local fine-tune/optimized configurations under matched conditions, and report missing performance metrics as open. [Project scope](PROJECT_SPEC.md) · [Team responsibilities](TEAM_CONTRIBUTIONS.md) · [Trial design](../testing/evaluation/APPROACH.md)
5. **At a new result or handover**, write the raw numeric evidence, failure and retry history, exact configs/hashes, inputs, validation and explicit limitations. Update the experiment index, results, progress, roadmap, this handover and the presentation evidence. Publish reviewed code and compact documentation to the exact authorized branch under the current [operating agreement](../AGENTS.md). Keep the original references, local credentials, recordings, model binaries and machine backups on approved local storage.

## Publish the next completed milestone

Update the dated progress entry and the experiment's raw numeric result, limitations and reproduction command. If the result changes a presentation claim, update its row and citation in the [presentation guide](PRESENTATION_EVIDENCE.md) in the same commit. If setup, dependencies or next steps change, update this runbook. Stage the reviewed project paths in the private checkout. The following file-only checks inspect the staged blobs and, after committing, every outgoing commit on the authorized branch.

```bash
python3 -B PROJECT_RECOVERY/scripts/check_publication.py
git diff --cached --stat
# After the reviewed commit, refresh origin/Mahmoud_Dev and check the outgoing range.
git fetch origin Mahmoud_Dev
python3 -B PROJECT_RECOVERY/scripts/check_publication.py --range origin/Mahmoud_Dev HEAD
git push origin HEAD:refs/heads/Mahmoud_Dev
git ls-remote --heads origin refs/heads/Mahmoud_Dev
git rev-parse HEAD
```

Compare the two final commit IDs. Some SSH logins have anonymous HTTPS read access only. This publication used the authorized GitHub connector, with the staged tree ID checked against the GitHub tree and a fast-forward update of the same branch. An authorized contributor can also use their existing Git login. Keep credentials outside the checkout and all project documentation. [Publication scope and original files](SESSION_RECORD_2026-12-11.md)

### Live viewer on 11 December, 21:46 local time

Open the forwarded laptop port 18766 for robot loopback port 8766. The camera supplies periodic 640 × 480 frames. Select **Capture local LiDAR map** for a stationary scan. Camera acquisition pauses while the scanner runs and resumes automatically. Select **Detect black box in current frame** to analyze a single snapshot. The result remains on that frame as the forward camera updates. The ROS occupancy map, odometry and navigation panels each require their own publisher on domain 16.

In the failed attempt ending in `rwxsadeg`, the device check found the camera busy as a preview overlapped a local scan request. The viewer now serializes access through the scanner release check. The repeat on limo003367 ending in `fn8w2i50` passed the device checks before and after capture and collected 51 scans. The displayed scan contained 198 returns within the grid. The driver logged startup checksum errors. One concurrent detector request returned zero candidates, with the input frame 25.93 seconds old at completion. Raw scanner logs remain on the robot under `PROJECT_RECOVERY/experiments/EXP_SCAN_WIDTH_023/live-view-*`.

The [November classroom patrol replay](experiments/EXP_ARCHIVE_PATROL_027/procedure.md) is a device-free navigation regression that uses the local lab ZIP and current Nav2 planner. Use its four leg results when changing footprint handling or return-home planning.

**Repeated sensor observations.** On the laptop's forwarded dashboard, reload the page and select **Monitor detection and local LiDAR for 2 minutes**. Keep the tab visible. The viewer requests both observations at most once per 35 seconds each, when their inputs are available. An active ROS scan takes precedence over direct scanner capture. A previous image stays visible and is labeled while its replacement is processing. Hiding the tab or choosing **Stop monitoring** ends repeat requests. A capture already in progress finishes normally. A direct scan gives a robot-relative view. The ROS occupancy map still requires a room-map publisher. The box rehearsal runs on an isolated ROS graph with simulated motion and zero wheel commands.

For the closest detected box, use **Measure nearest box** in the [live viewer procedure](experiments/EXP_NEAREST_028/procedure.md). The camera-only measurement reports range and renders a green rectangle. The December dashboard observation returned 2.183 m for the dark case and took 27.54 s. It is a stationary inspection.

**Physical course preparation.** The [final test runbook](experiments/EXP_FINAL_029/procedure.md) lists the exact checkout, private overlay, read-only readiness command, signed sweep, nearest-box selection and independent stop prerequisites. The mission client and GPU observer are available. The physical graph remains uncommissioned.
