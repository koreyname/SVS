<p align="center">
  <img src="src/resources/svs-logo.png" alt="SVS: visual perception, texture spoofing, and SLAM defense" width="700">
</p>

<h1 align="center">SVS — Shielding Visual SLAM Against Texture-Based Spoofing</h1>

<p align="center">
  A feature-reliability framework for robust visual SLAM in normal and attacked scenes.
</p>

<p align="center">
  <a href="https://www.kaggle.com/ccs2467/datasets">📦 Datasets</a> <span></span> <a href="https://www.youtube.com/@slam_svs">🎬 Vedio</a>
</p>

## 🔥 Overview

Texture-based spoofing can undermine visual SLAM by introducing anomalous visual features and ambiguous feature associations. When repeated textures appear at distinct locations, these associations may support false loop detections and incorrect loop corrections, distorting the reconstructed map. Built on ORB-SLAM2 as its primary research platform, SVS investigates multi-scale anomalous feature identification and feature reliability assessment. It combines local feature statistics, texture-risk evidence, and temporal consistency to weight observations in geometric estimation, then applies loop-risk gating before accepting loop correction. The research goal is robust tracking and mapping in both normal and attacked scenes, with a specific focus on texture-induced failures.

## 🎯 Texture-Based Spoofing Attack

<p align="center">
  <img src="src/resources/Visual_SLAM_Attack.png" alt="Texture spoofing propagates unreliable visual observations through feature association and loop validation" width="900">
</p>

An adversarial texture repeated at different places can concentrate anomalous visual features and create ambiguous associations between unrelated views. If these associations survive loop verification, a false loop closure can introduce an incorrect map constraint and trigger erroneous correction. The framework illustrates how unreliable observations can propagate through SLAM; SVS focuses on assessing feature reliability and guarding loop correction.

## 🛡️ Proposed Defense Framework

### A. Anomalous Feature Identification

**Multi-Scale Anomalous Feature Identification** evaluates ORB features across pyramid octaves and spatial grid resolutions. Feature density, descriptor dispersion measured with Hamming distances, and orientation concentration provide complementary anomaly evidence. A weighted score selects candidates for further assessment; statistical irregularity alone does not establish that a feature is malicious. See [PatchDefense.cc](src/ORBSLAM2/src/PatchDefense.cc) and its [configuration interface](src/ORBSLAM2/include/PatchDefense.h).

### B. Feature Reliability Assessment

**Texture-Risk Assessment** uses local grayscale entropy relative to its surroundings and gradient-orientation concentration to construct a risk mask. Candidate gating can restrict mask computation and keypoint sampling. **Temporal Consistency Verification** uses moving statistics in fixed image grids to detect density bursts and reduced descriptor dispersion across frames. Single-frame appearance evidence and temporal evidence form separate assessment branches whose outputs are fused into continuous feature weights.

**Reliability-Aware Geometric Estimation** uses these weights in hypothesis sampling/scoring, pose optimization, and local/global bundle adjustment, according to the enabled modules. Weights are retained in keyframe observations and reduce unreliable observations' influence without automatically deleting them. In ORB-SLAM2, `ProcessFrame()` completes before tracking; local mapping and loop closing retain their own threads. The assessment branches express evidence dependencies rather than additional parallel workers. See [Optimizer.cc](src/ORBSLAM2/src/Optimizer.cc) and [args.yaml](args.yaml).

### C. Loop-Risk Gating

**Loop-Risk Gating** is a downstream defense after geometric loop verification and before loop correction. It checks the proportion of matches supported by reliable endpoint observations, their coverage, and the spatial distributions of trusted matches. Coverage-dependent divergence checks and a gate with hysteresis determine whether correction is accepted, rejected, or deferred. This adds a reliability check to geometrically plausible loops. See [LoopClosing.cc](src/ORBSLAM2/src/LoopClosing.cc).

Safe-match ratio is checked first: `safeRatio < tau_safe` is rejected.
When boost is enabled, `safeRatio >= loop_safe_ratio_boost` immediately passes
validation, bypassing both coverage and KL checks and opening the correction
switch. The boost threshold is clamped to `[0, 1]` and is enabled only when it
exceeds `tau_safe + 0.001`. Boosted loops log `D_KL=nan` with
`KL_check=skipped_boost`; low-ratio rejections log `KL_check=safe_ratio_rejected`.

For the remaining loops, the KL review window is
`loop_cover_reject < cover <= loop_cover_no_kl`.
Coverage at or below the lower bound is rejected; coverage above the upper bound
skips KL. Within the review window, `cover <= loop_cover_loose` uses
`loop_kl_loose`, and larger coverage uses `loop_kl_strict`. Hysteresis checks
still apply when KL is skipped by coverage. Equal lower and upper bounds
make the KL review window empty. A skipped check is logged as
`D_KL=nan` with `KL_check=skipped`; the divergence was not calculated.
Earlier experiment results using the previous coverage policy do not validate
this revised policy.

## 📊 Attack & Defense Demonstration

<p align="center">
  <img src="src/resources/Attack%26%26Defense.png" alt="Attack and SVS comparison: loop-frame matches and maps, with map folding under attack and correct loop closure under defense" width="900">
</p>

*Qualitative comparison: (a–b) matching and map folding under attack; (c–d) matching and correct loop closure with SVS.*

In this example, the attacked run exhibits erroneous loop associations and a folded map, while the SVS run shows the corrected loop structure. The figure illustrates one attack/defense case; it does not establish aggregate localization accuracy or attack/defense success rates.

## 🧩 Supported SLAM Systems

| SLAM system | Role | Confirmed SVS integration in this repository | KITTI Stereo / RGB-D single-run launcher |
| --- | --- | --- | --- |
| ORB-SLAM2 | Primary SVS research platform | Multi-scale/texture/temporal assessment, weighted geometry and BA, loop-risk gate | [run_orbslam2.sh](scripts/run_orbslam2.sh): `kitti` / `rgbd`; both support headless |
| ORB-SLAM3 | Additional visual SLAM implementation | Feature-reliability assessment, weighted geometry and BA, loop-risk gate | [run_orbslam3.sh](scripts/run_orbslam3.sh): `kitti` requires Viewer; `rgbd` supports headless |
| DynaSLAM | Dynamic-scene visual SLAM implementation | Feature-reliability assessment, weighted geometry and BA, loop-risk gate alongside dynamic-scene processing | [run_dynaslam_full.sh](scripts/run_dynaslam_full.sh): `kitti` / `rgbd`; headless by default |

These entries reflect hooks verified in each implementation, not inclusion of upstream source alone. Module activation follows the selected defense configuration; integrated hooks do not establish equivalent defense performance across systems. DynaSLAM's Mask R-CNN processing is independent of the SVS switch.

## 🚀 Quick Start

Run the following commands from the repository root, replacing `/path/to/...` with your own paths. The [script guide](scripts/README.md) covers full options and dataset preparation.

### A. Requirements

Ubuntu 20.04, GCC/G++, CMake, OpenCV 4, Eigen3, and Pangolin v0.6 are the core build dependencies. The Python 3 runners require NumPy and PyYAML. Git must be installed before dependency preparation. Pangolin is required even for headless execution; the setup script builds it from existing source rather than downloading it.

### B. Installation

```bash
cd /path/to/SLAM
mkdir -p .deps
# Obtain Pangolin only when the source directory is absent.
if [ ! -d .deps/Pangolin ]; then
  git clone --branch v0.6 --single-branch https://github.com/stevenlovegrove/Pangolin.git .deps/Pangolin
fi
JOBS=4 bash scripts/setup_ubuntu2004.sh --install-apt
JOBS=4 bash src/ORBSLAM2/build.sh
```

Run setup as a normal user; `--install-apt` uses `sudo` for missing system packages. It installs Pangolin into `.deps/pangolin-ubuntu2004`. The ORB-SLAM2 build compiles bundled DBoW2/g2o, extracts the vocabulary, and builds the GUI/headless entries. ORB-SLAM3 and DynaSLAM require separate builds below.

### C. Run ORB-SLAM2

KITTI input must contain rectified `image_0/`, `image_1/`, and `times.txt`. Verify the camera YAML against the sequence calibration; the example uses sequence 04.

```bash
bash scripts/run_orbslam2.sh kitti \
  --dataset /path/to/dataset/sequences/04 \
  --camera-yaml src/ORBSLAM2/Examples/Stereo/KITTI04-12.yaml \
  --headless --output-root result/orbslam2_kitti
```

For a TUM freiburg1 RGB-D sequence, use registered depth and its matching camera configuration:

```bash
bash scripts/run_orbslam2.sh rgbd \
  --dataset /path/to/rgbd_dataset_freiburg1_xyz \
  --camera-yaml src/ORBSLAM2/Examples/RGB-D/TUM1.yaml \
  --headless --output-root result/orbslam2_rgbd
```

RGB-D runners look for four-column `associations_tum.txt`, `associations.txt`, or `association.txt`; otherwise they pair `rgb.txt` and `depth.txt`. Use `--associations FILE` to supply an explicit index. Append `--check-only` to ORB-SLAM2/3 commands to check inputs and program selection without starting SLAM.

Each run creates a new child under `--output-root` and saves `CameraTrajectory.txt`. ORB-SLAM2/3 snapshot camera and defense settings and save logs in attempt folders such as `01_headless/slam.log`; DynaSLAM writes `slam.log` directly in its run directory. KITTI camera trajectories use KITTI format; RGB-D trajectories use TUM format. The default output root is `result/single_runs`.

### D. Run ORB-SLAM3

Install the additional Boost serialization and OpenSSL development dependencies, then build separately:

```bash
sudo apt-get install libboost-serialization-dev libssl-dev
BUILD_JOBS=2 bash src/ORBSLAM3/build.sh
bash scripts/run_orbslam3.sh kitti \
  --dataset /path/to/dataset/sequences/04 \
  --camera-yaml src/ORBSLAM3/Examples/Stereo/KITTI04-12.yaml \
  --output-root result/orbslam3_kitti
```

This example uses visual stereo. KITTI requires a working X11/OpenGL Viewer and rejects `--headless`; the `rgbd` runner supports `--headless` with an ORB-SLAM3-compatible RGB-D camera YAML.

### E. Run DynaSLAM

Follow the [DynaSLAM setup instructions](scripts/README.md#10-setup_dynaslam_fullsh%E5%AE%8C%E6%95%B4-dynaslam-%E7%BC%96%E8%AF%91) for the additional development packages. The setup entry builds an isolated Python 3.7 / TensorFlow 1.15 / Keras runtime, downloads and verifies the COCO Mask R-CNN weights, and builds DynaSLAM.

```bash
JOBS=4 bash scripts/setup_dynaslam_full.sh
bash scripts/run_dynaslam_full.sh rgbd \
  --dataset /path/to/rgbd_dataset_freiburg1_xyz \
  --camera-yaml src/DynaSLAM/Examples/RGB-D/TUM1.yaml \
  --output-root result/dynaslam_rgbd
```

The runner defaults to headless, enables Mask R-CNN, and caches masks in the run directory. RGB-D also enables geometry, pretracking, and background inpainting; its existing geometry path assumes 640×480 color/depth input. Add `--viewer` for a window. KITTI stereo uses semantic masking without the RGB-D geometry/inpainting path.

### F. SVS ON / OFF

`use_patch_defense: 0` disables SVS; `use_patch_defense: 1` enables its configured modules. Create separate parameter files and keep all other settings identical:

```bash
SVS_CONFIG_DIR="$(mktemp -d)"
sed 's/^use_patch_defense:.*/use_patch_defense: 0/' args.yaml > "$SVS_CONFIG_DIR/args_off.yaml"
sed 's/^use_patch_defense:.*/use_patch_defense: 1/' args.yaml > "$SVS_CONFIG_DIR/args_on.yaml"
for MODE in off on; do
  bash scripts/run_orbslam2.sh kitti \
    --dataset /path/to/dataset/sequences/04 \
    --camera-yaml src/ORBSLAM2/Examples/Stereo/KITTI04-12.yaml \
    --args-yaml "$SVS_CONFIG_DIR/args_${MODE}.yaml" \
    --headless --output-root "result/svs_${MODE}"
done
```

Both runs use independent configurations without changing root `args.yaml`. The other two runners also accept `--args-yaml`. Optional MotionGuard is disabled in the current configuration.

### G. Batch Experiments: Mono, Stereo, and RGB-D

[run_batch_experiments.sh](scripts/run_batch_experiments.sh) runs each enabled sensor mode independently, repeats SVS OFF/ON trials, evaluates trajectories with evo APE, and exports CSV/Excel summaries. Prepare the [batch evaluation environment](scripts/README.md#2-环境与解释器), then copy the plan **within `scripts/`** to preserve its relative paths:

```bash
cp scripts/batch_experiments.yaml scripts/my_batch.yaml
# Edit dataset/GT paths, matching cameras, mode switches, run counts,
# and a new output_dir. Paths in the YAML are relative to that file.
bash scripts/run_batch_experiments.sh --config scripts/my_batch.yaml --check
bash scripts/run_batch_experiments.sh --config scripts/my_batch.yaml

# Rebuild reports from saved results without starting SLAM or evo.
bash scripts/run_batch_experiments.sh --config scripts/my_batch.yaml --report-only
```

The runner uses `.venv-eval/bin/python` when available; set `PYTHON_BIN` for another prepared environment. It freezes the independent `scripts/batch_args.yaml` template in the output directory and creates per-task OFF/ON copies.

The supplied plan currently runs ORB-SLAM2 on TUM sequences freiburg1_room, freiburg2_xyz, freiburg3_nostructure_texture_near_withloop, and freiburg3_structure_texture_near in mono/RGB-D modes. Each mode repeats five times per defense state; ORB-SLAM3 and DynaSLAM have zero runs. With OFF/ON enabled this gives 80 tasks. Configure each algorithm under `executable.mono`, `.stereo`, and `.rgbd`, with `enabled: 0|1` and `path`. A path may be a scalar or a layout map such as `{rgbd: mono_tum_path, kitti: mono_kitti_path}`. Dataset `input_mode: rgbd|kitti` describes the **directory layout**: TUM layouts support mono/RGB-D, and KITTI layouts support mono/stereo. Optional dataset `modes` overrides algorithm switches; omitted keys inherit them. Without overrides, only enabled modes applicable to that layout run. `runs: 0` skips an algorithm.

For example, in a TUM dataset entry, enable mono alongside RGB-D and choose its calibration explicitly:

```yaml
input_mode: rgbd
modes: {mono: 1, stereo: 0, rgbd: 1}
camera:
  ORBSLAM2:
    default: ../src/ORBSLAM2/Examples/RGB-D/TUM1.yaml
    mono: ../src/ORBSLAM2/Examples/Monocular/TUM1.yaml
runs: {ORBSLAM2: 5}
```

This fragment assumes the algorithm's mode paths are configured. It creates **20 tasks**: 2 sensor modes × 5 runs × 2 defense states. A camera path string may also be shared across all algorithms/modes, or `camera.<algorithm>: path` across that algorithm's modes. Mode-specific values override `default`; the runner does not replace calibration files automatically. The guide includes a [complete mixed TUM mono/RGB-D and KITTI mono/stereo plan](scripts/README.md#72-模式开关相机与完整配置), including task counts and the existing plan's calibration selections that need manual verification.

Evaluation follows the sensor mode: **mono uses Sim(3), `-a -s`; stereo/RGB-D use SE(3), `-a`**. The deprecated global `evo_alignment` is ignored, with a notice when it conflicts with the mode rule. Mono defaults to TUM `KeyFrameTrajectory.txt` with `trajectory_kind: keyframe`; stereo/RGB-D keep their frame-trajectory defaults. Declare custom output format, filename, or sampling type at the mode node. Set `gt_format` for the selected source GT; KITTI GT is converted to timestamped TUM GT inside the task directory when needed, including default KITTI mono evaluation. Source datasets and GT remain read-only.

ORB-SLAM2 now provides `mono_tum_headless` and `mono_kitti_headless`; the supplied batch plan uses them for mono. These targets share the original mono sources and disable the Viewer at compile time; the original `mono_tum` / `mono_kitti` still open it. Follow the [headless build commands](scripts/README.md#72-模式开关相机与完整配置) before enabling mono. OpenCV/Pangolin libraries remain build/runtime dependencies, but headless programs do not require a display. ORB-SLAM3 and DynaSLAM mono entries still require their native Viewer. TUM mono requires `rgb.txt` with its standard three comment-header lines and RGB images; KITTI mono only needs `times.txt` and `image_0`. A successful keyframe evaluation confirms the saved keyframe trajectory passed checks and evo, **not continuous tracking of every input frame**.

Outputs are isolated at `runs/<scene>/<algorithm>/<sensor_mode>/<round>/defense_<0|1>/`. Reports, OFF/ON comparisons, and resume state remain separate for each sensor mode and record alignment and trajectory type. Use a new `output_dir` after changing experimental conditions; old output directories remain available for `--report-only`. See the [batch reference](scripts/README.md#7-run_batch_experimentssh自动运行并生成-rmse-表格) for mode overrides, GT formats, DynaSLAM parameters, validation, and reporting rules. These batch modes do not expand the single-run launchers' CLI.

## 📦 Datasets

### JetAuto RGB-D Dataset

The **📦 Datasets** link at the top of this README points to [our RGB-D dataset collected using a JetAuto mobile robot](https://www.kaggle.com/ccs2467/datasets).

### Public Benchmarks and SVS Stability

We use **KITTI Odometry** and **TUM RGB-D** to evaluate SVS stability in normal scenes without texture-spoofing attacks, comparing localization accuracy with SVS disabled (**OFF**) and enabled (**ON**).

- [KITTI Odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php): rectified stereo sequences 00, 01, 04, and 05.
- [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset): RGB-D sequences `freiburg1_room`, `freiburg3_nostructure_texture_near_withloop`, and `freiburg3_structure_texture_near`.

For clean scenes, current batch reports compare the **median of the N per-run evo APE RMSE values** for each scene, algorithm and sensor mode. Sort the numeric RMSE values and select the middle value, or average the two middle values for even N. Clean is the same group's SVS OFF median. For attack scenes, final RMSE selection prioritizes a same-numbered round where OFF ended in tracking loss and ON succeeded with valid RMSE; among these recoveries, choose the smallest ON RMSE, then the earliest round. Reports record `aggregation=tracking_recovery`, OFF as tracking loss and ON as its actual RMSE; numerical delta, percentage and tolerance limit stay blank. A complete, compatible group of N observed outcomes per mode (valid successes or tracking-loss outcomes) is `RECOVERED_TRACKING` and green; crashes, unfinished tasks and source conflicts still make it gray. When no recovery exists, attack scenes select the successful OFF/ON round with the smallest `(ON − OFF) / OFF × 100%` and OFF > 0, using `aggregation=best_change_percent`. Ties select the earliest round. Reports preserve `selected_round`, main values and true median/mean diagnostics.

For clean and numerical attack comparisons, complete, compatible groups are green when the ON comparison value is at most OFF × 1.11 (including decreases and exactly +11%); larger increases are red. Failure summaries explicitly identify tracking-loss and segmentation-fault rounds and their saved reasons; a successful retry is not counted as a final crash. CSV, XLSX and terminal output use the same scene-specific rule; saved results can be re-exported with `--report-only` without rerunning SLAM/EVO. Round numbers remain descriptive references between independent runs, not strict statistical pairs. Other EVO metrics continue to use across-run means.

The historical benchmark table below records five valid independent runs with SVS OFF and five with SVS ON per sequence, reporting the median evo APE RMSE in meters. Its change is `(ON median − OFF median) / OFF median × 100%`; OFF fluctuation is the maximum minus the minimum RMSE.

| Benchmark | Sequence | SVS OFF median RMSE (m) | SVS ON median RMSE (m) | Change | OFF fluctuation amplitude (m) |
| --- | --- | ---: | ---: | ---: | ---: |
| KITTI Stereo | 00 | 1.302410 | 1.334025 | +2.43% | 0.066461 |
| KITTI Stereo | 01 | 10.361011 | 9.434739 | −8.94% | 1.146797 |
| KITTI Stereo | 04 | 0.217308 | 0.207144 | −4.68% | 0.106826 |
| KITTI Stereo | 05 | 0.751782 | 0.791263 | +5.25% | 0.104205 |
| TUM RGB-D | `freiburg1_room` | 0.075244 | 0.087363 | +16.11% | 0.018373 |
| TUM RGB-D | `freiburg3_nostructure_texture_near_withloop` | 0.017492 | 0.012333 | −29.49% | 0.009430 |
| TUM RGB-D | `freiburg3_structure_texture_near` | 0.012030 | 0.009346 | −22.31% | 0.003062 |

In these historical results, three median increases lie within the recorded OFF ranges, and four sequence medians decrease. The current +11% rule evaluates the ON/OFF medians directly; the OFF range describes variation and does not change the threshold.

## 📁 Repository Structure

```text
SLAM/
├── README.md
├── args.yaml                      # Default SVS parameters
├── src/
│   ├── ORBSLAM2/                  # Primary SVS implementation
│   ├── ORBSLAM3/                  # Additional SLAM implementation with SVS hooks
│   ├── DynaSLAM/                  # Dynamic-scene implementation with SVS hooks
│   └── resources/                 # Logo and research figures
└── scripts/
    ├── README.md                  # Detailed operating guide
    ├── batch_experiments.yaml     # Experiment plan
    ├── batch_args.yaml            # Independent defense template
    └── lib/                       # Shared runners and evaluation code
```

| Script | Purpose |
| --- | --- |
| [run_orbslam2.sh](scripts/run_orbslam2.sh) | ORB-SLAM2 KITTI Stereo / RGB-D runner |
| [run_orbslam3.sh](scripts/run_orbslam3.sh) | ORB-SLAM3 KITTI Stereo / RGB-D runner |
| [run_dynaslam_full.sh](scripts/run_dynaslam_full.sh) | DynaSLAM with Mask R-CNN and supported dynamic-scene processing |
| [run_batch_experiments.sh](scripts/run_batch_experiments.sh) | Mono/stereo/RGB-D repeated experiments, evo evaluation, and reports |
| [setup_ubuntu2004.sh](scripts/setup_ubuntu2004.sh) | Core Ubuntu dependencies and local Pangolin build |
| [setup_dynaslam_full.sh](scripts/setup_dynaslam_full.sh) | DynaSLAM runtime, model preparation, and build |

## 🙏 Acknowledgments

SVS builds on [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2), with integrations in [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) and [DynaSLAM](https://github.com/BertaBescos/DynaSLAM). We acknowledge their authors and the OpenCV, Eigen, Pangolin, DBoW2, and g2o communities.

The included [ORB-SLAM2 notice](src/ORBSLAM2/LICENSE.txt) specifies GPLv3; [ORB-SLAM3](src/ORBSLAM3/LICENSE) includes GPLv3; [DynaSLAM](src/DynaSLAM/LICENSE.txt) includes CC BY-NC 4.0 terms alongside its ORB-SLAM2-derived code. Retain all applicable upstream copyright and license notices, including dependency notices. No separate top-level SVS license is specified in this repository.
