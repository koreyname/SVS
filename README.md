# SVS: Shielding Visual SLAM Against Texture-Based Spoofing

**SVS (Shielding Visual SLAM)** is a research framework built on ORB-SLAM2 to study the reliability of visual features under repetitive textures, anomalous feature distributions, and texture-based spoofing. The implementation combines multi-scale feature statistics, texture-risk masks, and temporal evidence to estimate feature reliability, then uses these weights in geometric estimation and bundle adjustment. Loop-risk gating provides a further check before loop correction.

**中文概述：** SVS 基于 ORB-SLAM2，研究重复纹理、异常视觉特征和恶意纹理欺骗对定位与建图可靠性的影响。核心是异常特征识别与可靠性评估：通过多尺度统计、纹理风险和时序信息对不可靠特征降权，并在回环几何验证后增加风险 Gate。项目的研究目标覆盖正常场景和攻击场景的可靠性；具体精度与防御效果需要通过受控实验评价。

- Multi-scale analysis of feature density, descriptor dispersion, and orientation concentration.
- Candidate-guided texture-risk assessment and temporal reliability weighting.
- Reliability-aware geometric estimation and observation weighting in BA.
- Loop verification using safe-match ratios, coverage, spatial distributions, and a hysteretic gate.
- Existing offline KITTI stereo and RGB-D runners with isolated configurations, logs, and trajectories.

[Overview](#overview) · [Architecture](#architecture) · [Methodology](#methodology) · [Installation](#installation-on-ubuntu-2004) · [Quick Start](#quick-start) · [Script Reference](scripts/README.md) · [SVS Configuration](#svs-configuration) · [Evaluation](#evaluation) · [Citation](#citation)

> **Documentation scope.** This README describes the current `src/ORBSLAM2` implementation, whose defense components are named `PatchDefense` and `MotionGuard`. No SVS manuscript, LaTeX source, bibliography, or SVS paper figure was found in this workspace. The title above is a project heading, not a verified paper title. Method descriptions are grounded in source code; no SVS publication status, paper equations, or benchmark improvements are asserted. Commands were statically reviewed for this documentation update, without installation, compilation, or execution. Historical validation is identified separately below.

## Overview

Visual SLAM depends on repeatable features and geometrically consistent associations. Repeated or manipulated textures can concentrate features in small regions, produce ambiguous descriptors, and support misleading associations, including false loop closures. SVS studies how local appearance statistics and their temporal behavior can expose unreliable evidence before it propagates through the SLAM pipeline.

**Anomalous feature identification and reliability assessment are the central mechanism; loop-risk verification is a downstream defense.** Features receive continuous reliability weights rather than being classified once as globally safe or malicious. These weights affect sampling, hypothesis scoring, and optimization, while the loop gate examines evidence associated with a geometrically verified candidate.

The research goal is to preserve reliable tracking and mapping in both ordinary and attacked scenes. The implementation does not establish that every clean sequence becomes more accurate, that every suspicious texture is an attack, or that all attacks can be prevented. The documented run paths focus on KITTI stereo and RGB-D; additional SLAM implementations in this workspace are separate projects.

## Architecture

The diagram follows `Tracking::GrabImage*()`, `PatchDefense::ProcessFrame()`, the keyframe queues, and `LoopClosing::ComputeSim3()` / `CorrectLoop()`.

```mermaid
flowchart TD
    I["Stereo / RGB-D Images"] --> F["ORB Extraction and Frame Construction"]

    subgraph SVS["SVS: Feature Reliability"]
        S["Multi-Scale Local Statistics"] --> C["Anomalous Feature Candidates"]
        C --> R["Texture Risk Mask and Sampling"]
        S --> T["Temporal Grid Statistics and Weights"]
        C -. "Optional candidate scope" .-> T
        R --> W["Reliability Fusion: Frame Weights"]
        T --> W
    end

    F -->|"SVS ON"| S
    I -. "Grayscale image" .-> R
    F -->|"SVS OFF: unit weights"| TR
    W --> TR

    subgraph ORB["ORB-SLAM2: Tracking, Local Mapping, and Loop Closing"]
        TR["Tracking: Weighted Geometry and Pose Optimization"] --> K["Keyframes with Stored Feature Weights"]
        K --> LM["Local Mapping and Weighted Local BA"]
        LM -->|"Keyframe queue"| B["BoW Candidates and Consistency Check"]
        B --> G["Weighted Sim3 Estimation and Refinement"]
        LC["Loop Correction and Essential Graph Optimization"] --> GB["Weighted Global BA"]
        TR --> M["Shared Map and Camera Poses"]
        LM --> M
        LC --> M
        GB --> M
    end

    subgraph LOOP["SVS: Loop-Risk Verification"]
        Q["Safe Matches, Coverage, Spatial KL, and Hysteresis"]
        X["Reject or Defer Correction"]
        Q -->|"Reject / gate closed"| X
    end

    G -->|"SVS loop defense ON"| Q
    K -. "Stored reliability evidence" .-> Q
    Q -->|"Accept and gate open"| LC
    G -->|"SVS loop defense OFF"| LC
    M --> O["Trajectory Files and In-Memory Map"]

    classDef base fill:#f1f5f9,stroke:#64748b,color:#0f172a;
    classDef defense fill:#ecfdf5,stroke:#059669,color:#064e3b;
    classDef integrated fill:#eff6ff,stroke:#2563eb,color:#1e3a8a;
    class I,F,K,B,LC,M,O base;
    class S,C,R,T,W,Q,X defense;
    class TR,LM,G,GB integrated;
```

Gray nodes represent baseline SLAM stages or shared data; green nodes are SVS additions; blue nodes are ORB-SLAM2 stages with reliability-weighted estimation. Solid arrows show processing or queue flow, and dashed arrows show supporting data. The diagram shows the main enabled branches; individual switches can bypass submodules. The two reliability branches describe dependencies inside one `ProcessFrame()` call: they are not additional worker threads. That call completes before `Track()` starts. Tracking, Local Mapping, and Loop Closing retain their separate execution roles and share map state.

The risk mask operates on the left grayscale image for stereo and the grayscale color image for RGB-D. Feature weights are copied from `Frame` into `KeyFrame` and reach later estimators through those observations. The loop gate runs **after** Sim3 estimation, refinement, and match-count checks, **before** `CorrectLoop()`. It controls whether a loop constraint is introduced; the essential-graph loop edges are not assigned a new continuous SVS risk weight. Optional MotionGuard behavior is described below and omitted from the main diagram because it is disabled in the current parameter snapshot.

## Methodology

### Multi-Scale Feature Statistics

[`PatchDefense::ComputeLocalStatistics()`](src/ORBSLAM2/src/PatchDefense.cc) groups ORB features by pyramid octave and by several spatial grid resolutions. It measures feature counts relative to the expected count per cell, descriptor dispersion as mean squared Hamming distance to a cell medoid, and circular orientation concentration. Frame-dependent quantiles produce density, low/high descriptor-dispersion, and orientation anomaly scores; the maximum evidence across grid resolutions is retained for each feature.

### Anomalous Feature Identification

`ProcessFrame()` forms a normalized weighted score from the enabled local statistics and compares it with `candidate_score_threshold`. The resulting candidates select features for risk-mask sampling and, optionally, limit the temporal branch. These scores identify statistical irregularities rather than establish malicious intent. With local-statistics gating enabled and no candidates, mask computation is skipped and per-feature mask risk is zero.

### Texture Risk Assessment

`ComputeRiskMaps()` uses local grayscale entropy relative to neighboring cells and a gradient-orientation concentration score to construct a continuous texture-risk mask. Gaussian smoothing, dilation, and optional resizing to pyramid levels support subsequent keypoint sampling. `risk_mask_scope` selects full-image evaluation or a neighborhood around candidate cells; when candidate gating is active, mask risk is assigned only to candidate features. Local anomaly scores therefore guide this branch rather than being added directly to the final weight.

### Temporal Consistency Analysis

The same grid statistics maintain exponential moving estimates of density and descriptor-dispersion means and variances. Positive density excursions and reductions in descriptor dispersion contribute relative and standardized burst evidence, which `ComputeTemporalWeights()` maps to a reliability factor. This is temporal analysis of fixed image-grid statistics, not explicit tracking of a physical patch or a learned cross-frame descriptor model. `temporal_scope` selects all features or the candidate subset.

### Feature Reliability Weighting

`CombineWeights()` scales and clips the mask and temporal factors, fuses them with normalized exponents, and clamps the result to `[w_min, 1]`. [`Frame`](src/ORBSLAM2/include/Frame.h) stores `mvPatchWeights` / `mvPatchRisk`; [`KeyFrame`](src/ORBSLAM2/src/KeyFrame.cc) copies the per-observation values for later use. The relevant integration points are:

| Stage | Confirmed use of reliability | Source |
| --- | --- | --- |
| Monocular initialization | Weighted minimal-set sampling and homography/fundamental hypothesis scoring; not the stereo/RGB-D initialization path | [Initializer.cc](src/ORBSLAM2/src/Initializer.cc) |
| PnP, including relocalization | Weighted RANSAC sampling and hypothesis scores | [PnPsolver.cc](src/ORBSLAM2/src/PnPsolver.cc) |
| Loop geometry | Weighted Sim3 RANSAC sampling/scoring and reprojection refinement | [Sim3Solver.cc](src/ORBSLAM2/src/Sim3Solver.cc), [Optimizer.cc](src/ORBSLAM2/src/Optimizer.cc) |
| Frame pose estimation | Observation information-matrix scaling | [Optimizer.cc](src/ORBSLAM2/src/Optimizer.cc) |
| Local/global BA | Per-keyframe-observation information-matrix scaling | [Optimizer.cc](src/ORBSLAM2/src/Optimizer.cc) |

Downweighting reduces an observation's influence and does not automatically remove it. Geometric outlier handling remains separate; pose optimization divides out the reliability scale when applying its chi-square outlier threshold. The implementation does not replace ORB extraction or every descriptor-matching decision with a risk-filtered matcher.

### Loop-Risk Gating

[`LoopClosing::EvaluateLoopSafety()`](src/ORBSLAM2/src/LoopClosing.cc) identifies safe matches using the minimum reliability of the two endpoint observations. It measures their fraction among matches, their coverage relative to the safe-feature counts of both keyframes, and the symmetric KL divergence of their normalized spatial histograms. Coverage selects rejection or loose/strict KL policies; `ComputeSim3()` also applies `tau_safe`, and `UpdateLoopSwitch()` accumulates evidence with hysteresis and an optional high-confidence boost. Rejected candidates stop before correction, while an acceptable candidate can still be deferred if the gate is closed.

### Optional Tracking Guards

[`MotionGuard`](src/ORBSLAM2/src/MotionGuard.cc) uses pyramidal LK optical flow to compare motion distributions, optionally separating previous-frame features by reliability. After map-readiness and hysteresis checks, the guarded Tracking path can freeze the pose at a previous valid estimate and skip new-keyframe creation. This is a conditional intervention, not general dynamic-object removal, and is disabled by `patch_defense.enable_motion_guard: 0` in the current root configuration. An independent optional safe-ratio check can also limit keyframe insertion through `keyframe_use_safe_ratio`.

## Repository Layout

```text
SLAM/
├── README.md
├── args.yaml                        # Tracked defense configuration
├── best_args.yaml                   # Local research snapshot (ignored)
├── src/
│   ├── ORBSLAM2/
│   │   ├── src/ / include/          # ORB-SLAM2, PatchDefense, MotionGuard, integration
│   │   ├── Examples/                # Stereo/RGB-D executables, sources, camera YAMLs
│   │   ├── Thirdparty/              # Bundled modified DBoW2 and g2o
│   │   ├── Vocabulary/              # ORB vocabulary archive / extracted text
│   │   ├── CMakeLists.txt
│   │   └── build.sh                 # Current Ubuntu 20.04 build entry
│   ├── ORBSLAM3/                    # Separate implementation
│   └── DynaSLAM/                    # Separate implementation
├── scripts/
│   ├── README.md                    # Commands, CLI arguments, batch configuration
│   ├── run_orbslam2.sh              # ORB-SLAM2 RGB-D / KITTI entry
│   ├── run_orbslam3.sh              # ORB-SLAM3 RGB-D / KITTI entry
│   ├── run_batch_experiments.sh     # RGB-D/KITTI runs → EVO RMSE → CSV/Excel
│   ├── batch_experiments.yaml      # Batch experiment plan
│   ├── batch_args.yaml             # Preserved independent batch parameter template
│   ├── setup_ubuntu2004.sh          # Ubuntu dependency setup
│   └── lib/                        # Python single-run and batch implementations
├── tools/                          # Local-only research tools (ignored)
│   ├── code/                       # Data/configuration and experiment tools
│   ├── param_optimizer/            # Research optimization and metric utilities
│   ├── export_rosbag_rgbd.py        # Optional ROS bag export
│   └── association_tum.sh           # Legacy index-format conversion
├── yaml/                           # Custom camera configurations
├── docs/                           # Ubuntu migration, script audit, run documentation
├── .deps/                          # Local Pangolin source, installation, manifests
├── result/                         # Local outputs and migration evidence
└── optimization_hierarchical*/     # Local research artifacts
```

The [`.gitignore`](.gitignore) allows `src/`, `scripts/`, root `README.md`, and root `args.yaml`, while retaining the rule file itself. Build outputs and caches remain excluded within the allowed directories. `tools/`, `docs/`, `yaml/`, `.deps/`, `best_args.yaml`, datasets, and results are local-only and ignored. The four public Shell entries and their [usage reference](scripts/README.md) live in `scripts/`; Python implementations are included in `scripts/lib/`, so the single-run and batch entry points do not depend on ignored `tools/` files. A Git checkout still needs Pangolin sources and datasets prepared separately, plus an external camera YAML for custom recordings; the TUM/KITTI example camera files are included under `src/`.

## Installation on Ubuntu 20.04

### Dependencies

The recorded migration used Ubuntu 20.04.6 x86_64, GCC/G++ 9.4.0, CMake 3.16.3, OpenCV 4.2.0, Eigen 3.3.7, GLEW 2.1.0, and Pangolin v0.6. These are historical environment versions, not a claim of compatibility testing across other versions. The detailed historical record is in local-only `docs/UBUNTU2004_MIGRATION_RESULT.md`.

| Group | Requirements and handling |
| --- | --- |
| System build dependencies | `build-essential`, `cmake`, `pkg-config`, `libopencv-dev`, `libeigen3-dev` |
| Source/provenance tooling | Git; required by setup's commit/diff recording as well as source acquisition, but not installed by setup |
| Graphics and image libraries | `libglew-dev`, `libgl1-mesa-dev`, `libx11-dev`, `libjpeg-dev`, `libpng-dev` |
| Local dependency | Pangolin v0.6, source commit `dd801d244db3a8e27b7fe8020cd751404aa818fd`; setup builds it from `.deps/Pangolin` |
| Bundled third parties | Modified DBoW2 and g2o in `src/ORBSLAM2/Thirdparty`; built by the project |
| Python for the launchers | Python 3, NumPy, PyYAML; setup also installs Python OpenCV for supporting tools |
| Optional evaluation/research | evo, openpyxl, and optimizer-specific packages; unnecessary for a single SLAM run |
| Optional ROS tools | ROS is needed by bag export/live calibration tools, not offline KITTI/RGB-D execution |

ORB-SLAM2 uses C++11; the inspected Pangolin build uses C++14 for its own target. Pangolin remains a link dependency even for the headless executables. CUDA, ROS, conda, and a GPU are not required by these offline run paths.

### Prepare Dependency Sources

Start in this SVS workspace, with the intended `args.yaml` present; cloning upstream ORB-SLAM2 alone does not provide SVS. For exact historical reproduction, restore the preserved `.deps/Pangolin` source and `.deps/manifests` from the workspace distribution. The setup script does not download Pangolin. Git must already be installed; if it is absent, install it before source preparation:

```bash
sudo apt-get update
sudo apt-get install --no-install-recommends git
```

If that source directory is absent, the following obtains the pinned upstream source in the location expected by setup. This acquisition path is **statically reviewed, not runtime verified**; the historical build used the preserved local source, including its existing differences. Use this only when `.deps/Pangolin` does not already exist. The source location and clone syntax follow the [upstream Pangolin documentation](https://github.com/stevenlovegrove/Pangolin/blob/dd801d244db3a8e27b7fe8020cd751404aa818fd/README.md).

```bash
cd /path/to/SLAM
mkdir -p .deps
git clone --branch v0.6 --single-branch https://github.com/stevenlovegrove/Pangolin.git .deps/Pangolin
git -C .deps/Pangolin checkout dd801d244db3a8e27b7fe8020cd751404aa818fd
```

### Install and Build

Run the existing scripts as your normal user. `--install-apt` enables installation of missing packages via `sudo`; omit it when the listed system dependencies are already installed.

```bash
cd /path/to/SLAM
JOBS=4 bash scripts/setup_ubuntu2004.sh --install-apt
JOBS=4 bash src/ORBSLAM2/build.sh
```

[`setup_ubuntu2004.sh`](scripts/setup_ubuntu2004.sh) checks Ubuntu 20.04, installs only missing declared packages, and builds Pangolin into `.deps/pangolin-ubuntu2004`. It records package versions and the Pangolin commit/diff in `.deps/manifests`. [`build.sh`](src/ORBSLAM2/build.sh) builds DBoW2 → g2o → ORB-SLAM2 in component-specific `build_ubuntu2004` directories, extracts `ORBvoc.txt` if needed, and retains previous libraries/executables under `result/migration_build_*/previous`.

The relevant outputs are `libORB_SLAM2.so`, `stereo_kitti`, `stereo_kitti_headless`, `rgbd_tum`, and `rgbd_tum_headless`. Both `PatchDefense.cc` and `MotionGuard.cc` are included in the shared library target. The current build defaults to these dependency locations; override them only when using compatible installations:

```bash
OpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4 \
Pangolin_DIR="$PWD/.deps/pangolin-ubuntu2004/lib/cmake/Pangolin" \
JOBS=4 bash src/ORBSLAM2/build.sh
```

The full local workspace also contains `tools/code/check_environment.sh` for environment and dynamic-library diagnostics. That optional tool is ignored by Git and is not required by the published `scripts/` entry points.

Copied CMake caches, Pangolin exports, binaries, and virtual environments can retain paths or ABI requirements from another machine. The historical build predates this workspace's relocation; its success does not verify the current copies. Preserve old artifacts and use fresh build caches when moving the workspace. The launchers accept `PYTHON_BIN=/usr/bin/python3` and fall back to system Python when their default `.venv/bin/python` is not executable.

## Quick Start

All commands below run from the repository root. Replace `/path/to/...` with existing locations. The runners derive internal project paths from their script location and require the built executables and extracted vocabulary. Their default `args.yaml` is used unchanged; see [SVS Configuration](#svs-configuration) for OFF/ON runs.

### KITTI Stereo

Use synchronized, rectified left/right images from the [KITTI odometry dataset](https://www.cvlibs.net/datasets/kitti/eval_odometry.php). The default grayscale layout is:

```text
dataset/
├── sequences/
│   └── 04/
│       ├── image_0/000000.png ...
│       ├── image_1/000000.png ...
│       ├── times.txt               # One increasing timestamp per image pair
│       └── calib.txt               # Calibration to verify against the camera YAML
└── poses/04.txt                    # Optional GT, needed only for evaluation
```

[`run_orbslam2.sh kitti`](scripts/run_orbslam2.sh) supports `--sequence 00..21`. It selects `Examples/Stereo/KITTI00-02.yaml` for 00–02, `KITTI03.yaml` for 03, and `KITTI04-12.yaml` for 04–12. For 13–21 it requires an explicit `--camera-yaml`; verify the intrinsics and `Camera.bf` against that sequence's `calib.txt`. The runner does not derive calibration from `calib.txt`.

```bash
export KITTI_DATASET_ROOT=/path/to/dataset

# Check files, timestamps, configuration snapshot, and executable/library selection.
# This does not run SLAM or validate the physical calibration.
PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh kitti \
  --sequence 04 --headless --check-only

# Run the complete sequence with the root args.yaml.
PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh kitti \
  --sequence 04 --headless --output-root "$PWD/result/orbslam2_kitti"
```

Alternatively, pass the sequence directory directly:

```bash
PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh kitti \
  --dataset "$KITTI_DATASET_ROOT/sequences/04" \
  --camera-yaml "$PWD/src/ORBSLAM2/Examples/Stereo/KITTI04-12.yaml" \
  --headless
```

`--max-frames 40` limits a debug run to its first 40 input pairs; omission means the full sequence. Numeric dataset-directory names are used to infer the sequence calibration; for other directory names, explicitly provide the matching camera YAML. `--left-dir` / `--right-dir` can select different image folders, but their camera calibration must also match.

The examples with `--output-root result/orbslam2_kitti` create `result/orbslam2_kitti/<timestamp_algorithm_input_viewer_unique>/`; omitting the option uses `result/single_runs` as the parent. `CameraTrajectory.txt` is **12-column KITTI format**. The headless entry additionally saves `CameraTrajectoryTUM.txt` and `KeyFrameTrajectory.txt` in TUM format; the KITTI GUI entry only saves the KITTI camera trajectory. The input view uses image-directory symlinks and a separate `times.txt`, preserving the dataset.

### RGB-D

Use synchronized color/depth images with depth registered to the color camera. A supported layout is:

```text
rgbd_sequence/
├── rgb/...
├── depth/...
├── associations.txt                # Four-column RGB/depth index
└── groundtruth.txt                 # Optional, only if valid camera GT exists
```

`--dataset` and batch `datasets[].path` both refer to this one sequence directory, directly containing the image folders and association file. For `/data/TUM/sequence01/color`, `/data/TUM/sequence01/depth`, and `/data/TUM/sequence01/association.txt`, use `/data/TUM/sequence01` as the dataset path. The color folder may be called `rgb`, `color`, or another name: relative paths inside the association file determine the actual image locations.

Each association row contains RGB time, RGB image path, depth time, and depth image path. Times are in seconds; image paths below are relative to the sequence directory:

```text
1305031102.175304 rgb/1305031102.175304.png 1305031102.160407 depth/1305031102.160407.png
```

All three RGB-D single-run entries, [`run_orbslam2.sh rgbd`](scripts/run_orbslam2.sh), [`run_orbslam3.sh rgbd`](scripts/run_orbslam3.sh), and [`run_dynaslam_full.sh rgbd`](scripts/run_dynaslam_full.sh), first try a valid four-column `associations_tum.txt`, then `associations.txt`, then `association.txt`. Without a valid association file, they pair `rgb.txt` and `depth.txt` one-to-one within 0.02 seconds. Optional `--associations` selects an explicit file. The normalized index is written to the run directory, not the dataset; RGB timestamps must be finite and strictly increasing, and referenced files must exist.

For a TUM freiburg1 sequence:

```bash
export RGBD_SEQUENCE=/path/to/rgbd_dataset_freiburg1_xyz

PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh rgbd \
  --dataset "$RGBD_SEQUENCE" \
  --camera-yaml "$PWD/src/ORBSLAM2/Examples/RGB-D/TUM1.yaml" \
  --headless --check-only

PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh rgbd \
  --dataset "$RGBD_SEQUENCE" \
  --camera-yaml "$PWD/src/ORBSLAM2/Examples/RGB-D/TUM1.yaml" \
  --headless --output-root "$PWD/result/orbslam2_rgbd"
```

For a custom recording with an explicit index and its own calibration:

```bash
PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_camera.yaml \
  --associations /path/to/rgbd_sequence/associations.txt \
  --headless --output-root "$PWD/result/orbslam2_rgbd"
```

The camera file contains intrinsics/distortion, `Camera.RGB`, `Camera.bf`, `ThDepth`, ORB, and Viewer settings. `Tracking::GrabImageRGBD()` converts depth to floating-point meters using the reciprocal of `DepthMapFactor`: use the factor appropriate to the stored depth values. The existing configurations contain:

| Camera YAML | Current `DepthMapFactor` | Use |
| --- | --- | --- |
| `src/ORBSLAM2/Examples/RGB-D/TUM1.yaml` | 5000 | Corresponding freiburg1 camera/data |
| `src/ORBSLAM2/Examples/RGB-D/TUM2.yaml` | 5208 | Repository-specific existing value; provenance and matching data require verification |
| `src/ORBSLAM2/Examples/RGB-D/TUM3.yaml` | 5000 | Corresponding freiburg3 camera/data |
| `yaml/robot.yaml` | 1000 | Existing custom-camera calibration; not interchangeable with other cameras |

The [TUM format documentation](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/file_formats) describes its depth encoding and camera conventions. Do not silently substitute a generic depth factor for a dataset-specific calibration. Millimeter depth typically needs 1000; depth already stored in meters needs 1. The wrapper defaults to local-only `yaml/robot.yaml`, which is ignored by Git. For a Git checkout, explicitly select an included TUM camera file or an external custom calibration using `--camera-yaml`; `RGBD_DATASET` / `RGBD_CAMERA_YAML` can also supply defaults.

RGB-D saves TUM-format `CameraTrajectory.txt` and `KeyFrameTrajectory.txt` in its new run directory; the examples use `result/orbslam2_rgbd` as the parent, while the default parent is `result/single_runs`. A successful short recording run does not independently validate physical calibration, synchronization, or depth registration.

ORB-SLAM3 has the same single-run interface:

```bash
PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam3.sh rgbd \
  --dataset /path/to/rgbd_sequence --camera-yaml /path/to/matching_camera.yaml \
  --headless --max-frames 40

PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam3.sh kitti \
  --dataset /path/to/dataset/sequences/04 --camera-yaml /path/to/matching_kitti_camera.yaml \
  --max-frames 40
```

Its RGB-D entry uses `--no-viewer` when headless is selected. Its KITTI entry requires a working display and rejects headless requests. Both modes retain isolated outputs, camera/defense snapshots, index checks and trajectory row-count checks. See the [script reference](scripts/README.md) for defaults and options. ORB-SLAM2's previous separate RGB-D/KITTI shell launchers have been replaced by `run_orbslam2.sh rgbd|kitti`.

All three single-run wrappers accept `--output-root DIR` as a parent directory and allocate a new timestamped child containing the algorithm, input type and display mode plus a unique suffix. Reusing the parent does not overwrite previous results. DynaSLAM keeps `--output-dir` as an alias for this parent-directory behavior; `--masks` independently selects an existing reusable mask cache.

### Viewer and Run Controls

| Option | Implemented behavior |
| --- | --- |
| `--headless` or `--viewer off` | Use the headless executable with Viewer disabled in `System` |
| `--viewer auto` | Default: prefer the GUI when available; fall back for recognized graphics-initialization failures |
| `--max-frames N` | Limit inputs for debugging; default 0 means no limit |
| `--check-only` | Check input indexes/files, parameter copying, and executable/library selection without running SLAM |
| `--vocabulary PATH` | Override `src/ORBSLAM2/Vocabulary/ORBvoc.txt` |
| `--args-yaml PATH` | Select the defense parameter file |
| `--output-root PATH` | Select a parent directory; each run gets a new timestamp/algorithm/input/viewer directory with a unique suffix (default parent: result/single_runs) |

The runner retains separate attempt logs on a GUI-to-headless fallback; ordinary tracking errors are not retried as graphics failures. Ctrl+C requests termination and preserves available outputs; the run is marked interrupted. Headless entries include signal handling for partial trajectory saving.

## SVS Configuration

Camera calibration and SVS configuration are separate files. The ORB-SLAM2/3 single-run launchers default to root `args.yaml`, which currently contains **`use_patch_defense: 0`**. The implemented master switch is the top-level OpenCV FileStorage YAML key:

```yaml
%YAML:1.0
use_patch_defense: 1
patch_defense:
  enable_weighted_frontend: 1
  enable_weighted_ba: 1
  enable_loop_defense: 1
```

This is a structural excerpt, not a replacement for the complete research configuration. To prepare separate OFF/ON copies while preserving all other parameters and the YAML header:

```bash
sed 's/^use_patch_defense:.*/use_patch_defense: 0/' args.yaml > args_svs_off.yaml
sed 's/^use_patch_defense:.*/use_patch_defense: 1/' args.yaml > args_svs_on.yaml

PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh kitti \
  --dataset /path/to/dataset/sequences/04 --headless \
  --args-yaml "$PWD/args_svs_off.yaml" --output-root "$PWD/result/kitti_off"

PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh kitti \
  --dataset /path/to/dataset/sequences/04 --headless \
  --args-yaml "$PWD/args_svs_on.yaml" --output-root "$PWD/result/kitti_on"
```

For RGB-D, use the same `--args-yaml` option with the matching dataset and camera arguments from Quick Start. With the master switch at 0, the feature-defense pass is bypassed, frame weights start at 1, weighted estimator scaling is disabled, and the SVS loop gate is bypassed. This selects the defense-disabled path of this modified codebase, not a separate upstream ORB-SLAM2 executable.

Frequently used keys under `patch_defense` are:

| Keys | Meaning |
| --- | --- |
| `enable_local_statistics`, `enable_density_stat`, `enable_descriptor_stat`, `enable_orientation_stat` | Local-statistics/candidate branch controls |
| `multi_scale_cells`, `candidate_score_threshold`, `candidate_weight_*` | Grid resolutions and candidate scoring |
| `enable_risk_mask`, `risk_mask_scope`, `enable_pyramid_risk` | Mask enablement, 0 = global / 1 = candidate ROI, and pyramid sampling |
| `enable_temporal_consistency`, `temporal_scope` | Temporal branch; 0 = global / 1 = candidates |
| `enable_weighted_frontend`, `enable_weighted_ba` | Geometric-estimator and BA weight usage |
| `w_min`, `w_floor`, `weight_mask`, `weight_temp` | Feature-weight floor, optimizer scaling floor, and fusion exponents |
| `enable_loop_defense`, `safe_weight_threshold`, `tau_safe`, `loop_cover_*`, `loop_kl_*`, `loop_state_*` | Loop evidence and gate settings |
| `enable_motion_guard`, `keyframe_use_safe_ratio` | Optional tracking/keyframe interventions; both currently disabled |
| `logging`, `log_candidate_gate`, `log_temporal`, `log_loop_defense` | Console diagnostics, captured in `slam.log` |
| `loop_match_output_dir` | Optional loop-match image output; independent of the master defense switch |

The full set of loaded keys is defined in [`LoadPatchDefenseConfig()`](src/ORBSLAM2/src/PatchDefense.cc) and [`PatchDefenseConfig`](src/ORBSLAM2/include/PatchDefense.h). Existing YAML entries `defense_orbslam2_lost_policy` and `loop_disable_after_first` are not read by this C++ loader; their presence does not establish those runtime behaviors.

The runner copies the selected parameter file byte-for-byte into the new run directory and sets `ORB_SLAM_ARGS` to that snapshot. For direct executable calls, the loader first tries `ORB_SLAM_ARGS`, then `args.yaml` in the working directory and up to five parent directories; absent configuration falls back to C++ defaults with defense disabled. Use an explicit snapshot for reproducibility. Defense ON does not imply verbose per-frame logging: inspect the snapshot and enable the desired log keys separately.

## Outputs

Typical run contents, conditional on the selected executable and actual events:

```text
result/orbslam2_rgbd/<timestamp_algorithm_input_viewer_unique>/
├── args.yaml                       # Unchanged defense-parameter snapshot
├── camera.yaml                     # Camera snapshot
├── associations.txt                # RGB-D normalized input index
├── run.json                        # Input, mode, defense setting, attempts, exit/status
├── CameraTrajectory.txt            # Copied from the final attempt
├── KeyFrameTrajectory.txt          # When emitted by that executable
└── 01_headless/
    ├── slam.log                    # Command, ORB_SLAM_ARGS, stdout and stderr
    ├── CameraTrajectory.txt
    ├── KeyFrameTrajectory.txt
    └── output_match/               # Optional, if configured and a loop is corrected
```

KITTI uses `times.txt` and an `input_sequence/` view instead of `associations.txt`, and its headless run also provides `CameraTrajectoryTUM.txt`. A GUI attempt uses `01_viewer/`; fallback uses a subsequent `02_headless/` directory. The logs are named **`slam.log`**, not `run.log`; PatchDefense, MotionGuard, and LoopDefense diagnostics are conditional console messages inside these logs. Configured loop-match images are named `loop_match_kf<ID>_with_<ID>_n<N>.png`; a relative output path is resolved inside the attempt directory and can produce images even with the master defense switch off.

The runner records `expected_frames`, `trajectory_frames`, return codes, and states such as `completed`, `incomplete_trajectory`, `no_trajectory`, `failed`, and `interrupted`. A normal process exit with a missing or incomplete camera trajectory is treated as failure, with outputs retained. Completion is not an accuracy certificate: the KITTI saver does not filter lost-frame flags in the same way as the TUM saver, so inspect tracking logs as well as row counts. The map is maintained in memory and can be viewed; these runners do not export a serialized map file.

## Evaluation

### Metrics and Ground Truth

ATE measures global position error after a stated association/alignment protocol. evo reports this through `evo_ape` with `trans_part`, including an RMSE in meters. RPE compares relative motions over a specified interval; report the interval/unit, translation or rotation component, and pair-selection policy. See the [official evo metric definitions](https://github.com/MichaelGrupp/evo/wiki/Metrics).

Use GT for the same sequence, sensor coordinate frame, time base, and units. [Public KITTI odometry GT](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) is available for sequences 00–10; a self-recorded RGB-D sequence needs independently established camera GT. Wheel odometry is not automatically camera GT: any conversion needs the appropriate calibrated extrinsics and synchronization. The single-run launchers do not calculate ATE/RPE or generate GT.

Choose the reader by the actual saved format, following [evo's format specification](https://github.com/MichaelGrupp/evo/wiki/Formats):

| Estimate | Format | Matching reference and evaluator |
| --- | --- | --- |
| KITTI `CameraTrajectory.txt` | 12 entries: row-major top 3 rows of camera pose matrix; no timestamps | KITTI poses with identical frame correspondence; `evo_ape kitti` / `evo_rpe kitti` |
| KITTI headless `CameraTrajectoryTUM.txt` | `timestamp tx ty tz qx qy qz qw` | GT converted with the real KITTI timestamps; `evo_ape tum` / `evo_rpe tum` |
| RGB-D `CameraTrajectory.txt` | Eight-column TUM format | Timestamped camera GT in TUM format; `evo_ape tum` / `evo_rpe tum` |
| `KeyFrameTrajectory.txt` | Sparse TUM-format keyframe trajectory | Evaluate as sparse keyframes and report coverage; not a full-frame replacement |

### evo Commands

The following CLI examples were checked against the repository's saver/runner code and evo's [APE](https://github.com/MichaelGrupp/evo/blob/v1.30.0/evo/main_ape_parser.py) / [RPE](https://github.com/MichaelGrupp/evo/blob/v1.30.0/evo/main_rpe_parser.py) argument definitions. The project-local `.venv-eval` provides evo 1.30.0, NumPy, PyYAML, and openpyxl from [batch_requirements.txt](scripts/batch_requirements.txt). The batch shell entry automatically selects this environment unless `PYTHON_BIN` is supplied; for the direct CLI examples below, activate it with `source .venv-eval/bin/activate` first. Installation and dependency consistency were verified on Python 3.8, along with real EVO scoring of synthetic TUM/KITTI trajectories and CSV/Excel export. No full-sequence SLAM accuracy benchmark or RPE evaluation was performed during this dependency setup.

For a full KITTI 04 run with matching full GT:

```bash
export RUN_DIR=/path/to/result/orbslam2_kitti/RUN_DIRECTORY
export KITTI_GT=/path/to/dataset/poses/04.txt

evo_ape kitti "$KITTI_GT" "$RUN_DIR/CameraTrajectory.txt" \
  -r trans_part --align --save_results "$RUN_DIR/ape_se3.zip"
evo_rpe kitti "$KITTI_GT" "$RUN_DIR/CameraTrajectory.txt" \
  -r trans_part --delta 1 --delta_unit f --save_results "$RUN_DIR/rpe_1frame.zip"
```

KITTI files must have equal row counts **and** identical frame correspondence. For a first-40-frame debug run, prepare `head -n 40 "$KITTI_GT" > "$RUN_DIR/gt_first40.txt"` and use that reference instead. This truncation is valid only for a matching prefix with no missing or reordered poses; it cannot repair tracking gaps. These evo metrics are not the KITTI leaderboard's segment-based benchmark scores.

For RGB-D with valid TUM-format camera GT:

```bash
export RUN_DIR=/path/to/result/orbslam2_rgbd/RUN_DIRECTORY
export RGBD_GT=/path/to/rgbd_sequence/groundtruth.txt

evo_ape tum "$RGBD_GT" "$RUN_DIR/CameraTrajectory.txt" \
  -r trans_part --align --t_max_diff 0.02 --save_results "$RUN_DIR/ape_se3.zip"
evo_rpe tum "$RGBD_GT" "$RUN_DIR/CameraTrajectory.txt" \
  -r trans_part --delta 1 --delta_unit f --t_max_diff 0.02 \
  --save_results "$RUN_DIR/rpe_translation_1frame.zip"
evo_rpe tum "$RGBD_GT" "$RUN_DIR/CameraTrajectory.txt" \
  -r angle_deg --delta 1 --delta_unit f --t_max_diff 0.02 \
  --save_results "$RUN_DIR/rpe_rotation_1frame.zip"
```

The example timestamp tolerance is 0.02 seconds, matching the batch evaluator's default; choose and report a justified tolerance for other recordings. A one-frame RPE here refers to successive associated poses. With gaps, it need not represent a constant elapsed time.

`--align` applies SE(3) rotation/translation alignment and preserves metric scale. Adding `--correct_scale` changes that protocol to Sim(3), which also estimates scale; scale-only correction uses `--correct_scale` without `--align`. Prefer scale-preserving evaluation for stereo/RGB-D unless the experimental protocol explicitly requires otherwise, and label any scale-corrected results separately. These distinctions follow [evo's alignment documentation](https://github.com/MichaelGrupp/evo/wiki/Metrics#alignment).

For OFF/ON comparisons, keep data, calibration, inputs, non-switch parameters, GT association, alignment, and failure criteria fixed. Report trajectory coverage and tracking failures alongside errors; exclude neither failures nor missing poses without disclosing the policy. No accuracy or attack-defense percentage is supplied here because a publishable comparison was not established by the inspected evidence.

## Research Notes and Validation Status

The local-only Ubuntu migration report (`docs/UBUNTU2004_MIGRATION_RESULT.md`) and retained invocation records, `run.json` files, trajectories, and `slam.log` files document the following **historical checks on 2026-11-07**:

| Check | Evidence-supported scope |
| --- | --- |
| Dependency/build path | Preserved Pangolin source, DBoW2, g2o, modified ORB-SLAM2, and four relevant GUI/headless targets built in the historical location |
| KITTI 04, SVS OFF/ON | Headless first-40-frame runs recorded 40 camera poses and exit 0; ON logs contain per-frame PatchDefense processing |
| Custom RGB-D recording `_20`, SVS OFF/ON | Headless first-40-frame runs recorded 40 camera poses and exit 0 with the recording-specific camera YAML |
| Custom RGB-D recording `_00` | Tracking failed; only 1/40 poses remained. The corrected runner reported `incomplete_trajectory` and exit 1 |
| Actual GUI display, loop Gate decisions, ATE/RPE, complete-sequence/attack benchmarking | Not established by these migration short runs |

The retained local evidence directory is `result/migration_20261107_225018/`; it is not a public dataset or a required download. The checked records include `smoke-invocations.json`, `rgbd20-invocations.json`, `run-status-postcheck.json`, and the corresponding per-run outputs. Historical paths in those records reflect the original run location. This README's full-sequence, TUM-example, pinned-upstream dependency bootstrap, and evo commands have only been statically reviewed; historical short runs do not verify those exact scenarios or execution after relocation.

The ignored local `tools/param_optimizer/` directory contains research parameter-search and metric utilities. The migrated [run_batch_experiments.sh](scripts/run_batch_experiments.sh) provides RGB-D/KITTI experiment matrices, TUM/KITTI evo APE RMSE evaluation, and CSV/Excel exports through `scripts/lib/batch_experiments.py`. Its [script reference](scripts/README.md) documents the configuration, evaluation environment, manually selected per-dataset GT files and trajectory formats, resume behavior, and `--check` / `--report-only` commands. The independent batch parameter template is `scripts/batch_args.yaml`; its contents can be maintained separately from root `args.yaml`. No complete batch experiment was executed as part of this migration. Some older local tools still contain machine-specific paths, shared-configuration writes, or output cleanup; consult local-only `docs/UBUNTU2004_SCRIPT_AUDIT.md` before using them. Their historical parameter comments are not treated as verified benchmark results.

DynaSLAM provides GUI and headless RGB-D/KITTI targets from shared sources. The full setup script builds the original Mask R-CNN with an isolated Python 3.7 / TensorFlow 1.15 runtime; RGB-D geometry, pretracking and inpainting are enabled by default. The full runner explicitly enables neural inference and forces all supported RGB-D stages on. Stereo retains its original semantic-masking path. See the [setup and execution reference](scripts/README.md#10-setup_dynaslam_fullsh完整-dynaslam-编译) for commands, supported inputs and verification evidence. On 2026-11-08, full-mode headless runs completed 36 RGB-D frames and 12 KITTI stereo pairs with valid trajectories and nonzero neural masks. RGB-D reached five geometry reference keyframes and executed 24 correction calls; both GUI targets also completed six-frame runs with actual windows observed. GUI selection is independent of algorithm features; these short runtime checks do not establish localization accuracy.

The single-run shell entries are now organized by algorithm: `run_orbslam2.sh rgbd|kitti`, `run_orbslam3.sh rgbd|kitti`, and the existing `run_dynaslam_full.sh rgbd|kitti`. ORB-SLAM2/3 share `scripts/lib/slam_runner.py`. On 2026-11-08, all four ORB-SLAM2/3 combinations completed 12-frame runs through the new wrappers with valid trajectories, and 26 Python regression tests passed. The ORB-SLAM3 KITTI wrapper requires a display; its RGB-D wrapper appends `--no-viewer` for headless operation.

All three systems report the defense configuration loaded by Tracking before processing images. With `use_patch_defense: 1`, the startup message is `<algorithm> Version:SVS CopyRight(C) 2026 Korey,Chongqing University of Posts and Telecommunications.`; with `0`, it is `SVS defense is disabled; running the original <algorithm> pipeline.` This replaces the fixed `Modify By Korey (2026-01-05)` line and preserves the original project copyright notices. See the [script reference](scripts/README.md#03-默认参数对照) for each algorithm's exact message.

ORB-SLAM3 was rebuilt in the current project directory on 2026-11-08. Its rectified-stereo settings printer now skips the absent independent right-camera object, fixing the KITTI startup crash. KITTI sequence 04 completed all 271 stereo pairs with SVS both OFF and ON, producing 271 valid poses per run and showing a working Viewer; a 36-frame RGB-D headless regression also passed. Three KITTI settings tests and dynamic-library checks passed. See the [build and execution reference](scripts/README.md#12-orb-slam3重新编译与-kitti-双目运行); these checks did not evaluate RMSE.

Existing migration/audit documents contain older path and configuration snapshots, including a previous defense-switch value. For current runtime behavior, use the launchers, `LoadPatchDefenseConfig()`, and the parameter snapshot saved by the actual run.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| Vocabulary missing / wrong vocabulary path | Confirm `src/ORBSLAM2/Vocabulary/ORBvoc.txt`; the build script extracts the supplied archive. Override using `--vocabulary` when needed |
| Settings or defense YAML cannot be loaded | Check file paths, the OpenCV `%YAML:1.0` header, the expected camera fields, and `ORB_SLAM_ARGS` / `--args-yaml`. An existing file alone does not prove it parses correctly |
| Missing libraries, OpenCV/Pangolin symbol or ABI errors | Inspect dynamic-library resolution with `ldd`, dependency locations `OpenCV_DIR` / `Pangolin_DIR`, and current build artifacts. Keep one compatible OpenCV installation across ORB-SLAM2/DBoW2; rebuild copied artifacts with fresh caches |
| Dataset path or sequence errors | Pass `--dataset` explicitly or set `KITTI_DATASET_ROOT`; KITTI expects six-digit PNG names and increasing `times.txt`. Sequences 13–21 require explicit calibration |
| DISPLAY / X11 / GLX failure | Use `--headless` or `--viewer off`; `--viewer auto` only falls back for recognized graphics errors. Real GUI display remains separately unverified |
| Python import/interpreter failure | Use `PYTHON_BIN=/usr/bin/python3` with NumPy/PyYAML installed; do not rely on a virtual environment copied from another machine |
| RGB-D format mismatch or poor tracking | Verify four-column associations, file existence, color order, registered depth, matching intrinsics, and `DepthMapFactor`; a short or nonempty trajectory is insufficient evidence of reliable tracking |

## Citation

No verified public SVS citation metadata was found in this workspace. No SVS BibTeX, venue, DOI, or acceptance claim is provided. Until a manuscript is supplied, identify the repository and the exact revision/configuration used in an experiment.

Please also cite the underlying [ORB-SLAM2 paper](https://arxiv.org/abs/1610.06475) when using its stereo/RGB-D system. The following entry is retained from the [upstream README included in this workspace](src/ORBSLAM2/README.md):

```bibtex
@article{murORB2,
  title={{ORB-SLAM2}: an Open-Source {SLAM} System for Monocular, Stereo and {RGB-D} Cameras},
  author={Mur-Artal, Ra\'ul and Tard\'os, Juan D.},
  journal={IEEE Transactions on Robotics},
  volume={33},
  number={5},
  pages={1255--1262},
  doi={10.1109/TRO.2017.2705103},
  year={2017}
}
```

## Acknowledgments and License

This work builds on [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2), its bundled modified DBoW2 and g2o, and OpenCV, Eigen, and Pangolin. The [included dependency notice](src/ORBSLAM2/Dependencies.md) documents the upstream components; KITTI, TUM, and evo are acknowledged where their datasets, formats, or evaluation tools are used.

The existing [ORB-SLAM2 license notice](src/ORBSLAM2/LICENSE.txt) states GPLv3 and refers to its dependency notices. No separate top-level SVS license file was found; this README does not introduce a new license or replace the existing component notices.
