<p align="center">
  <img src="src/resources/svs-logo.png" alt="SVS: visual perception, texture spoofing, and SLAM defense" width="700">
</p>

<h1 align="center">SVS — Shielding Visual SLAM Against Texture-Based Spoofing</h1>

<p align="center">
  A feature-reliability framework for robust visual SLAM in normal and attacked scenes.
</p>

<p align="center">
  <a href="https://www.kaggle.com/ccs2467/datasets">📦 Datasets</a> <span></span> <a href="https://www.youtube.com/@ccs2467">🎬 Vedio</a>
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

## 📊 Attack & Defense Demonstration

<p align="center">
  <img src="src/resources/Attack%26%26Defense.png" alt="Attack and SVS comparison: loop-frame matches and maps, with map folding under attack and correct loop closure under defense" width="900">
</p>

*Qualitative comparison: (a–b) matching and map folding under attack; (c–d) matching and correct loop closure with SVS.*

In this example, the attacked run exhibits erroneous loop associations and a folded map, while the SVS run shows the corrected loop structure. The figure illustrates one attack/defense case; it does not establish aggregate localization accuracy or attack/defense success rates.

## 🧩 Supported SLAM Systems

| SLAM system | Role | Confirmed SVS integration in this repository | KITTI Stereo / RGB-D runner |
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

### G. Batch Experiments

[run_batch_experiments.sh](scripts/run_batch_experiments.sh) schedules repeated OFF/ON runs, evaluates trajectories with evo APE RMSE, and exports CSV/Excel summaries. Prepare a Python evaluation environment with the [batch requirements](scripts/batch_requirements.txt), then copy the plan **within `scripts/`** to preserve its relative paths:

```bash
cp scripts/batch_experiments.yaml scripts/my_batch.yaml
# Edit my_batch.yaml: dataset paths, GT, matching cameras, enabled algorithms,
# run counts, and a new output_dir. Paths in the plan are relative to the YAML.
bash scripts/run_batch_experiments.sh --config scripts/my_batch.yaml --check
bash scripts/run_batch_experiments.sh --config scripts/my_batch.yaml
```

The runner uses `.venv-eval/bin/python` when available; set `PYTHON_BIN` for another prepared environment. The plan uses independent `scripts/batch_args.yaml` and per-run copies. See the [batch reference](scripts/README.md#7-run_batch_experimentssh%E8%87%AA%E5%8A%A8%E8%BF%90%E8%A1%8C%E5%B9%B6%E7%94%9F%E6%88%90-rmse-%E8%A1%A8%E6%A0%BC) for setup, trajectory formats, resuming, and report options.

## 📦 Datasets

### JetAuto RGB-D Dataset

The **📦 Datasets** link at the top of this README points to [our RGB-D dataset collected using a JetAuto mobile robot](https://www.kaggle.com/ccs2467/datasets).

### Public Benchmarks and SVS Stability

We use **KITTI Odometry** and **TUM RGB-D** to evaluate SVS stability in normal scenes without texture-spoofing attacks, comparing localization accuracy with SVS disabled (**OFF**) and enabled (**ON**).

- [KITTI Odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php): rectified stereo sequences 00, 01, 04, and 05.
- [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset): RGB-D sequences `freiburg1_room`, `freiburg3_nostructure_texture_near_withloop`, and `freiburg3_structure_texture_near`.

For each sequence, **ORB-SLAM2** is evaluated over five independent runs with SVS OFF and five with SVS ON. All five runs in each mode have valid evaluation results. We report the **median of the five evo APE RMSE values**, in meters (lower is better). Change is `(ON median − OFF median) / OFF median × 100%`. The **OFF fluctuation amplitude** is the maximum minus the minimum RMSE across the five original ORB-SLAM2 runs without SVS.

| Benchmark | Sequence | SVS OFF median RMSE (m) | SVS ON median RMSE (m) | Change | OFF fluctuation amplitude (m) |
| --- | --- | ---: | ---: | ---: | ---: |
| KITTI Stereo | 00 | 1.302410 | 1.334025 | +2.43% | 0.066461 |
| KITTI Stereo | 01 | 10.361011 | 9.434739 | −8.94% | 1.146797 |
| KITTI Stereo | 04 | 0.217308 | 0.207144 | −4.68% | 0.106826 |
| KITTI Stereo | 05 | 0.751782 | 0.791263 | +5.25% | 0.104205 |
| TUM RGB-D | `freiburg1_room` | 0.075244 | 0.087363 | +16.11% | 0.018373 |
| TUM RGB-D | `freiburg3_nostructure_texture_near_withloop` | 0.017492 | 0.012333 | −29.49% | 0.009430 |
| TUM RGB-D | `freiburg3_structure_texture_near` | 0.012030 | 0.009346 | −22.31% | 0.003062 |

Unmodified ORB-SLAM2 itself exhibits upward and downward RMSE fluctuations across repeated runs. Relative to this baseline, **all increases in median RMSE after enabling SVS remain within the original ORB-SLAM2 fluctuation amplitude**. Median RMSE decreases on the other four sequences. These median results support SVS stability in normal scenes relative to the baseline's inherent run-to-run variation.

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
| [run_batch_experiments.sh](scripts/run_batch_experiments.sh) | Repeated experiments, evo evaluation, and reports |
| [setup_ubuntu2004.sh](scripts/setup_ubuntu2004.sh) | Core Ubuntu dependencies and local Pangolin build |
| [setup_dynaslam_full.sh](scripts/setup_dynaslam_full.sh) | DynaSLAM runtime, model preparation, and build |

## 🙏 Acknowledgments

SVS builds on [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2), with integrations in [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) and [DynaSLAM](https://github.com/BertaBescos/DynaSLAM). We acknowledge their authors and the OpenCV, Eigen, Pangolin, DBoW2, and g2o communities.

The included [ORB-SLAM2 notice](src/ORBSLAM2/LICENSE.txt) specifies GPLv3; [ORB-SLAM3](src/ORBSLAM3/LICENSE) includes GPLv3; [DynaSLAM](src/DynaSLAM/LICENSE.txt) includes CC BY-NC 4.0 terms alongside its ORB-SLAM2-derived code. Retain all applicable upstream copyright and license notices, including dependency notices. No separate top-level SVS license is specified in this repository.
