# scripts 使用说明

最常用的完整命令和默认值见下面的[第 0 节](#0-直接运行命令与默认参数)。所有命令均使用当前的根目录参数 `--output-root`。

本目录提供环境准备、KITTI 单次运行、RGB-D 单次运行，以及 **RGB-D / KITTI 自动运行 → TUM / KITTI EVO RMSE 评价 → CSV/Excel 汇总**。以下命令从项目根目录执行，`/path/to/...` 需要替换为真实路径；相对 CLI 路径通常相对于当前终端目录，批量 YAML 内的相对路径则相对于该 YAML 文件。

本目录命令已核对源码与参数；手动 GT、双格式输入与评价另有不启动真实 SLAM/EVO 的定向单测。DynaSLAM 完整功能已在当前 Ubuntu 20.04 环境构建，并完成真实 Mask R-CNN、RGB-D/KITTI 序列和 GUI/headless 短测，详见第 11 节。完整批量实验与 ATE/RPE 精度评价尚未进行。完整项目介绍及编译方法见 [根 README](../README.md)。

## 0. 直接运行：命令与默认参数

### 0.1 当前机器：KITTI 07 的三种算法命令

先进入项目根目录。下面三条分别运行一种算法，按需要选择执行；数据目录中应直接包含 `image_0/`、`image_1/`、`times.txt`。

```bash
cd /home/korey/my_work/SLAM

# ORB-SLAM2：无窗口，自动按序列 07 选择该算法的 KITTI04-12.yaml。
bash scripts/run_orbslam2.sh kitti \
  --dataset /home/korey/my_work/datasets/dataset/sequences/07 \
  --headless

# ORB-SLAM3：双目目前必须显示窗口，需要有效 DISPLAY/OpenGL。
bash scripts/run_orbslam3.sh kitti \
  --dataset /home/korey/my_work/datasets/dataset/sequences/07

# DynaSLAM：默认无窗口；复用之前同一 KITTI 07 序列的掩码。
bash scripts/run_dynaslam_full.sh kitti \
  --dataset /home/korey/my_work/datasets/dataset/sequences/07 \
  --camera-yaml src/DynaSLAM/Examples/Stereo/KITTI04-12.yaml \
  --masks "$PWD/result/dynaslam_kitti_run/masks"
```

以上未写 `--output-root`，因此均在 `result/single_runs/` 下自动创建新运行子目录；未写 `--args-yaml`，因此读取根 `args.yaml`。DynaSLAM 的 `--masks` 指向已有缓存，不是新的结果目录；缓存缺失的帧会继续推理并补存。ORB-SLAM2 如需自动优先显示窗口，可去掉 `--headless`；DynaSLAM 如需窗口，在其命令末尾加 `--viewer`。

### 0.2 RGB-D / TUM 的三种算法命令

将 `/path/to/rgbd_sequence` 替换为单个序列根目录，即直接包含 `color/`（或 `rgb/`）、`depth/`、关联文件的那一级；相机 YAML 必须匹配实际数据。

```bash
cd /home/korey/my_work/SLAM

# ORB-SLAM2：自动查找序列目录中的关联文件。
bash scripts/run_orbslam2.sh rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_orbslam2_camera.yaml \
  --headless

# ORB-SLAM3：自动查找关联文件，并自动转换为该入口支持的 --no-viewer。
bash scripts/run_orbslam3.sh rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_orbslam3_camera.yaml \
  --headless

# DynaSLAM：自动查找关联文件，默认无窗口。
bash scripts/run_dynaslam_full.sh rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_dynaslam_camera.yaml
```

三个算法的 RGB-D 入口自动查找顺序相同：`associations_tum.txt`、`associations.txt`、`association.txt`；没有有效关联文件时，使用 `rgb.txt`、`depth.txt` 在 0.02 秒内一一配对。均可追加 `--associations /path/to/custom.txt` 显式指定四列文件；整理后的索引保存为本次结果子目录中的 `associations.txt`，不修改数据集。

**DynaSLAM 的 RGB-D / KITTI 单次运行默认就保存 Mask R-CNN 掩码，无需添加参数。** 缓存位置为本次结果子目录的 `masks/`，KITTI 在其中分为 `imLeft/`、`imRight/`。`--masks DIR` 用于指定缓存位置或复用之前同一序列的缓存，已有帧读取、缺失帧推理并补存；只有显式传入 `--masks no_save` 才关闭缓存读写。RGB-D 的 `--save-images` 额外保存修复后的 RGB、深度和最终掩码到 `inpaint/`，与默认的语义掩码缓存分开。

### 0.3 默认参数对照

| 参数 / 行为 | ORB-SLAM2 | ORB-SLAM3 | DynaSLAM |
| --- | --- | --- | --- |
| 输入类型 | 首个参数 `rgbd` 或 `kitti` | 同左 | 同左 |
| `--output-root` | 项目 `result/single_runs` | 同左 | 同左 |
| `--args-yaml` | 项目根 `args.yaml` | 同左 | 同左 |
| SVS 总开关 | 读取所选参数文件中的 `use_patch_defense: 0/1`，不强制改写 | 同左 | 同左；与 Mask R-CNN 独立 |
| `--vocabulary` | `src/ORBSLAM2/Vocabulary/ORBvoc.txt` | `src/ORBSLAM3/Vocabulary/ORBvoc.txt` | `src/DynaSLAM/Vocabulary/ORBvoc.txt` |
| 显示模式 | 默认 `--viewer auto`，可用窗口时优先显示；`--headless` 强制无窗口 | RGB-D 同左；KITTI 必须开窗口 | 默认无窗口；`--viewer` 开窗口 |
| RGB-D `--dataset` | `RGBD_DATASET`，否则 `${HOME}/datasets/rgbd` | 同左 | 必填 |
| RGB-D `--camera-yaml` | `RGBD_CAMERA_YAML`，否则项目 `yaml/robot.yaml` | `RGBD_CAMERA_YAML`，否则项目 `yaml/ORBSLAM3.yaml` | 必填 |
| KITTI `--dataset` | `KITTI_DATASET_ROOT/sequences/NN`，根默认 `${HOME}/datasets/dataset` | 同左 | 必填，直接指向 `sequences/NN` |
| KITTI `--sequence` | 显式参数优先，其次数值数据目录名、`KITTI_SEQUENCE`、`00` | 同左 | 无该参数，直接传 `--dataset` |
| KITTI `--camera-yaml` | 默认按序列选 00–02 / 03 / 04–12 预设；13–21 必须显式指定 | 同左，使用 ORB-SLAM3 自己的预设 | 必填，使用 DynaSLAM 自己的标定 |
| RGB-D `--associations` | 默认自动查找，可显式覆盖 | 同左 | 同左 |
| `--max-frames` | `0`，即全序列 | 同左 | 不支持 |
| `--check-only` | 默认关闭；指定后只检查、不启动 SLAM | 同左 | 不支持 |
| `--masks` | 不支持 | 不支持 | 默认保存到 `<本次运行子目录>/masks`；可指定旧缓存；`no_save` 关闭缓存读写 |
| `--save-images` | 不支持 | 不支持 | 默认关闭，仅 RGB-D 支持 |
| DynaSLAM 原有动态处理 | — | — | Mask R-CNN 开启；RGB-D 强制几何处理、预跟踪、背景修复开启 |

表中的相机默认路径供当前本地工作区使用，选择其他数据时应显式提供匹配标定。`RGBD_DATASET`、`RGBD_CAMERA_YAML`、`KITTI_DATASET_ROOT`、`KITTI_SEQUENCE` 是环境变量；CLI 中显式提供的路径优先。DynaSLAM 不接受 `--headless`，默认已经无窗口，也不接受 `--viewer off`。DynaSLAM 的旧 `--output-dir` 仍兼容，但同样表示根目录。

当前根 `args.yaml` 的 `use_patch_defense: 0` 表示默认关闭 SVS；改成 `1` 或用 `--args-yaml` 指定另一份参数文件后，重新启动入口即可按该文件运行。DynaSLAM 的 Mask R-CNN 和 RGB-D 完整处理默认仍然开启。

三个算法的启动提示使用实际加载的防御开关，替换原固定的 `Modify By Korey (2026-01-05)` 行；原项目版权信息继续显示：

| 算法 | `use_patch_defense: 1` | `use_patch_defense: 0` |
| --- | --- | --- |
| ORB-SLAM2 | `ORB-SLAM2 Version:SVS CopyRight(C) 2026 Korey,Chongqing University of Posts and Telecommunications.` | `SVS defense is disabled; running the original ORB-SLAM2 pipeline.` |
| ORB-SLAM3 | `ORB-SLAM3 Version:SVS CopyRight(C) 2026 Korey,Chongqing University of Posts and Telecommunications.` | `SVS defense is disabled; running the original ORB-SLAM3 pipeline.` |
| DynaSLAM | `DynaSLAM Version:SVS CopyRight(C) 2026 Korey,Chongqing University of Posts and Telecommunications.` | `SVS defense is disabled; running the original DynaSLAM pipeline.` |

提示在 Tracking 完成配置加载后、开始处理图像前打印。`use_patch_defense: 0` 仅关闭 SVS 防御；DynaSLAM 原有动态处理仍按自身配置执行。

### 0.4 指定结果根目录与防御配置

三个单次入口都可以追加 `--output-root /path/to/results` 和 `--args-yaml /path/to/args.yaml`。例如当前 KITTI 07：

```bash
bash scripts/run_dynaslam_full.sh kitti \
  --dataset /home/korey/my_work/datasets/dataset/sequences/07 \
  --camera-yaml src/DynaSLAM/Examples/Stereo/KITTI04-12.yaml \
  --args-yaml "$PWD/args.yaml" \
  --output-root "$PWD/result/my_runs" \
  --masks "$PWD/result/dynaslam_kitti_run/masks" \
  --viewer
```

这会在 `result/my_runs/<时间>_dynaslam_kitti_viewer_<唯一后缀>/` 中保存日志与轨迹，同时复用原来的掩码；多次运行同一命令会生成不同结果子目录。省略 `--masks` 时，将为本次新目录创建自己的掩码缓存；省略 `--viewer` 时无窗口运行。所有单次入口都不自动计算 RMSE，需要统计表时使用第 7 节批量入口。

## 1. 文件与入口速查

| 文件 | 用途 | 是否启动 SLAM |
| --- | --- | --- |
| [setup_ubuntu2004.sh](setup_ubuntu2004.sh) | 安装缺失的系统依赖并构建本地 Pangolin | 否，但会安装/构建依赖 |
| [setup_dynaslam_full.sh](setup_dynaslam_full.sh) | 本地安装原版 Mask R-CNN 环境、权重并编译完整 DynaSLAM，见第 10 节 | 否，但会下载/构建依赖 |
| [run_dynaslam_full.sh](run_dynaslam_full.sh) | 完整 DynaSLAM 的 RGB-D/KITTI 单次运行；[直接运行命令](#dynaslam-单次运行直接使用下面的命令)，详细参数见第 11 节 | 是 |
| [dynaslam_requirements.txt](dynaslam_requirements.txt) | 独立 Python 3.7 环境中使用的 TF1/Keras 版本约束 | 依赖清单 |
| [src/ORBSLAM3/build.sh](../src/ORBSLAM3/build.sh) | 编译 ORB-SLAM3 的 RGB-D、KITTI 双目和设置回归测试，见第 12 节 | 否，编译后执行设置测试 |
| [run_orbslam2.sh](run_orbslam2.sh) | ORB-SLAM2 单次运行；`rgbd` / `kitti` 选择输入类型 | 是；`--check-only` 除外 |
| [run_orbslam3.sh](run_orbslam3.sh) | ORB-SLAM3 单次运行；`rgbd` / `kitti` 选择输入类型 | 是；`--check-only` 除外 |
| [run_batch_experiments.sh](run_batch_experiments.sh) | RGB-D / KITTI 实验矩阵、TUM / KITTI 评价、续跑及 CSV/XLSX | 是；`--check` / `--report-only` 除外 |
| [lib/slam_runner.py](lib/slam_runner.py) | ORB-SLAM2/3 共用的 RGB-D/KITTI 单次调度器 | 由入口调用，也可显式传参运行 |
| [lib/run_paths.py](lib/run_paths.py) | 三个单次入口共用的独立结果目录分配器 | 否 |
| [lib/prepare_rgbd.py](lib/prepare_rgbd.py) | DynaSLAM 单次入口的 RGB-D 索引准备；复用自动查找、配对和路径规范化逻辑 | 否 |
| [lib/batch_experiments.py](lib/batch_experiments.py) | 批量运行、轨迹校验、EVO 及导表实现；也提供单次运行的图像关联函数 | 直接运行时执行批量任务；导入时不启动任务 |
| [batch_experiments.yaml](batch_experiments.yaml) | 批量数据、算法、轮数、GT、输出配置 | 配置文件 |
| [batch_args.yaml](batch_args.yaml) | 批量实验使用的独立防御参数模板 | 配置文件，可与根 `args.yaml` 分别维护 |
| [batch_requirements.txt](batch_requirements.txt) | 批量评价与 CSV/Excel 导表的 Python 依赖清单 | 依赖清单 |
| [tests/test_batch_experiments.py](tests/test_batch_experiments.py) | 手动 GT、TUM/KITTI 输入与评价回归测试，运行方式见第 9 节 | 否，外部进程使用测试替身 |
| [tests/test_run_directories.py](tests/test_run_directories.py) | DynaSLAM 每轮新目录、关联文件自动查找与配对、显式索引覆盖和共享掩码路径回归测试 | 否，使用受控外部程序 |
| [tests/test_slam_launchers.py](tests/test_slam_launchers.py) | 单次入口路由、快照、显示限制和回退的 CLI 回归测试 | 否，使用受控外部程序 |
| [tests/test_dynaslam_masks.py](tests/test_dynaslam_masks.py) | 动态类别、灰度输入及无检测结果的掩码回归测试 | 否，替换外部检测器 |

单次入口现在按算法组织：`run_orbslam2.sh rgbd|kitti`、`run_orbslam3.sh rgbd|kitti` 和 `run_dynaslam_full.sh rgbd|kitti`。原 ORB-SLAM2 的两个分模式 Shell 入口已合并，现有命令应按上述格式更新。

### 三个单次入口共用的结果目录规则

`run_orbslam2.sh`、`run_orbslam3.sh`、`run_dynaslam_full.sh` 都用 `--output-root DIR` 指定**保存结果的根目录**，默认 `result/single_runs`。每次执行都会新建一个子目录，名称包含时间（含微秒）、算法、`rgbd`/`kitti`、启动时的 `viewer`/`headless` 模式、进程号和随机后缀。例如：

```text
result/single_runs/
├── 20261108_130000_123456_orbslam2_rgbd_headless_12345_abcd1234/
└── 20261108_130500_234567_dynaslam_kitti_viewer_12346_efgh5678/
```

所以多次传相同根目录也不会让日志、轨迹互相覆盖；同一时刻启动的运行也会分配不同目录。完整结果路径会打印在终端。DynaSLAM 的旧参数 `--output-dir` 兼容保留，但从现在起也表示根目录，不再直接作为最终运行目录。

**结果隔离与掩码复用分开控制。** DynaSLAM 默认将掩码写入本次子目录的 `masks/`；复用之前 KITTI 07 的缓存时，在原有命令中加：

```bash
bash scripts/run_dynaslam_full.sh kitti \
  --dataset /home/korey/my_work/datasets/dataset/sequences/07 \
  --camera-yaml src/DynaSLAM/Examples/Stereo/KITTI04-12.yaml \
  --output-root "$PWD/result/dynaslam_runs" \
  --masks "$PWD/result/dynaslam_kitti_run/masks"
```

结果每次写入新子目录，而掩码继续使用同一个旧缓存。RGB-D 与其他序列应选择各自对应的缓存目录。批量脚本仍按实验矩阵和续跑规则管理输出，不使用这一单次命名规则。

### DynaSLAM 单次运行：直接使用下面的命令

以下命令在项目根目录 `/home/korey/my_work/SLAM` 执行，替换数据与相机路径即可。首次安装或重新编译见[第 10 节](#10-setup_dynaslam_fullsh完整-dynaslam-编译)，完整参数、可视化和防御开关示例见[第 11 节](#11-run_dynaslam_fullsh完整-dynaslam-运行)。

```bash
# RGB-D / TUM：--dataset 指向直接包含 color/（或 rgb/）、depth/ 的单个序列。
# 自动查找关联文件；没有时根据 rgb.txt 和 depth.txt 配对。
bash scripts/run_dynaslam_full.sh rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_rgbd_camera.yaml \
  --args-yaml "$PWD/args.yaml" \
  --output-root "$PWD/result/dynaslam_rgbd_run"

# KITTI 双目：--dataset 指向直接包含 image_0/、image_1/、times.txt 的序列。
bash scripts/run_dynaslam_full.sh kitti \
  --dataset /path/to/dataset/sequences/04 \
  --camera-yaml src/DynaSLAM/Examples/Stereo/KITTI04-12.yaml \
  --args-yaml "$PWD/args.yaml" \
  --output-root "$PWD/result/dynaslam_kitti_run"
```

两条命令默认**无窗口**，需要可视化时在对应命令末尾加 `--viewer`；RGB-D 还可加 `--save-images` 保存背景修复图像。三个单次入口现在统一使用 `--output-root` 指定根目录；DynaSLAM 保留 `--output-dir` 作为同义旧参数，也按根目录处理。DynaSLAM 不支持 ORB-SLAM2/3 调度器的 `--headless`、`--max-frames` 或 `--check-only`。

脚本会启用 Mask R-CNN，并强制打开 RGB-D 的几何处理、预跟踪和背景修复；你的 SVS 防御仍由 `--args-yaml` 所选文件中的 `use_patch_defense: 0/1` 独立控制。KITTI 双目使用语义分割路径。相机标定需匹配实际数据；不要给自录数据直接套用 KITTI 标定。

这些入口从原 `tools/code/` 整理而来。`tools/code/rmse_batch_table.py` 仍保留在本地旧目录：它只评价已有的 `attack.txt` / `defense.txt`，不负责自动运行 SLAM，且通过文件顶部常量配置，没有 CLI 参数。其默认 Sim(3) 评价与本批量入口默认的 SE(3) 相机 GT 评价不能混为同一协议。

## 2. 环境与解释器

ORB-SLAM2/3 单次入口优先使用环境变量 `PYTHON_BIN`，否则尝试项目 `.venv/bin/python`；若该解释器不可执行，则使用系统 `python3`。批量入口优先使用显式的 `PYTHON_BIN`，未指定时优先选择可执行的项目 `.venv-eval/bin/python`，再按原规则尝试 `.venv/bin/python` 和系统 `python3`。迁移来的旧虚拟环境可能含失效链接。

DynaSLAM Shell 入口使用 `PYTHON_BIN` 或当前 `PATH` 中的 `python3` 分配结果目录和准备 RGB-D 关联索引；RGB-D 预处理需要 NumPy、PyYAML。这与 C++ 内嵌的 Mask R-CNN 独立 Python 3.7 环境分开，`PYTHON_BIN` 不切换模型运行环境。

| 运行方式 | Python 依赖 |
| --- | --- |
| KITTI / RGB-D 单次入口 | NumPy、PyYAML |
| 完整批量运行 | NumPy、PyYAML、openpyxl、evo，以及每个数据集手动指定的有效 GT 文件 |
| 批量 `--check` | NumPy、PyYAML、与解释器同目录的 `evo_ape`；检查所选 GT 的基本格式，但不完整检查导表依赖、图像或 GT 对应关系 |
| 批量 `--report-only` | NumPy、PyYAML、openpyxl；不调用 EVO 或 SLAM |

批量程序按 `sys.executable` 的同目录查找 `evo_ape`。项目独立的 `.venv-eval` 将评价依赖和命令装在同一个环境中，批量 Shell 入口会自动选择它；显式指定 `PYTHON_BIN` 时，也需选择装有这些依赖的环境。`setup_ubuntu2004.sh` 不安装 evo/openpyxl；GT 文件由使用者事先准备并在配置中指定。

评价依赖统一列在 [batch_requirements.txt](batch_requirements.txt)，EVO 固定为 `1.30.0`。本机已准备独立 `.venv-eval`，默认批量命令可直接使用；在其他机器上重新准备时执行：

```bash
cd /path/to/SLAM
# 如果系统尚未安装 venv 支持：
sudo apt-get install --no-install-recommends python3-venv
python3 -m venv .venv-eval
.venv-eval/bin/python -m pip install -r scripts/batch_requirements.txt
```

环境存在后，批量命令无需激活或额外指定 Python；也可以用 `PYTHON_BIN="$PWD/.venv-eval/bin/python"` 显式选择它：

```bash
bash scripts/run_batch_experiments.sh --check
bash scripts/run_batch_experiments.sh
```

第一条仅预检查，第二条才启动配置中的完整实验。

## 3. setup_ubuntu2004.sh：环境准备

先准备 `.deps/Pangolin` 源码和 Git，具体来源与固定版本见 [项目安装说明](../README.md#installation-on-ubuntu-2004)。此脚本要求 Ubuntu 20.04，必须由普通用户启动；只有安装系统包的步骤使用 `sudo`。

```bash
# 已有系统依赖：检查后构建并安装本地 Pangolin。
JOBS=4 bash scripts/setup_ubuntu2004.sh

# 缺少系统包：允许脚本调用 apt 安装缺包，然后构建 Pangolin。
JOBS=4 bash scripts/setup_ubuntu2004.sh --install-apt

# 查看帮助，不进行安装或构建。
bash scripts/setup_ubuntu2004.sh --help

# 环境准备完成后，单独编译 ORB-SLAM2。
JOBS=4 bash src/ORBSLAM2/build.sh
```

| 参数/变量 | 默认值 | 含义 |
| --- | --- | --- |
| 无 CLI 参数 | 不自动 apt 安装 | 缺包时列出所需命令并退出；依赖齐全时继续构建 Pangolin |
| `--install-apt` | 关闭 | 允许 `sudo apt-get update` 及安装缺失的声明包 |
| `--help` / `-h` | — | 显示用法后退出 |
| 环境变量 `JOBS` | `4` | 构建并行数，必须是正整数 |

系统包包括编译器/CMake、OpenCV、Eigen、GLEW/OpenGL/X11、JPEG/PNG，以及 Python NumPy/OpenCV/PyYAML。Pangolin 安装到 `.deps/pangolin-ubuntu2004`，版本记录写入 `.deps/manifests`。本脚本不编译 ORB-SLAM2，不安装 ROS/CUDA，也不下载 Pangolin 源码。

## 4. ORB-SLAM2/3：KITTI 双目单次运行

数据目录应包含 `sequences/04/image_0/000000.png`、`image_1/000000.png`、`times.txt` 和用于核对的 `calib.txt`。左右图必须同步且已校正。

```bash
export KITTI_DATASET_ROOT=/path/to/dataset

# 配置、文件和程序/动态库选择检查，不启动 SLAM。
PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh kitti \
  --sequence 04 --headless --check-only

# 完整序列。
PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh kitti \
  --sequence 04 --headless --output-root "$PWD/result/orbslam2_kitti"

# 指定序列目录与标定，限制前 40 帧。
PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh kitti \
  --dataset /path/to/dataset/sequences/04 \
  --camera-yaml "$PWD/src/ORBSLAM2/Examples/Stereo/KITTI04-12.yaml" \
  --headless --max-frames 40
```

| 专用参数/变量 | 默认值 | 含义 |
| --- | --- | --- |
| `--sequence NN` | 优先推断数字数据目录名，其次 `KITTI_SEQUENCE`，否则 `00` | 显式参数优先，序列编号 00–21；也支持 `--sequence=04` |
| `KITTI_DATASET_ROOT` | `${HOME}/datasets/dataset` | 包含 `sequences/` 的数据根目录 |
| `--dataset PATH` | 数据根下 `sequences/NN` | 直接指向含 `image_0/`、`image_1/`、`times.txt` 的 `sequences/NN`；数字目录名可用于推断标定 |
| `--camera-yaml PATH` | 按序列选择 | 00–02 为 `KITTI00-02.yaml`，03 为 `KITTI03.yaml`，04–12 为 `KITTI04-12.yaml`；13–21 必须显式指定 |
| `--left-dir NAME` / `--right-dir NAME` | `image_0` / `image_1` | 修改输入图像目录；标定须匹配实际相机 |

ORB-SLAM3 使用同样的序列、标定、限帧、输出参数：

```bash
PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam3.sh kitti \
  --dataset /path/to/dataset/sequences/04 \
  --camera-yaml /path/to/matching_kitti_camera.yaml \
  --max-frames 40 --check-only

PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam3.sh kitti \
  --dataset /path/to/dataset/sequences/04 \
  --camera-yaml /path/to/matching_kitti_camera.yaml \
  --output-root "$PWD/result/orbslam3_kitti"
```

ORB-SLAM3 的 KITTI 入口固定打开窗口，需有效 `DISPLAY` / OpenGL；不支持 `--headless` 或 `--viewer off`。脚本会在启动前明确检查，不会传入不支持的 `--no-viewer`。ORB-SLAM2 的 KITTI 则继续支持 GUI/headless 自动选择。

其他选项见第 6 节。两种算法都保存 12 列 KITTI 格式 `CameraTrajectory.txt`；ORB-SLAM2 的 headless 入口还保存 TUM 格式 `CameraTrajectoryTUM.txt` 和 `KeyFrameTrajectory.txt`。此单次入口不自动计算 RMSE。

## 5. ORB-SLAM2/3：RGB-D 单次运行

这里的 `--dataset` 指向**一个 RGB-D 序列的根目录**，也就是直接包含彩色图目录、深度图目录和关联文件的那一级。它与批量 YAML 的 `datasets[].path` 含义相同。关联列为 `RGB时间 RGB路径 Depth时间 Depth路径`，图像路径相对于数据目录；RGB 时间戳需严格递增。深度必须注册到彩色相机，`DepthMapFactor` 与存储单位匹配。

例如，自录序列可以使用以下结构：

```text
/data/TUM/sequence01/              # --dataset 与 datasets[].path 指向这里
├── color/                        # 也可以名为 rgb/，以关联文件中的路径为准
│   └── 000001.png
├── depth/
│   └── 000001.png
└── association.txt               # 也识别 associations.txt / associations_tum.txt
```

此时传 `--dataset /data/TUM/sequence01`，批量配置填 `path: /data/TUM/sequence01`。不要传外层存放多个序列的 `/data/TUM`，也不要传 `color/`、`depth/` 或关联文件本身。`association.txt` 的一行示例：

```text
1.000 color/000001.png 1.005 depth/000001.png
```

程序将读取 `/data/TUM/sequence01/color/000001.png` 和 `/data/TUM/sequence01/depth/000001.png`。彩色文件夹并不硬编码为 `rgb`；只要关联文件写的相对路径与真实文件对应，`color` 等名称都可以。

**批量入口和三个算法的 RGB-D 单次入口都会自动查找关联文件**，顺序为 `associations_tum.txt`、`associations.txt`、`association.txt`，选择有效的四列索引；没有有效关联文件时，读取同一序列目录中的两列 `rgb.txt`、`depth.txt`，按时间戳在 0.02 秒内一一配对。整理后的关联索引写入结果目录，不改写数据集。三个单次入口都可用 `--associations FILE` 指定其他名称或位置的四列文件，显式指定优先于自动查找；图像路径会转换为相对于数据集的路径。若两种索引都没有，入口会报错，不启动 SLAM。

```bash
PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_camera.yaml \
  --associations /path/to/rgbd_sequence/associations.txt \
  --headless --check-only

PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_camera.yaml \
  --headless --output-root "$PWD/result/orbslam2_rgbd"
```

| 专用参数/变量 | 默认值 | 含义 |
| --- | --- | --- |
| `--dataset PATH` / `RGBD_DATASET` | `${HOME}/datasets/rgbd` | RGB-D 序列目录；CLI 覆盖环境变量 |
| `--camera-yaml PATH` / `RGBD_CAMERA_YAML` | ORB-SLAM2：`yaml/robot.yaml`；ORB-SLAM3：`yaml/ORBSLAM3.yaml` | 相机配置；该默认文件不在 Git 分发中，需显式指定适合数据的文件 |
| `--associations PATH` | 自动选择 | 依次尝试有效的 `associations_tum.txt`、`associations.txt`、`association.txt`，否则根据 `rgb.txt` / `depth.txt` 在 0.02 秒内一一配对 |

ORB-SLAM3 RGB-D 入口：

```bash
PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam3.sh rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_orbslam3_camera.yaml \
  --headless --max-frames 40 --check-only

PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam3.sh rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_orbslam3_camera.yaml \
  --headless --output-root "$PWD/result/orbslam3_rgbd"
```

脚本自动选择 `src/ORBSLAM3/Examples/RGB-D/rgbd_tum`；无窗口运行时自动附加它支持的 `--no-viewer`，有窗口时不附加。RGB-D 的关联、限帧及参数快照规则与 ORB-SLAM2 共用。

TUM freiburg1 可选择 `src/ORBSLAM2/Examples/RGB-D/TUM1.yaml`；其他相机不能直接套用。输出为八列 TUM 格式的 `CameraTrajectory.txt` / `KeyFrameTrajectory.txt`，此入口不自动计算 RMSE。

## 6. ORB-SLAM2/3 单次入口共用参数、SVS 与输出

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `--args-yaml PATH` | 根 `args.yaml` | 读取并原样快照防御配置，不改写源文件 |
| `--viewer auto` / `--viewer off` | `auto` | 尝试窗口并对已识别图形初始化错误回退，或固定 headless |
| `--headless` | 关闭 | 禁用 Viewer；ORB-SLAM3 KITTI 当前不支持，会明确报错 |
| `--max-frames N` | `0` | 限制前 N 帧；0 为全序列，不能为负数 |
| `--check-only` | 关闭 | 不启动 SLAM；检查索引/文件、配置快照以及可执行文件/动态库选择 |
| `--output-root PATH` | `result/single_runs` | 指定根目录；每次创建包含时间、算法、输入类型、显示模式及唯一后缀的新子目录 |
| `--vocabulary PATH` | `src/<ORBSLAM2或ORBSLAM3>/Vocabulary/ORBvoc.txt` | 词典 |
| `--gui-executable PATH` | 对应 `stereo_kitti` / `rgbd_tum` | GUI 程序路径 |
| `--headless-executable PATH` | ORB-SLAM2：`*_headless`；ORB-SLAM3 RGB-D：同一个 `rgbd_tum` | ORB-SLAM3 RGB-D 自动追加 `--no-viewer`；KITTI 不支持无窗口 |
| `--help` / `-h` | — | 显示 Python 调度器的完整 CLI |

SVS 的开关是参数文件顶层 `use_patch_defense: 0/1`，不是单独的 CLI 防御选项。可按下面方法生成独立配置，再把 `--args-yaml` 加入上述单次命令：

```bash
sed 's/^use_patch_defense:.*/use_patch_defense: 0/' args.yaml > args_svs_off.yaml
sed 's/^use_patch_defense:.*/use_patch_defense: 1/' args.yaml > args_svs_on.yaml

PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh kitti \
  --dataset /path/to/dataset/sequences/04 --headless \
  --args-yaml "$PWD/args_svs_on.yaml"
```

ORB-SLAM2/3 每轮保留 `args.yaml`、`camera.yaml`、`run.json`，以及输入索引 `times.txt` 或 `associations.txt`。日志在 `01_headless/slam.log` 或 `01_viewer/slam.log`；图形回退后还有 `02_headless/slam.log`；目录名保留启动模式，`run.json` 记录最终模式和各次尝试。轨迹复制到运行目录顶层。Ctrl+C 会请求停止并保留可用输出，状态为 `interrupted`；完整性失败保留轨迹和日志并返回非零。目录、格式和评价细节见 [Outputs / Evaluation](../README.md#outputs)。

2026-11-08 合并入口后的实测：`run_orbslam2.sh rgbd`、`run_orbslam2.sh kitti`、`run_orbslam3.sh rgbd`、`run_orbslam3.sh kitti` 均完成真实数据前 12 帧，退出码 0，轨迹列数、有限值和旋转/四元数校验通过。前三者测试 headless，ORB-SLAM3 KITTI 使用 Viewer。另有 26 项 Python 回归测试通过，包括使用受控程序的 8 项单次入口测试。结果见本地 `result/single_launchers_20261108/validation.json`；未进行 RMSE 评价。

## 7. run_batch_experiments.sh：自动运行并生成 RMSE 表格

### 7.1 使用步骤与 CLI

此入口使用 `scripts/lib/batch_experiments.py` 和本目录的 `batch_experiments.yaml`，支持 RGB-D 与 KITTI 双目输入，也支持八列 TUM 和十二列 KITTI 轨迹评价。`input_mode` 选择图像输入和程序调用接口，`trajectory_format` 选择 GT/估计轨迹的读取及 EVO 格式，两者分开配置；例如 KITTI 输入既可评价其原生十二列输出，也可评价 headless 程序额外保存的 TUM 输出。防御参数由独立的 `batch_args.yaml` 或配置指定的模板提供，本次格式扩展不修改其中的防御参数。

先准备第 2 节的评价环境，然后编辑 [batch_experiments.yaml](batch_experiments.yaml)：填写真实 `datasets[].path`、`datasets[].gt`、相机标定和运行轮数；未安装/不运行的算法将次数设为 0。配置中的 `/path/to/...` 是待填写占位符。最终汇总以每个序列、算法、防御状态的 **5 次有效运行** 为标准；统计程序不更改配置次数、不补跑实验，次数不符会在终端和报表明确警告。多个数据集分别计数，启用额外算法前应提供与输入类型匹配的程序。自定义标定应由使用者提供，或选择 `src/` 中确实适用于该数据的示例。

```bash
# 检查计划中的路径、GT 基本格式、程序可执行性、动态库和 evo_ape 位置，不启动实验。
PYTHON_BIN="$PWD/.venv-eval/bin/python" bash scripts/run_batch_experiments.sh --check

# 自动运行 + EVO RMSE + CSV/Excel；再次执行同一命令即断点续跑。
PYTHON_BIN="$PWD/.venv-eval/bin/python" bash scripts/run_batch_experiments.sh

# 仅根据已有 result.json 重建 CSV/Excel，不启动 SLAM，不重新计算 RMSE。
PYTHON_BIN="$PWD/.venv-eval/bin/python" bash scripts/run_batch_experiments.sh --report-only

# 自定义配置。--config 后的 CLI 相对路径相对于终端工作目录。
PYTHON_BIN="$PWD/.venv-eval/bin/python" bash scripts/run_batch_experiments.sh \
  --config "$PWD/scripts/my_batch.yaml" --check

PYTHON_BIN="$PWD/.venv-eval/bin/python" bash scripts/run_batch_experiments.sh --help
```

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `--config PATH` | `scripts/batch_experiments.yaml` | 选择实验计划；可覆盖包装器给出的默认路径 |
| `--check` | 关闭 | 加载计划、校验 GT 文件及基本格式、检查程序依赖；不验证完整图像索引、GT 对应关系、物理标定或跟踪质量 |
| `--report-only` | 关闭 | 从配置的 `output_dir/runs/` 读取已有任务状态，重新写 CSV/XLSX；不校验算法/GT 路径，不调用 SLAM/EVO |
| `--help` / `-h` | — | 查看参数；仍需基本 Python 模块可导入 |

`--report-only` 会重写汇总表，不是只读操作。它与 `--check` 一起传入时，当前实现优先执行导表；请分开使用。此入口没有单次脚本的 `--headless`、`--max-frames`、`--check-only` 或 `--output-root` 选项；请通过 YAML 选择可执行文件和输出目录。

### 7.2 批量配置字段

所有相对路径均以配置所在目录解析；把配置复制到另一个目录时，应重新核对其中的相对路径。

| 配置项 | 当前默认/示例 | 含义 |
| --- | --- | --- |
| `output_dir` | `../result/batch_rgbd` | 输出及续跑状态目录 |
| `args_yaml` | `batch_args.yaml` | 独立防御模板；若希望使用根配置，改为 `../args.yaml` 并选新的输出目录 |
| `timeout_seconds` | `1800` | 每次 SLAM 超时秒数 |
| `evo_timeout_seconds` | `120` | 每次 EVO 超时秒数 |
| `evo_alignment` | `se3` | 保留尺度；`sim3` 会额外校正尺度，两类结果应分开报告 |
| `max_timestamp_difference` | `0.02` | 仅 TUM 评价使用的 GT/估计轨迹关联容差，单位秒；KITTI 评价不传该参数 |
| `defense_modes` | `[0, 1]` | OFF/ON 配对；可用 `[0]` 或 `[1]` |
| `algorithms.<名称>.executable` | 程序路径或 `rgbd` / `kitti` 字典 | 按数据集 `input_mode` 选择程序，接口见下一节；已有单一路径写法仍支持 |
| `algorithms.<名称>.vocabulary` | 对应 ORB 词典 | 程序要求的词典路径 |
| `algorithms.<名称>.extra_args` | 列表或 `rgbd` / `kitti` 字典 | 附加参数可公共配置，或按输入类型分别配置；仅传入程序真实支持的选项 |
| `algorithms.<名称>.env` | 可选字典 | 覆盖子进程环境；覆盖 `LD_LIBRARY_PATH` 时须自行包含所需库目录 |
| `datasets[].path` | 待填写 | 单个序列根目录：RGB-D 为直接包含彩色/深度目录和关联文件的那一级；KITTI 为 `sequences/NN` |
| `datasets[].input_mode` | `rgbd` | `rgbd` 读取 RGB/Depth 关联，`kitti` 读取标准双目序列 |
| `datasets[].trajectory_format` | RGB-D 默认 `tum`；KITTI 默认 `kitti` | 明确选择 GT 与估计轨迹的共同文件格式，允许 `tum` / `kitti`，不根据目录名猜测 |
| `datasets[].trajectory_file` | `CameraTrajectory.txt` | 程序在每次运行目录实际输出的轨迹文件名；KITTI 的 TUM 输出可设为 `CameraTrajectoryTUM.txt`，不得写目录路径 |
| `datasets[].gt` | 必填，无隐式默认文件 | 手动指定与 `trajectory_format` 匹配的相机 GT；可在数据目录之外，绝对路径或相对于本配置文件的路径均可 |
| `datasets[].scene` | 可选 | 不含路径分隔符的唯一场景名；未写时要求路径含 `Attack` / `Origin` 并推导场景名 |
| `datasets[].camera` | 字典或公共路径 | 按算法选择匹配的相机 YAML |
| `datasets[].runs` | 各算法 `3` | 每种防御模式下的重复次数；`0` 跳过该算法 |

例如，将以下内容保存为 `scripts/my_batch.yaml`，填好路径后，在同一计划中运行 RGB-D/TUM 和 KITTI 双目/KITTI 两组实验。每组 ORB-SLAM2 三轮 OFF/ON，共 12 个任务。RGB-D 标定示例仅适用于对应 TUM freiburg1 数据；自录数据须替换相机和 GT：

```yaml
output_dir: ../result/batch_mixed_my_experiment
args_yaml: ../args.yaml
timeout_seconds: 1800
evo_timeout_seconds: 120
evo_alignment: se3
max_timestamp_difference: 0.02
defense_modes: [0, 1]
algorithms:
  ORBSLAM2:
    executable:
      rgbd: ../src/ORBSLAM2/Examples/RGB-D/rgbd_tum_headless
      kitti: ../src/ORBSLAM2/Examples/Stereo/stereo_kitti_headless
    vocabulary: ../src/ORBSLAM2/Vocabulary/ORBvoc.txt
    extra_args: []
datasets:
  - path: /path/to/rgbd_dataset_freiburg1_xyz
    input_mode: rgbd
    trajectory_format: tum
    gt: /path/to/rgbd_dataset_freiburg1_xyz/groundtruth.txt
    scene: fr1_xyz_clean
    camera:
      ORBSLAM2: ../src/ORBSLAM2/Examples/RGB-D/TUM1.yaml
    runs: {ORBSLAM2: 3}
  - path: /path/to/dataset/sequences/04
    input_mode: kitti
    trajectory_format: kitti
    gt: /path/to/dataset/poses/04.txt
    scene: kitti_04_clean
    camera:
      ORBSLAM2: ../src/ORBSLAM2/Examples/Stereo/KITTI04-12.yaml
    runs: {ORBSLAM2: 3}
```

批量入口直接运行 YAML 中的程序，没有单次调度器的 GUI 自动回退。ORB-SLAM2 与 DynaSLAM 可选择各自的 headless 程序。ORB-SLAM3 目前仅 RGB-D 入口支持 `extra_args: [--no-viewer]`，其 KITTI 入口固定开启窗口。

#### DynaSLAM：完整功能与窗口选择

先执行第 10 节的完整安装/构建脚本，再核对 [批量 YAML](batch_experiments.yaml) 中 DynaSLAM 的路径、相机标定，并填写数据集 `runs.DynaSLAM`。完整语义分割配置为 `extra_args: [no_save]`、`env: {DYNA_SLAM_FULL_MODE: "1"}`。后者强制开启 RGB-D 的几何检测、预跟踪和背景修复，前者让每帧执行 Mask R-CNN 而不缓存掩码。需要缓存时使用 `[masks]`，目录相对于每次运行的 `attempt_###`；RGB-D 要同时保存修复图像可配置 `extra_args: {rgbd: [masks, inpaint], kitti: [masks]}`。

| `input_mode` | 无窗口程序 | 可视化程序 |
| --- | --- | --- |
| `rgbd` | `../src/DynaSLAM/Examples/RGB-D/rgbd_tum_headless` | `../src/DynaSLAM/Examples/RGB-D/rgbd_tum` |
| `kitti` | `../src/DynaSLAM/Examples/Stereo/stereo_kitti_headless` | `../src/DynaSLAM/Examples/Stereo/stereo_kitti` |

要可视化，只替换 `executable.rgbd` / `executable.kitti` 为右列路径，保留分割参数，使用能访问显示窗口的终端。DynaSLAM 不解析 `--no-viewer`，它的可选位置参数是掩码/输出目录。

两类程序复用同一算法源码；headless 只关闭 Viewer。RGB-D 输出八列 TUM `CameraTrajectory.txt` 与关键帧轨迹；KITTI 输出十二列 `CameraTrajectory.txt`，没有额外的 `CameraTrajectoryTUM.txt`。KITTI 双目支持原有语义分割路径，RGB-D 的几何检测和背景修复不适用于双目入口。

当前 CMake 的 Mask R-CNN 开关及 RGB-D 几何处理默认开启。直接运行原生程序时，不提供掩码参数仍会跳过网络；相机 YAML 可用 `DynaSLAM.EnableGeometry`、`DynaSLAM.EnableLightTrack`、`DynaSLAM.EnableInpaint` 显式关闭阶段，`DYNA_SLAM_FULL_MODE=1` 则强制三者开启。`args.yaml` 中的 SVS 开关独立控制防御功能。

此前 `DYNA_SLAM_WITH_MASKRCNN=OFF` 的 5 帧测试只验证了窗口入口；完整功能的安装、运行命令和验证范围见第 10–11 节。

### 7.3 输入接口、GT 与两种评价格式

| `input_mode` | 数据组织 | 程序调用接口 |
| --- | --- | --- |
| `rgbd` | 四列 `associations_tum.txt` / `associations.txt` / `association.txt`，或可配对的 `rgb.txt` / `depth.txt` | `executable vocabulary camera dataset associations [extra_args...]` |
| `kitti` | `times.txt`、`image_0/000000.png`、`image_1/000000.png` 等标准双目序列 | `executable vocabulary camera dataset [extra_args...]`，不附加关联文件 |

TUM/RGB-D 输入设置 `input_mode: rgbd`；`trajectory_format: tum` 只规定 GT 与估计轨迹的位姿格式，不负责选择图像关联文件。例如：

```yaml
datasets:
  - path: /data/TUM/sequence01  # 直接包含 color/、depth/、association.txt
    input_mode: rgbd
    trajectory_format: tum
    gt: /data/groundtruth/sequence01.txt  # 单独指定的八列相机轨迹，不是图像关联文件
    camera:
      ORBSLAM2: /path/to/matching_camera.yaml
    runs: {ORBSLAM2: 1}
```

批量 YAML 不必额外填写关联文件字段：程序会在 `path` 指向的序列目录中按第 5 节规则自动查找。

RGB-D 关联文件中的图像路径应相对于数据目录；与单次入口不同，此批量实现没有额外的绝对路径规范化步骤。KITTI 要求同步且已校正的左右 PNG 图、六位连续编号，以及 `times.txt` 中严格递增的有限时间戳，每行一个数值；批量运行目前使用全序列，不提供限帧选项。相机 YAML 由配置显式选择，不会自动解析 `calib.txt` 或按目录名选标定。

评价只读取 `datasets[].gt` 明确指定的文件，不要求其名为 `CamGT.txt`，也不自动搜索、转换或写回 GT。`groundtruth.txt`、其他文件名以及数据目录之外的 GT 都可以直接指定；相对路径以批量 YAML 所在目录解析。每个启用的数据集必须填写自己的 `gt`，OFF/ON 和不同算法共享该数据集指定的 GT。

GT 和估计轨迹必须使用声明的同一种格式，规则对应 [evo 的文件格式说明](https://github.com/MichaelGrupp/evo/wiki/Formats)：

| `trajectory_format` | 文件内容 | 评价方式 |
| --- | --- | --- |
| `tum` | 八列 `timestamp tx ty tz qx qy qz qw`，时间单位秒 | `evo_ape tum GT estimate -a -r trans_part --t_max_diff ... --save_results ...` |
| `kitti` | 十二列，相机 SE(3) 位姿矩阵前三行按行展开：`r00 r01 r02 tx r10 r11 r12 ty r20 r21 r22 tz`；没有时间戳 | `evo_ape kitti GT estimate -a -r trans_part --save_results ...` |

`--check` 和完整运行都会验证 GT 存在、至少三行、列数符合声明格式且数值有限；KITTI 还检查旋转矩阵有效性。KITTI 输入配 KITTI GT 时，预检还要求 GT 行数与 `times.txt` 一致。缺失、格式错误或该帧数不符会在启动 SLAM 前报错。GT 必须事先准备好，并与输入的相机坐标系、时间基准和米制单位对应；基本检查不能证明物理对应关系。GT/估计格式不会被自动转换，`--report-only` 不要求 GT 当前可用。

运行时先检查失跟踪日志、完整帧数和有限值，再按格式检查 TUM 的输入时间戳/四元数，或 KITTI 的旋转矩阵。KITTI 评价必须保证 GT、输入图像与输出位姿逐行对应；仅有相同行数不能证明跟踪成功。定位丢失不生成伪 RMSE，崩溃和评分失败单独记录异常。程序从 EVO 结果 ZIP 的 `stats.json` 读取平移 APE 的 RMSE、mean、median、std、min、max、sse 七项统计，不自动计算 RPE。

如果选择 KITTI 输入的 TUM 输出，数据集条目应使用以下配置，并选用确实输出该文件的 headless 程序。手动 GT 也必须是使用同一真实时间基准的 TUM 文件，不能把原生十二列 GT 直接交给 TUM 读取器：

```yaml
input_mode: kitti
trajectory_format: tum
trajectory_file: CameraTrajectoryTUM.txt
gt: /path/to/kitti_04_gt_tum.txt
```

### 7.4 输出、续跑与参数冻结

```text
result/batch_rgbd/
├── batch.log
├── batch.lock
├── args_template.yaml
├── runs/<scene>/<algorithm>/001/defense_0/
│   ├── args.yaml
│   ├── associations.txt              # KITTI 输入时改为 times.txt 快照
│   ├── result.json
│   ├── attempt_001/
│   │   ├── slam.log
│   │   ├── CameraTrajectory.txt
│   │   └── KeyFrameTrajectory.txt
│   ├── evo_001.log
│   └── evo_result.zip
└── tables/
    ├── <scene>.csv
    ├── <scene>_details.csv
    ├── <scene>_summary.csv
    ├── <scene>_metrics.csv
    ├── <scene>_rmse_summary.csv
    └── rmse_all.xlsx
```

主 CSV 和 Excel 按同场景、算法、轮次编号并排显示 `off_rmse_m`、`on_rmse_m`、状态、差值、变化比例及日志。`delta_rmse_m = ON − OFF`，负值表示对应编号的误差下降；定位丢失、异常或缺少对应结果时不伪造改善数值。调度先按防御模式、再按轮次独立运行，没有同步随机条件或线程执行路径的机制。因此同编号差值仅为描述性参考，`comparison_note` 明确标注“非严格配对统计比较”。最终正式评价使用下述各组中位数规则。明细 CSV 保留全部成功和失败的原始任务记录及 `input_mode` / `trajectory_format`；`result.json` 另记录实际轨迹文件名。

`<scene>_summary.csv` 按原有“数据集/序列、算法、实验条件”分组，防御 OFF/ON 分别统计，每项 EVO 指标一行。包含 **RMSE、平均误差、中位误差、误差标准差、最小误差、最大误差、误差平方和**；跨轮汇总统一使用中位数，另保留 min、max、总体标准差（`ddof=0`）作为波动参考。误差平方和（sse）的单位为 `m²`，其余指标为米。

最终精度指标是 **5 次独立运行 ATE RMSE 的中位数**。每次值均取 EVO `stats.json` 的 `rmse` 字段；将五个值按数值排序后取第三个值。`metric=median` 行仍表示 EVO 单次轨迹逐帧误差的中位数，是另一项指标；`metric=mean` 行仍表示 EVO 单次轨迹的平均误差。它们都不能替代 RMSE 行。轨迹评价沿用已有 SE(3) `evo_ape -a` 设置；本次仅导出已有结果，不重新评价轨迹或运行 SLAM。

`rmse_all.xlsx` 的首张工作表 **重复运行汇总** 集中展示这些统计，第二张 **EVO逐轮指标** 和 `<scene>_metrics.csv` 展示七项指标每一轮的 OFF/ON 数值、变化量和百分比。原逐轮 RMSE 比较仍在 `<scene>.csv` 及各场景工作表，RMSE 专用中位数汇总在 `<scene>_rmse_summary.csv`，对应 `off_rmse_median_m`、`on_rmse_median_m`、`delta_rmse_m` 和 `change_percent`。

汇总行先显示指标名、`comparison` 升降结论和 `change_summary` 中文说明，再显示各模式的 Median 和比较结果。RMSE 行统一计算：

```text
RMSE_OFF = median(OFF 的五次有效 EVO rmse)
RMSE_ON  = median(ON 的五次有效 EVO rmse)
ΔRMSE    = RMSE_ON − RMSE_OFF
ΔRMSE(%) = ΔRMSE / RMSE_OFF × 100%
```

变化率取这两个模式中位数之差相对于 OFF 中位数的比例。正值表示开启 SVS 后误差增加，负值表示降低；OFF 中位数为零时，百分比留空并说明原因。原 Mean 汇总字段已改为 Median；最终差值为 `delta` / `delta_rmse_m`，最终变化率为 `change_percent`。逐轮差值或逐轮百分比不参与最终中位数比较。其他六项 EVO 指标保留各模式中位数、差值和范围供诊断，不参与下面的 RMSE 基线评价，其评价字段留空。

对同一序列、算法及一致实验配置，只用 OFF 的 N 次有效 EVO `rmse` 计算自身波动参考：

```text
off_fluctuation     = max(OFF RMSE) − min(OFF RMSE)           # m
off_fluctuation_pct = off_fluctuation / median(OFF RMSE) × 100%  # OFF Median > 0 时
```

N 从现有计划 `datasets[].runs.<算法>` 读取，不改变运行计划；缺少计划信息时默认 5。统计函数也支持传入其他 N，至少需要两次有效 OFF 运行才能建立波动参考。不同序列、算法及攻击等实验条件不混合，ON 结果不参与 OFF 极差。有效极端值完整保留并参与 min/max/Median 计算，不做隐藏的异常值剔除。

先检查数据完整性与记录来源：OFF/ON 有效次数不等于 N、来源记录超出计划、重复轮号、实验指纹/GT/格式冲突、缺少有效比较值，均为 **`INSUFFICIENT_DATA`（灰色）**，只展示诊断数值，不自动给出绿色通过。次数和来源问题写入 `warning` / `record_warning`，Excel 黄色提示。重复编号不视为额外的独立运行，全部原始记录仍保留在明细 CSV。配置冲突时最终差值留空。

对完整、可比的实验组，以未四舍五入的两个 RMSE 中位数差值 `delta` 判断：

| 条件 | `evaluation_status` | `evaluation_message` | 颜色 |
| --- | --- | --- | --- |
| `delta < 0` | `IMPROVED_OR_EQUAL` | RMSE下降 | 绿色 |
| `delta == 0` | `IMPROVED_OR_EQUAL` | RMSE持平 | 绿色 |
| `0 < delta <= off_fluctuation` | `WITHIN_BASELINE_FLUCTUATION` | 在OFF自身波动幅度内 | 绿色 |
| `delta > off_fluctuation` | `EXCEEDS_BASELINE_FLUCTUATION` | 超过OFF自身波动幅度 | 红色 |

等于极差的增加量仍在参考范围内。极差为零时，任何正增加都超过参考值。这里比较的是 **增加量与 OFF 极差**，不要求 ON 的 RMSE 落在 `[OFF Min, OFF Max]` 区间内。逐轮描述性差值复用同一 OFF 参考和同一分类函数，但不能替代最终的中位数评价。

这是一套基于基线运行波动的**工程参考机制**，不是显著性检验。绿色不证明算法没有性能损失；红色只提示超过参考值、建议进一步检查，不能直接证明 SVS 造成精度退化或定位失败。

Excel 的评价状态、中文评价、主差值与主变化率按此分类统一着色，完整数据的正增加也可能为绿色。基准值、波动参考及其他 EVO 指标保持中性，避免与新规则冲突；不对整行上色。变化率显示正负号和 `%`，原始浮点数仍完整保存。CSV 不支持颜色，保留机器状态、中文文字、颜色名称和解释。终端及 `batch.log` 复用 `evaluate_rmse_change()`，同时输出 OFF/ON Median、OFF Fluctuation、Median Delta、变化率、状态和 `[GREEN]` / `[RED]` / `[GRAY]`。

每完成一个任务都会更新报表；`--report-only` 也能补生成，无须重新运行 SLAM/EVO。新任务在 `result.json` 的 `evo_stats` 中保存七项指标；旧状态只有 RMSE 时，会读取同目录已有 `evo_result.zip` 补齐导表数据，不改写任务状态。缺少 ZIP 或某项指标无效时，该指标的无效样本留空，不以 RMSE 代替，也不按零计入。

| 汇总字段 | 含义 |
| --- | --- |
| `metric` / `metric_name` / `unit` | EVO 指标标识、中文名称及数值单位 |
| `comparison` | 原始数值方向，如 `RMSE上升` / `RMSE下降` / `RMSE不变`；正式波动评价看 `evaluation_status` |
| `change_summary` | 中文说明各模式 Median、两者差值、变化率及 OFF/ON 实际有效次数 |
| `round_count` | 已有任务记录中出现的轮数；运行尚未结束时可能少于配置次数 |
| `expected_runs` | 从既有计划读取的各模式期望有效运行数 N，缺少计划信息时为 5；不修改运行计划 |
| `off_success_count` / `on_success_count` | 对应模式下成功且该项指标为有效非负数的次数 |
| `off_median` / `off_min` / `off_max` / `off_std` | OFF 成功运行中该项指标的中位数、最小值、最大值、总体标准差 |
| `on_median` / `on_min` / `on_max` / `on_std` | ON 成功运行中该项指标的中位数、最小值、最大值、总体标准差 |
| `delta` / `change_percent` | ON Median − OFF Median，以及该差值相对于 OFF Median 的百分比 |
| `off_fluctuation` / `off_fluctuation_pct` | 同组 OFF RMSE 极差及其相对 OFF Median 的比例；OFF Median 为零时百分比留空 |
| `evaluation_status` | 上表中的机器可读分类状态，仅对 RMSE 评价 |
| `evaluation_message` / `evaluation_color` / `evaluation_reason` | 中文评价、`green` / `red` / `gray` 颜色名称及解释 |
| `paired_success_count` | 同编号 OFF/ON 均成功且该指标有效的行数，仅用于逐轮描述性参考，不表示严格统计配对 |
| `delta_min` / `delta_max` | 同编号有效结果中逐轮 `ON − OFF` 的最小、最大变化量，单位见 `unit` |
| `change_percent_count` | 能计算逐轮变化百分比的编号数，仅用于描述性参考 |
| `change_percent_min` / `change_percent_max` | 同编号有效结果中逐轮 `(ON − OFF) / OFF × 100` 的最小、最大值 |
| `decreased_rounds` / `increased_rounds` / `unchanged_rounds` | 数值下降、上升、不变的具体编号，不代替波动评价；多个编号用逗号分隔 |
| `off_baseline_min` / `off_baseline_max` / `off_baseline_median` | 逐轮 RMSE 表中记录所用同组 OFF 基线的最小值、最大值、中位数 |
| `comparison_note` | 明确标注逐轮编号差值的描述性用途及非严格配对限制 |
| `warning` / `record_warning` | 运行次数、记录来源及配置冲突提示，Excel 黄色提示；有来源异常不得正式评价 |

例如五轮 OFF RMSE 为 `10、2、1000、4、6 m`，ON 为 `20、5、3000、7、9 m`，则 OFF Median 为 `6 m`、ON Median 为 `9 m`，最终变化为 `+3 m`，变化率为 `+50%`。所有有效值（包括较大或较小的值）均参与排序，原始逐轮数据完整保留在 `result.json`、`<scene>.csv` 和 `<scene>_details.csv`。

定位丢失、异常、未完成、NaN/Inf、负数或无效指标不参与统计，不按零处理。OFF 与 ON 各自使用本模式所有有效运行，不因另一模式失败而丢弃本模式的有效值。某模式没有有效值时，该模式统计及最终比较留空；只有一个样本时中位数、最小值、最大值相同。

每个模式不足 N 次或超过 N 次时，仍使用全部有效数据计算参考中位数及极差，`warning` 及终端明确报告实际次数，并标为 `INSUFFICIENT_DATA`，不伪装为完整实验。报表更新不会补跑或修改实验计划。仅启用 `[0]` / `[1]` 时保留已有模式的统计，缺少另一模式时最终比较留空并报告次数。

第一次运行将防御模板冻结为输出目录中的 `args_template.yaml`。每个任务只在自己的参数副本中写入 `use_patch_defense: 0/1`，通过 `ORB_SLAM_ARGS` 传给程序，不改写根 `args.yaml` 或原 `batch_args.yaml`。已有输出的冻结模板不会自动跟随源参数更新；要使用新的参数，必须使用新的 `output_dir`。

相同命令会跳过已成功或已判定定位丢失的任务，重试异常/中断任务；若 SLAM 已完成而仅评分失败，会尝试复用已保存的完整轨迹。任务指纹包含输入类型、轨迹格式、轨迹文件名，以及手动 GT 的实际路径和内容摘要，`result.json` 记录 GT 路径，成功评价后还保存其内容摘要。配置、程序、输入关联、相机或 GT 的相关变化可能触发指纹检查并要求新输出目录。新增输入类型/格式字段后的状态指纹与旧版本不同，重新运行应使用新的 `output_dir`；旧结果仍可用 `--report-only` 导表。Ctrl+C 保存进度并停止子进程；同一输出目录加锁，防止重复调度。最终退出 0 表示没有“运行异常/评估异常”，并不表示每个任务都定位成功，因为“定位丢失”属于已记录的终态。

## 8. lib/ 内 Python 实现的直接用法

通常使用上面的 Shell 包装器，它们会填好项目路径。需要直接调用时：

```bash
# 单次调度器：路径参数有按算法和输入类型选择的默认值，也可显式覆盖。
/usr/bin/python3 scripts/lib/slam_runner.py \
  --input-mode rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_camera.yaml \
  --args-yaml "$PWD/args.yaml" \
  --vocabulary "$PWD/src/ORBSLAM2/Vocabulary/ORBvoc.txt" \
  --gui-executable "$PWD/src/ORBSLAM2/Examples/RGB-D/rgbd_tum" \
  --headless-executable "$PWD/src/ORBSLAM2/Examples/RGB-D/rgbd_tum_headless" \
  --output-root "$PWD/result/orbslam2_rgbd" --headless --check-only

# 批量实现，参数与 run_batch_experiments.sh 相同。
.venv-eval/bin/python scripts/lib/batch_experiments.py \
  --config "$PWD/scripts/my_batch.yaml" --check
```

`slam_runner.py` 使用 `--algorithm {ORBSLAM2,ORBSLAM3}`（默认 `ORBSLAM2`）、`--input-mode {rgbd,kitti}`（默认 `rgbd`）选择默认路径和调用接口；选择 `kitti` 时可使用 `--sequence`、`--left-dir`、`--right-dir`，不接受 `--associations`。其余选项见第 6 节。这些 Python 文件均依赖保留在当前目录层级下的项目根路径推导，不应单独复制出去运行。

## 9. 手动 GT 与两种格式的回归测试

以下测试使用临时文件和外部进程替身，不启动真实 SLAM、EVO 或 GT 处理程序，也不改写真实数据。需要 Python 3、NumPy 和 PyYAML，不需要安装 evo/openpyxl：

```bash
python3 -B -m unittest discover -s scripts/tests -p 'test_*.py' -v
```

覆盖单次入口的两算法/两输入路由、带空格路径、参数快照、KITTI 标定选择、显示限制、GUI 回退，以及手动 GT、RGB-D/TUM、KITTI 双目/KITTI、KITTI 输入/TUM 输出、声明格式与文件内容不符、缺失图像、KITTI 帧数/旋转校验、指定 GT 的实际传递、数据目录不被改写，以及 GT 或输出文件改变后的续跑隔离。单测通过不代表真实轨迹精度或完整批量实验已经验证。

DynaSLAM 入口另覆盖独立结果目录、共享掩码缓存、三种关联文件名自动查找、无关联文件时的时间戳配对、显式索引覆盖与绝对图像路径规范化，以及缺少索引时在启动 SLAM 前报错。

## 10. setup_dynaslam_full.sh：完整 DynaSLAM 编译

在 Ubuntu 20.04 的现有 OpenCV 4、Eigen、GLEW/OpenGL 与 `.deps/Pangolin` 源码环境中执行。额外的 CPython/Boost 开发依赖可按需安装：

```bash
sudo apt-get install libssl-dev zlib1g-dev libbz2-dev liblzma-dev libffi-dev libboost-thread-dev
bash scripts/setup_dynaslam_full.sh
```

脚本会在 `.deps/dynaslam-python37` 编译 Python 3.7.17，并安装 [版本约束](dynaslam_requirements.txt) 中的 TensorFlow 1.15.5、Keras 2.2.4 等依赖；下载并校验 Matterport 的原始 [COCO 权重](https://github.com/matterport/Mask_RCNN/releases/tag/v2.0)，放到 `src/DynaSLAM/src/python/mask_rcnn_coco.h5`；解压 ORB 词典；构建 Pangolin（本地前缀不存在时）、DBoW2、g2o 与 DynaSLAM 全部 GUI/headless 目标，最后运行 CTest。不会修改系统 Python 或项目的 `args.yaml`、`batch_args.yaml`。依赖、模型及构建产物不纳入 Git。

```bash
# 只核对已有 Python 运行库、模型校验和、词典；不安装，不做神经网络推理。
bash scripts/setup_dynaslam_full.sh --check-only
# 控制并行构建数量；首次编译与下载可能需要数分钟。
JOBS=4 bash scripts/setup_dynaslam_full.sh
```

环境参数：`JOBS` 默认 4；`DYNA_PYTHON_PREFIX` 覆盖独立 Python 前缀；`Pangolin_DIR` 覆盖已有的 Pangolin CMake 配置目录；`OpenCV_DIR` 默认 `/usr/lib/x86_64-linux-gnu/cmake/opencv4`。这些是安装/编译参数；环境及构建缓存包含本地绝对路径，移动项目后需重新生成独立 Python 环境及 CMake 构建目录。

网络保留仓库原有 Matterport Mask R-CNN 结构与 DynaSLAM 动态类别选择，使用 CPU TensorFlow 环境。GPU/CUDA 推理未验证。RGB-D 几何与修复仍沿用原实现的 **640×480 彩色 RGB-D** 假设；KITTI 双目走语义分割路径，不使用该 RGB-D 几何模块。

## 11. run_dynaslam_full.sh：完整 DynaSLAM 运行

### 11.1 RGB-D / KITTI 默认无窗口运行

```bash
bash scripts/run_dynaslam_full.sh rgbd \
  --camera-yaml /path/to/camera.yaml \
  --dataset /path/to/rgbd_sequence \
  --output-root result/dynaslam_rgbd_full --save-images

bash scripts/run_dynaslam_full.sh kitti \
  --camera-yaml src/DynaSLAM/Examples/Stereo/KITTI04-12.yaml \
  --dataset /path/to/dataset/sequences/04 \
  --output-root result/dynaslam_kitti_full
```

输入类型必须是 `rgbd` 或 `kitti`，并提供存在的相机 YAML 和数据目录。RGB-D 会按第 5 节规则自动查找四列关联文件，找不到时读取 `rgb.txt`、`depth.txt` 配对；无需填写 `--associations`。若文件使用其他名称或放在别处，追加 `--associations /path/to/custom.txt` 显式覆盖。处理后的索引写入本次结果的 `associations.txt`，再传给 DynaSLAM 原生程序；原始数据和索引不被改写。脚本使用 DynaSLAM 词典，读取根 `args.yaml`，默认 headless，始终提供掩码位置参数以启用网络，并设置 `DYNA_SLAM_FULL_MODE=1`。

### 11.2 打开可视化窗口

需要有效的显示环境。RGB-D 的 `--save-images` 用于保存修复图像，窗口由 `--viewer` 独立控制：

```bash
# RGB-D：显示窗口，并保存 RGB、深度及掩码输出。
bash scripts/run_dynaslam_full.sh rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_rgbd_camera.yaml \
  --viewer --save-images \
  --output-root "$PWD/result/dynaslam_rgbd_viewer"

# KITTI：显示窗口；不使用 RGB-D 专用的 --save-images。
bash scripts/run_dynaslam_full.sh kitti \
  --dataset /path/to/dataset/sequences/04 \
  --camera-yaml src/DynaSLAM/Examples/Stereo/KITTI04-12.yaml \
  --viewer \
  --output-root "$PWD/result/dynaslam_kitti_viewer"
```

### 11.3 关闭 / 开启你的 SVS 防御

`--viewer` 和 Mask R-CNN 不控制 SVS。SVS 总开关是 `--args-yaml` 指定文件中的 `use_patch_defense`，子模块再按各自配置执行。可以生成两份独立参数文件，不修改根 `args.yaml`：

```bash
sed 's/^use_patch_defense:.*/use_patch_defense: 0/' args.yaml > args_svs_off.yaml
sed 's/^use_patch_defense:.*/use_patch_defense: 1/' args.yaml > args_svs_on.yaml

# RGB-D + 完整 DynaSLAM + SVS 开启。
bash scripts/run_dynaslam_full.sh rgbd \
  --dataset /path/to/rgbd_sequence \
  --camera-yaml /path/to/matching_rgbd_camera.yaml \
  --args-yaml "$PWD/args_svs_on.yaml" \
  --output-root "$PWD/result/dynaslam_rgbd_svs_on"

# KITTI + DynaSLAM 语义分割 + SVS 关闭。
bash scripts/run_dynaslam_full.sh kitti \
  --dataset /path/to/dataset/sequences/04 \
  --camera-yaml src/DynaSLAM/Examples/Stereo/KITTI04-12.yaml \
  --args-yaml "$PWD/args_svs_off.yaml" \
  --output-root "$PWD/result/dynaslam_kitti_svs_off"
```

两种输入都可以选择任一参数文件；将 `--args-yaml` 替换为另一份配置，重新调用入口即可。相同 `--output-root` 下也会自动建立新子目录，不覆盖上次结果；需要复用掩码时显式指定相同的 `--masks`。

### 11.4 参数、输出和验证记录

| 参数 | 默认值 / 用途 |
| --- | --- |
| `--camera-yaml FILE` | 必填；与数据对应的 OpenCV 相机配置 |
| `--dataset DIR` | 必填；RGB-D 单个序列根目录（见第 5 节图示），KITTI 为含左右图和 `times.txt` 的序列目录 |
| `--associations FILE` | RGB-D 可选；显式指定四列图像关联文件，覆盖自动查找和配对 |
| `--output-root DIR` | 默认 `result/single_runs`；每次生成独立的时间/算法/输入/显示模式子目录 |
| `--output-dir DIR` | `--output-root` 的兼容别名，现在同样表示根目录 |
| `--masks DIR` | 可选；默认保存动态掩码到 `<本次运行子目录>/masks`；指定目录可复用旧缓存；`no_save` 关闭缓存读写、每帧推理 |
| `--save-images` | RGB-D 额外保存 `inpaint/rgb`、`inpaint/depth`、`inpaint/mask`；不加该参数也执行修复阶段并默认保存语义掩码缓存 |
| `--viewer` | 选择有窗口程序；要求有效的显示环境 |
| `--vocabulary FILE` | 默认 `src/DynaSLAM/Vocabulary/ORBvoc.txt` |
| `--args-yaml FILE` | 默认根 `args.yaml`；按文件内容启用/关闭 SVS 防御 |

输出包含 `slam.log`、可用 `bash <输出目录>/command.sh` 重放的命令及环境、`CameraTrajectory.txt`；RGB-D 另有 `KeyFrameTrajectory.txt` 和准备好的 `associations.txt`。相同根目录下的每次入口调用都新建结果子目录，旧结果不覆盖；默认掩码在本次结果的 `masks/` 中。指定 `--masks` 可复用同一序列、相同图像和模型的缓存，已有缓存直接读取、缺失的自动推理补存。脚本不计算 RMSE，需要统计表时使用第 7 节批量入口与手动指定的 GT。

推理参数可通过环境变量调整：`DYNA_SLAM_TF_THREADS` 默认 4；`DYNA_SLAM_MASK_WEIGHTS` 覆盖模型文件；`DYNA_SLAM_MASK_SETTINGS` 覆盖 OpenCV 格式的网络设置。默认模块/权重路径基于源码目录解析，支持从结果目录启动。日志应显示 `Mask R-CNN initialized and inference verified.`、逐帧 `Mask R-CNN inference`；RGB-D 显示 `geometry: ON, pretrack: ON, inpaint: ON`，积累足够参考关键帧后显示 `Geometry correction`。

回归验证命令：

```bash
python3 -m unittest discover -s scripts/tests -v
(cd src/DynaSLAM/build_full_ubuntu2004 && ctest --output-on-failure)
```

Python 单测检查掩码合并、原版动态类别、灰度和无检测结果；CTest 检查 OpenCV/NumPy 数据所有权、非连续图像、缓存和 Python 错误传递，使用受控检测器。真实网络与序列运行的证据另见本地 `result/dynaslam_full_20261108/`，不把这些单测当作精度评价。

2026-11-08 实测（当前 Ubuntu 20.04、CPU 推理）：

| 场景 | 验证结果 |
| --- | --- |
| RGB-D headless，完整功能，36 帧 | 退出码 0；36 个有效 TUM 位姿、36 张真实推理掩码、108 张 RGB/深度/掩码输出 |
| RGB-D 几何处理 | 5 个参考关键帧后执行 24 次几何校正；该短段没有额外几何动态点，不据此声称检测精度 |
| KITTI headless，12 帧双目 | 退出码 0；12 个有效 KITTI 位姿、左右图共 24 张真实推理掩码 |
| RGB-D / KITTI GUI，各 6 帧 | 两者均退出码 0，并在 X11 中观察到 `DynaSLAM: Map Viewer` 窗口 |
| 原生默认完整配置、不保存修复图像，36 帧 | 取消 `DYNA_SLAM_FULL_MODE` 仍显示三阶段 ON，使用真实掩码缓存，退出码 0、36 个有效位姿 |
| 完整 RGB-D + SVS 开启，36 帧 | 使用独立 `use_patch_defense: 1` 参数副本及真实掩码缓存，退出码 0、36 个有效位姿 |
| KITTI `no_save`，2 帧 | 左右图实时推理、退出码 0，无掩码缓存目录 |
| 自动化回归 | 18 项 Python 测试和 2 项 CTest 通过 |

位姿已检查有限数值、列数、四元数或旋转矩阵；推理掩码为 0/1 且包含非零动态像素。GUI 测试复用同输入的已生成掩码，网络初始化仍完成真实预热推理。原始数据、根 `args.yaml` 与 `batch_args.yaml` 未改写。日志与机器可读结果在 `result/dynaslam_full_20261108/validation.json`。这些验证证明当前配置可以运行，不代表全序列定位精度、实时速度或 GPU 兼容性；完整 CPU 推理较慢，批量运行时应按序列长度调整 `timeout_seconds`。

## 12. ORB-SLAM3：重新编译与 KITTI 双目运行

在项目根目录执行，需已有 OpenCV 4.2+、Eigen、Pangolin、Boost serialization 和 OpenSSL 开发依赖：

```bash
BUILD_JOBS=2 bash src/ORBSLAM3/build.sh
```

构建脚本默认使用新的 `build_ubuntu2004` 目录，保留搬迁前的 `build` / `build_orbs` 缓存；构建 DBoW2、由主工程管理的 g2o，以及 `rgbd_tum`、`stereo_kitti`、`test_kitti_settings`。Sophus 作为头文件使用。默认优先选择本地 `.deps/pangolin-dynaslam-ubuntu2004`，其次 `.deps/pangolin-ubuntu2004`，也可通过环境变量指定已安装的配置目录。CMake 会重新生成当前目录的库搜索路径。

| 环境变量 / 参数 | 默认值 / 用途 |
| --- | --- |
| `BUILD_JOBS` | 2；正整数，控制并行编译数量 |
| `BUILD_DIR_NAME` | `build_ubuntu2004`；DBoW2 和主工程各自的构建目录名 |
| `Pangolin_DIR` | 可显式指定 `PangolinConfig.cmake` 所在目录 |
| `OpenCV_DIR` | 可显式指定 OpenCV CMake 配置目录；不填时按项目要求自动查找 |
| 脚本位置参数 | 可指定 CMake 目标，例如 `bash src/ORBSLAM3/build.sh stereo_kitti test_kitti_settings` |
| `--help` | 查看用法，不编译 |

KITTI 双目原生入口只接受词典、相机 YAML、数据目录三个位置参数；它固定启动 Viewer，需可访问的 X11/OpenGL 显示环境。不要追加 `--no-viewer`。数据目录包含 `image_0`、`image_1` 和 `times.txt`，图像需已校正。相机 YAML 必须匹配实际 `calib.txt`、图像尺寸和基线；仓库的 `KITTI04-12.yaml` 是模板，使用前核对。

```bash
# 在项目根目录开始执行；轨迹与日志写入独立输出目录。
SLAM_PROJECT="$PWD"
SLAM_OUTPUT="$SLAM_PROJECT/result/orbslam3_kitti_04"
mkdir -p "$SLAM_OUTPUT"
cd "$SLAM_OUTPUT"
ORB_SLAM_ARGS="$SLAM_PROJECT/args.yaml" \
  "$SLAM_PROJECT/src/ORBSLAM3/Examples/Stereo/stereo_kitti" \
  "$SLAM_PROJECT/src/ORBSLAM3/Vocabulary/ORBvoc.txt" \
  /path/to/matching_kitti_camera.yaml \
  /path/to/dataset/sequences/04 > slam.log 2>&1
```

输出 `CameraTrajectory.txt` 为十二列 KITTI 相机位姿；原生入口不提供 GT 或 RMSE 参数。需要自动统计表时，在第 7 节批量配置中选择 ORB-SLAM3 的 `kitti` 程序、`extra_args.kitti: []`，手动填写 KITTI 格式的 GT 和运行次数。RGB-D 入口仍支持尾部 `--no-viewer`，输出八列 TUM 轨迹。

已校正双目设置不创建独立右相机对象；参数打印现在跳过该对象，避免原先启动时的段错误。三个 KITTI 预设的设置回归测试可单独运行：

```bash
# 从项目根目录执行。
(cd src/ORBSLAM3/build_ubuntu2004 && ctest --output-on-failure)
```

2026-11-08 当前目录重新编译验证：

| 验证 | 结果 |
| --- | --- |
| KITTI 04 全部 271 帧，SVS OFF | 退出码 0；271 个有效 KITTI 位姿；观察到地图窗口并正常退出 |
| KITTI 04 全部 271 帧，SVS ON | 独立参数副本开启 SVS；退出码 0；271 个有效 KITTI 位姿；地图窗口正常显示、退出 |
| RGB-D，36 帧，无窗口 | 退出码 0；36 个有效 TUM 位姿 |
| 设置回归测试 | KITTI00-02、KITTI03、KITTI04-12 三项均通过；00-02 模板的 `Viewer.ViewpointY` 浮点格式已修正 |
| 动态库路径 | 两个入口均无需手动设置 `LD_LIBRARY_PATH`，动态链接检查通过 |

KITTI 测试使用本地序列 `04` 的 `calib.txt` 和实际图像尺寸生成独立相机配置；SVS OFF/ON 使用参数副本，原始数据、根 `args.yaml` 与 `batch_args.yaml` 保留。已校验轨迹行数、有限值、旋转矩阵正交性/行列式或四元数范数，未进行 RMSE 精度评价。命令、日志、旧产物备份及完整验证结果位于本地 `result/orbslam3_stereo_20261108/`，汇总为 `validation.json`。
