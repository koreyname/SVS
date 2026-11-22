# scripts 使用说明

最常用的完整命令和默认值见下面的[第 0 节](#0-直接运行命令与默认参数)。三个单次运行入口统一使用根目录参数 `--output-root`；批量入口使用 YAML 的 `output_dir`。

本目录提供环境准备、KITTI 单次运行、RGB-D 单次运行，以及 **单目 / 双目 / RGB-D 自动运行 → TUM / KITTI EVO RMSE 评价 → CSV/Excel 汇总**。以下命令从项目根目录执行，`/path/to/...` 需要替换为真实路径；相对 CLI 路径通常相对于当前终端目录，批量 YAML 内的相对路径则相对于该 YAML 文件。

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

| 参数 / 行为              | ORB-SLAM2                                                                | ORB-SLAM3                                             | DynaSLAM                                                                      |
| ------------------------ | ------------------------------------------------------------------------ | ----------------------------------------------------- | ----------------------------------------------------------------------------- |
| 输入类型                 | 首个参数 `rgbd` 或 `kitti`                                           | 同左                                                  | 同左                                                                          |
| `--output-root`        | 项目 `result/single_runs`                                              | 同左                                                  | 同左                                                                          |
| `--args-yaml`          | 项目根 `args.yaml`                                                     | 同左                                                  | 同左                                                                          |
| SVS 总开关               | 读取所选参数文件中的 `use_patch_defense: 0/1`，不强制改写              | 同左                                                  | 同左；与 Mask R-CNN 独立                                                      |
| `--vocabulary`         | `src/ORBSLAM2/Vocabulary/ORBvoc.txt`                                   | `src/ORBSLAM3/Vocabulary/ORBvoc.txt`                | `src/DynaSLAM/Vocabulary/ORBvoc.txt`                                        |
| 显示模式                 | 默认 `--viewer auto`，可用窗口时优先显示；`--headless` 强制无窗口    | RGB-D 同左；KITTI 必须开窗口                          | 默认无窗口；`--viewer` 开窗口                                               |
| RGB-D `--dataset`      | `RGBD_DATASET`，否则 `${HOME}/datasets/rgbd`                         | 同左                                                  | 必填                                                                          |
| RGB-D `--camera-yaml`  | `RGBD_CAMERA_YAML`，否则项目 `yaml/robot.yaml`                       | `RGBD_CAMERA_YAML`，否则项目 `yaml/ORBSLAM3.yaml` | 必填                                                                          |
| KITTI `--dataset`      | `KITTI_DATASET_ROOT/sequences/NN`，根默认 `${HOME}/datasets/dataset` | 同左                                                  | 必填，直接指向 `sequences/NN`                                               |
| KITTI `--sequence`     | 显式参数优先，其次数值数据目录名、`KITTI_SEQUENCE`、`00`             | 同左                                                  | 无该参数，直接传 `--dataset`                                                |
| KITTI `--camera-yaml`  | 默认按序列选 00–02 / 03 / 04–12 预设；13–21 必须显式指定              | 同左，使用 ORB-SLAM3 自己的预设                       | 必填，使用 DynaSLAM 自己的标定                                                |
| RGB-D `--associations` | 默认自动查找，可显式覆盖                                                 | 同左                                                  | 同左                                                                          |
| `--max-frames`         | `0`，即全序列                                                          | 同左                                                  | 不支持                                                                        |
| `--check-only`         | 默认关闭；指定后只检查、不启动 SLAM                                      | 同左                                                  | 不支持                                                                        |
| `--masks`              | 不支持                                                                   | 不支持                                                | 默认保存到 `<本次运行子目录>/masks`；可指定旧缓存；`no_save` 关闭缓存读写 |
| `--save-images`        | 不支持                                                                   | 不支持                                                | 默认关闭，仅 RGB-D 支持                                                       |
| DynaSLAM 原有动态处理    | —                                                                       | —                                                    | Mask R-CNN 开启；RGB-D 强制几何处理、预跟踪、背景修复开启                     |

表中的相机默认路径供当前本地工作区使用，选择其他数据时应显式提供匹配标定。`RGBD_DATASET`、`RGBD_CAMERA_YAML`、`KITTI_DATASET_ROOT`、`KITTI_SEQUENCE` 是环境变量；CLI 中显式提供的路径优先。DynaSLAM 不接受 `--headless`，默认已经无窗口，也不接受 `--viewer off`。DynaSLAM 的旧 `--output-dir` 仍兼容，但同样表示根目录。

当前根 `args.yaml` 的 `use_patch_defense: 0` 表示默认关闭 SVS；改成 `1` 或用 `--args-yaml` 指定另一份参数文件后，重新启动入口即可按该文件运行。DynaSLAM 的 Mask R-CNN 和 RGB-D 完整处理默认仍然开启。

三个算法的启动提示使用实际加载的防御开关，替换原固定的 `Modify By Korey (2026-01-05)` 行；原项目版权信息继续显示：

| 算法      | `use_patch_defense: 1`                                                                                | `use_patch_defense: 0`                                              |
| --------- | ------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------- |
| ORB-SLAM2 | `ORB-SLAM2 Version:SVS CopyRight(C) 2026 Korey,Chongqing University of Posts and Telecommunications.` | `SVS defense is disabled; running the original ORB-SLAM2 pipeline.` |
| ORB-SLAM3 | `ORB-SLAM3 Version:SVS CopyRight(C) 2026 Korey,Chongqing University of Posts and Telecommunications.` | `SVS defense is disabled; running the original ORB-SLAM3 pipeline.` |
| DynaSLAM  | `DynaSLAM Version:SVS CopyRight(C) 2026 Korey,Chongqing University of Posts and Telecommunications.`  | `SVS defense is disabled; running the original DynaSLAM pipeline.`  |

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

| 文件                                                                            | 用途                                                                                                         | 是否启动 SLAM                            |
| ------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------ | ---------------------------------------- |
| [setup_ubuntu2004.sh](setup_ubuntu2004.sh)                                         | 安装缺失的系统依赖并构建本地 Pangolin                                                                        | 否，但会安装/构建依赖                    |
| [setup_dynaslam_full.sh](setup_dynaslam_full.sh)                                   | 本地安装原版 Mask R-CNN 环境、权重并编译完整 DynaSLAM，见第 10 节                                            | 否，但会下载/构建依赖                    |
| [run_dynaslam_full.sh](run_dynaslam_full.sh)                                       | 完整 DynaSLAM 的 RGB-D/KITTI 单次运行；[直接运行命令](#dynaslam-单次运行直接使用下面的命令)，详细参数见第 11 节 | 是                                       |
| [dynaslam_requirements.txt](dynaslam_requirements.txt)                             | 独立 Python 3.7 环境中使用的 TF1/Keras 版本约束                                                              | 依赖清单                                 |
| [src/ORBSLAM3/build.sh](../src/ORBSLAM3/build.sh)                                  | 编译 ORB-SLAM3 的 RGB-D、KITTI 双目和设置回归测试，见第 12 节                                                | 否，编译后执行设置测试                   |
| [run_orbslam2.sh](run_orbslam2.sh)                                                 | ORB-SLAM2 单次运行；`rgbd` / `kitti` 选择输入类型                                                        | 是；`--check-only` 除外                |
| [run_orbslam3.sh](run_orbslam3.sh)                                                 | ORB-SLAM3 单次运行；`rgbd` / `kitti` 选择输入类型                                                        | 是；`--check-only` 除外                |
| [run_batch_experiments.sh](run_batch_experiments.sh)                               | 单目 / 双目 / RGB-D 实验矩阵、TUM / KITTI 评价、续跑及 CSV/XLSX                                              | 是；`--check` / `--report-only` 除外 |
| [lib/slam_runner.py](lib/slam_runner.py)                                           | ORB-SLAM2/3 共用的 RGB-D/KITTI 单次调度器                                                                    | 由入口调用，也可显式传参运行             |
| [lib/run_paths.py](lib/run_paths.py)                                               | 三个单次入口共用的独立结果目录分配器                                                                         | 否                                       |
| [lib/prepare_rgbd.py](lib/prepare_rgbd.py)                                         | DynaSLAM 单次入口的 RGB-D 索引准备；复用自动查找、配对和路径规范化逻辑                                       | 否                                       |
| [lib/batch_experiments.py](lib/batch_experiments.py)                               | 批量调度与 EVO；也保留单次入口及报表使用的公共辅助接口                                                       | 直接运行时执行批量任务；导入时不启动任务 |
| [lib/batch_modes.py](lib/batch_modes.py) / [lib/batch_inputs.py](lib/batch_inputs.py) | 传感器模式、相机选择、单目输入与只读 GT 转换                                                                 | 否                                       |
| [lib/batch_reports.py](lib/batch_reports.py)                                       | 按场景、算法、传感器模式独立汇总 CSV/Excel                                                                   | 否                                       |
| [batch_experiments.yaml](batch_experiments.yaml)                                   | 批量数据、算法、轮数、GT、输出配置                                                                           | 配置文件                                 |
| [batch_args.yaml](batch_args.yaml)                                                 | 批量实验使用的独立防御参数模板                                                                               | 配置文件，可与根 `args.yaml` 分别维护  |
| [batch_requirements.txt](batch_requirements.txt)                                   | 批量评价与 CSV/Excel 导表的 Python 依赖清单                                                                  | 依赖清单                                 |
| [tests/test_batch_experiments.py](tests/test_batch_experiments.py)                 | 手动 GT、TUM/KITTI 输入与评价回归测试，运行方式见第 9 节                                                     | 否，外部进程使用测试替身                 |
| [tests/test_run_directories.py](tests/test_run_directories.py)                     | DynaSLAM 每轮新目录、关联文件自动查找与配对、显式索引覆盖和共享掩码路径回归测试                              | 否，使用受控外部程序                     |
| [tests/test_slam_launchers.py](tests/test_slam_launchers.py)                       | 单次入口路由、快照、显示限制和回退的 CLI 回归测试                                                            | 否，使用受控外部程序                     |
| [tests/test_dynaslam_masks.py](tests/test_dynaslam_masks.py)                       | 动态类别、灰度输入及无检测结果的掩码回归测试                                                                 | 否，替换外部检测器                       |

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

这些入口从原 `tools/code/` 整理而来。`tools/code/rmse_batch_table.py` 仍保留在本地旧目录：它只评价已有的 `attack.txt` / `defense.txt`，不负责自动运行 SLAM，且通过文件顶部常量配置，没有 CLI 参数。本批量入口按传感器模式选择 Sim(3) 或 SE(3)；比较结果时必须核对同一对齐协议与轨迹采样类型。

## 2. 环境与解释器

ORB-SLAM2/3 单次入口优先使用环境变量 `PYTHON_BIN`，否则尝试项目 `.venv/bin/python`；若该解释器不可执行，则使用系统 `python3`。批量入口优先使用显式的 `PYTHON_BIN`，未指定时优先选择可执行的项目 `.venv-eval/bin/python`，再按原规则尝试 `.venv/bin/python` 和系统 `python3`。迁移来的旧虚拟环境可能含失效链接。

DynaSLAM Shell 入口使用 `PYTHON_BIN` 或当前 `PATH` 中的 `python3` 分配结果目录和准备 RGB-D 关联索引；RGB-D 预处理需要 NumPy、PyYAML。这与 C++ 内嵌的 Mask R-CNN 独立 Python 3.7 环境分开，`PYTHON_BIN` 不切换模型运行环境。

| 运行方式               | Python 依赖                                                                                                           |
| ---------------------- | --------------------------------------------------------------------------------------------------------------------- |
| KITTI / RGB-D 单次入口 | NumPy、PyYAML                                                                                                         |
| 完整批量运行           | NumPy、PyYAML、openpyxl、evo，以及每个数据集手动指定的有效 GT 文件                                                    |
| 批量 `--check`       | NumPy、PyYAML、与解释器同目录的 `evo_ape`；检查所选 GT 的基本格式，但不完整检查导表依赖，也不能证明 GT 物理对应关系 |
| 批量 `--report-only` | NumPy、PyYAML、openpyxl；不调用 EVO 或 SLAM                                                                           |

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

先准备 `.deps/Pangolin` 源码和 Git，具体来源与固定版本见 [项目安装说明](../README.md#b-installation)。此脚本要求 Ubuntu 20.04，必须由普通用户启动；只有安装系统包的步骤使用 `sudo`。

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

| 参数/变量           | 默认值          | 含义                                                  |
| ------------------- | --------------- | ----------------------------------------------------- |
| 无 CLI 参数         | 不自动 apt 安装 | 缺包时列出所需命令并退出；依赖齐全时继续构建 Pangolin |
| `--install-apt`   | 关闭            | 允许 `sudo apt-get update` 及安装缺失的声明包       |
| `--help` / `-h` | —              | 显示用法后退出                                        |
| 环境变量 `JOBS`   | `4`           | 构建并行数，必须是正整数                              |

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

| 专用参数/变量                              | 默认值                                                       | 含义                                                                                                      |
| ------------------------------------------ | ------------------------------------------------------------ | --------------------------------------------------------------------------------------------------------- |
| `--sequence NN`                          | 优先推断数字数据目录名，其次 `KITTI_SEQUENCE`，否则 `00` | 显式参数优先，序列编号 00–21；也支持 `--sequence=04`                                                   |
| `KITTI_DATASET_ROOT`                     | `${HOME}/datasets/dataset`                                 | 包含 `sequences/` 的数据根目录                                                                          |
| `--dataset PATH`                         | 数据根下 `sequences/NN`                                    | 直接指向含 `image_0/`、`image_1/`、`times.txt` 的 `sequences/NN`；数字目录名可用于推断标定        |
| `--camera-yaml PATH`                     | 按序列选择                                                   | 00–02 为 `KITTI00-02.yaml`，03 为 `KITTI03.yaml`，04–12 为 `KITTI04-12.yaml`；13–21 必须显式指定 |
| `--left-dir NAME` / `--right-dir NAME` | `image_0` / `image_1`                                    | 修改输入图像目录；标定须匹配实际相机                                                                      |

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

| 专用参数/变量                                 | 默认值                                                            | 含义                                                                                                                                          |
| --------------------------------------------- | ----------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------- |
| `--dataset PATH` / `RGBD_DATASET`         | `${HOME}/datasets/rgbd`                                         | RGB-D 序列目录；CLI 覆盖环境变量                                                                                                              |
| `--camera-yaml PATH` / `RGBD_CAMERA_YAML` | ORB-SLAM2：`yaml/robot.yaml`；ORB-SLAM3：`yaml/ORBSLAM3.yaml` | 相机配置；该默认文件不在 Git 分发中，需显式指定适合数据的文件                                                                                 |
| `--associations PATH`                       | 自动选择                                                          | 依次尝试有效的 `associations_tum.txt`、`associations.txt`、`association.txt`，否则根据 `rgb.txt` / `depth.txt` 在 0.02 秒内一一配对 |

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

| 参数                                 | 默认值                                                          | 作用                                                                       |
| ------------------------------------ | --------------------------------------------------------------- | -------------------------------------------------------------------------- |
| `--args-yaml PATH`                 | 根 `args.yaml`                                                | 读取并原样快照防御配置，不改写源文件                                       |
| `--viewer auto` / `--viewer off` | `auto`                                                        | 尝试窗口并对已识别图形初始化错误回退，或固定 headless                      |
| `--headless`                       | 关闭                                                            | 禁用 Viewer；ORB-SLAM3 KITTI 当前不支持，会明确报错                        |
| `--max-frames N`                   | `0`                                                           | 限制前 N 帧；0 为全序列，不能为负数                                        |
| `--check-only`                     | 关闭                                                            | 不启动 SLAM；检查索引/文件、配置快照以及可执行文件/动态库选择              |
| `--output-root PATH`               | `result/single_runs`                                          | 指定根目录；每次创建包含时间、算法、输入类型、显示模式及唯一后缀的新子目录 |
| `--vocabulary PATH`                | `src/<ORBSLAM2或ORBSLAM3>/Vocabulary/ORBvoc.txt`              | 词典                                                                       |
| `--gui-executable PATH`            | 对应 `stereo_kitti` / `rgbd_tum`                            | GUI 程序路径                                                               |
| `--headless-executable PATH`       | ORB-SLAM2：`*_headless`；ORB-SLAM3 RGB-D：同一个 `rgbd_tum` | ORB-SLAM3 RGB-D 自动追加 `--no-viewer`；KITTI 不支持无窗口               |
| `--help` / `-h`                  | —                                                              | 显示 Python 调度器的完整 CLI                                               |

SVS 的开关是参数文件顶层 `use_patch_defense: 0/1`，不是单独的 CLI 防御选项。可按下面方法生成独立配置，再把 `--args-yaml` 加入上述单次命令：

```bash
sed 's/^use_patch_defense:.*/use_patch_defense: 0/' args.yaml > args_svs_off.yaml
sed 's/^use_patch_defense:.*/use_patch_defense: 1/' args.yaml > args_svs_on.yaml

PYTHON_BIN=/usr/bin/python3 bash scripts/run_orbslam2.sh kitti \
  --dataset /path/to/dataset/sequences/04 --headless \
  --args-yaml "$PWD/args_svs_on.yaml"
```

ORB-SLAM2/3 每轮保留 `args.yaml`、`camera.yaml`、`run.json`，以及输入索引 `times.txt` 或 `associations.txt`。日志在 `01_headless/slam.log` 或 `01_viewer/slam.log`；图形回退后还有 `02_headless/slam.log`；目录名保留启动模式，`run.json` 记录最终模式和各次尝试。轨迹复制到运行目录顶层。Ctrl+C 会请求停止并保留可用输出，状态为 `interrupted`；完整性失败保留轨迹和日志并返回非零。批量输出、格式和评价细节见[第 7 节](#7-run_batch_experimentssh自动运行并生成-rmse-表格)。

2026-11-08 合并入口后的实测：`run_orbslam2.sh rgbd`、`run_orbslam2.sh kitti`、`run_orbslam3.sh rgbd`、`run_orbslam3.sh kitti` 均完成真实数据前 12 帧，退出码 0，轨迹列数、有限值和旋转/四元数校验通过。前三者测试 headless，ORB-SLAM3 KITTI 使用 Viewer。另有 26 项 Python 回归测试通过，包括使用受控程序的 8 项单次入口测试。结果见本地 `result/single_launchers_20261108/validation.json`；未进行 RMSE 评价。

## 7. run_batch_experiments.sh：自动运行并生成 RMSE 表格

### 7.1 使用步骤与 CLI

此入口使用 `scripts/lib/batch_experiments.py` 和本目录的 [batch_experiments.yaml](batch_experiments.yaml)，在同一数据集上分别调度 `mono`（单目）、`stereo`（双目）、`rgbd`（RGB-D），再用 EVO 计算平移 APE RMSE 并导出 CSV/Excel。`input_mode: rgbd|kitti` 只表示数据目录布局；传感器模式由 `algorithms.<算法>.executable.<模式>` 与数据集 `modes` 共同确定。单次 launcher 仍只接受 `rgbd|kitti`，新增单目支持属于本批量入口。

先准备第 2 节的评价环境，再把配置复制到 `scripts/` 内，保留相对路径的含义。填写序列目录、GT、匹配的相机 YAML、模式开关、轮数和新的输出目录；未安装或不运行的算法将 `runs` 设为 0。防御模板继续独立使用 `batch_args.yaml`，每个任务复制后设置 OFF/ON，不改写根 `args.yaml`。

```bash
cp scripts/batch_experiments.yaml scripts/my_batch.yaml
# 编辑 scripts/my_batch.yaml 后，先只检查，再启动。
bash scripts/run_batch_experiments.sh --config scripts/my_batch.yaml --check
bash scripts/run_batch_experiments.sh --config scripts/my_batch.yaml

# 最多同时运行 3 个实验；省略时使用 YAML 的 max_parallel。
bash scripts/run_batch_experiments.sh --config scripts/my_batch.yaml --jobs 3

# 只根据已有状态重建报表，不运行 SLAM/EVO。
bash scripts/run_batch_experiments.sh --config scripts/my_batch.yaml --report-only
bash scripts/run_batch_experiments.sh --help
```

批量入口优先使用 `.venv-eval/bin/python`；需要其他已准备环境时，在命令前设置 `PYTHON_BIN=/path/to/python`。CLI 保持如下选项：

| 参数                | 默认值                             | 作用                                                                                                       |
| ------------------- | ---------------------------------- | ---------------------------------------------------------------------------------------------------------- |
| `--config PATH`   | `scripts/batch_experiments.yaml` | 选择实验计划；该 CLI 路径相对于终端工作目录                                                                |
| `--jobs N`        | YAML `max_parallel`，未配置为 `1` | 同时运行的实验任务上限；正整数，`--jobs 1` 切回串行；当前计划默认 `3` |
| `--check`         | 关闭                               | 展开启用模式，检查所用程序、动态库、相机、GT 基本格式及 EVO；不启动 SLAM/EVO，也不能证明物理标定或跟踪质量 |
| `--report-only`   | 关闭                               | 从 `output_dir/runs/` 的已有任务状态重建 CSV/XLSX；不访问算法程序、数据集或 GT，不进行 GT 转换           |
| `--help` / `-h` | —                                 | 查看参数；仍需基本 Python 模块可导入                                                                       |

`--report-only` 会重写汇总表；与 `--check` 同时传入时优先导表，请分开使用。此入口没有单次脚本的 `--headless`、`--max-frames`、`--check-only` 或 `--output-root`；程序及输出目录均通过 YAML 选择。首次迁移到多模式任务时使用新的 `output_dir`；旧目录保留，可单独 `--report-only`。

### 7.2 模式开关、相机与完整配置

所有 YAML 相对路径均以该配置文件所在目录解析。当前计划运行 hallway、meeting、parking 的 3 个干净序列和 9 个攻击序列；ORB-SLAM2、ORB-SLAM3、DynaSLAM 均运行单目和 RGB-D，每种防御状态重复五次，共 720 个任务。三种算法均使用无窗口 TUM 入口。下方通用配置示例展示如何通过数据集覆盖模式开关。ORB-SLAM2 的相关目标可在 `SLAM` 根目录编译；以下使用独立构建目录，避免复用搬迁前的 CMake 缓存：

```bash
cmake -S src/ORBSLAM2 -B src/ORBSLAM2/build_mono_headless_ubuntu2004 \
  -DCMAKE_BUILD_TYPE=Release \
  -DOpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4 \
  -DPangolin_DIR="$PWD/.deps/pangolin-ubuntu2004/lib/cmake/Pangolin"
cmake --build src/ORBSLAM2/build_mono_headless_ubuntu2004 \
  --target mono_tum_headless mono_kitti_headless rgbd_tum_headless --parallel 2
```

这依赖已经准备好的 OpenCV、Pangolin、DBoW2 和 g2o。常规 `JOBS=4 bash src/ORBSLAM2/build.sh` 全量构建也包含这两个目标。`mono_tum_headless` / `mono_kitti_headless` 与原可视化入口共用源码，通过编译定义关闭 Viewer；它们不创建显示窗口，仍需要原有动态库。输入参数和 TUM 关键帧输出保持一致。

| 配置项                                                                              | 含义                                                                                                                   |
| ----------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------- |
| `output_dir` / `args_yaml`                                                      | 输出及续跑目录 / 独立防御模板；更换实验条件或模板时使用新输出目录                                                      |
| `max_parallel`                                                                  | 实验任务并行上限，未配置时为 `1`；当前计划为 `3`，可由 `--jobs N` 覆盖 |
| `segfault_retries`                                                              | SLAM 段错误后自动重跑的额外次数，默认 `2`；非负整数，`0` 关闭自动重试 |
| `timeout_seconds` / `evo_timeout_seconds`                                       | 每次 SLAM / EVO 超时秒数，默认 `1800` / `120`                                                                      |
| `max_timestamp_difference`                                                        | EVO 的 TUM 时间匹配容差，默认 `0.02` 秒；单目/RGB-D 插值后时间戳相同，此值不扩大 GT 覆盖范围；KITTI 格式不传此参数 |
| `defense_modes`                                                                   | `[0, 1]` 为防御 OFF/ON；也可只用 `[0]` 或 `[1]`                                                                  |
| `algorithms.<算法>.executable.<模式>.enabled`                                     | 必填 `0/1`，也接受 YAML 布尔值；未声明的模式关闭，不接受字符串开关                                                   |
| `algorithms.<算法>.executable.<模式>.path`                                        | 一个程序路径，或按布局配置的 `{rgbd: 路径, kitti: 路径}`；不从程序名推断模式                                         |
| `algorithms.<算法>.vocabulary`                                                    | 对应算法的 ORB 词典                                                                                                    |
| `algorithms.<算法>.timeout_seconds`                                               | 可选的单次 SLAM 超时，覆盖全局值；当前 DynaSLAM 为 `172800` 秒以覆盖首轮 CPU 掩码生成，其余算法为 `1800` 秒 |
| `algorithms.<算法>.extra_args`                                                    | 列表或按 `input_mode` 的列表字典；支持 `{project}`、`{dataset}`、`{scene}`、`{dataset_id}` 路径模板，展开后作为单个参数传入 |
| `executable.<模式>.extra_args`                                                    | 可选，完整覆盖算法级参数；`[]` 表示清空，也支持按布局的列表字典                                                      |
| `algorithms.<算法>.env`                                                           | 可选的子进程环境变量；覆盖 `LD_LIBRARY_PATH` 时需包含全部所需库目录                                                  |
| `datasets[].path` / `scene`                                                     | 单个序列根目录 / 唯一场景名；建议显式填写 `scene`，不得含路径分隔符；省略时沿用 `Attack` / `Origin` 路径推导规则 |
| `datasets[].input_mode`                                                           | 数据布局 `rgbd`（默认）或 `kitti`，不表示 SLAM 的传感器模式                                                        |
| `datasets[].modes`                                                                | 可选 `{mono: 0/1, stereo: 0/1, rgbd: 0/1}`，覆盖该数据集中所有参与算法的同名开关，未写的键继承算法设置               |
| `datasets[].runs`                                                                 | 各算法在**每个启用传感器模式、每种防御状态**下的重复次数；`0` 跳过算法及其未使用依赖检查                       |
| `datasets[].camera`                                                               | 公共路径、按算法的公共路径，或每算法的 `default` 与模式覆盖，规则见下文                                              |
| `datasets[].gt` / `gt_format`                                                   | 必填源 GT 路径 / 可选源格式 `tum                                                                                       |
| `datasets[].trajectory_format` / `trajectory_file`                              | 双目/RGB-D 的估计轨迹默认声明；未填时按布局选择 `tum                                                                   |
| `executable.<模式>.trajectory_format` / `trajectory_file` / `trajectory_kind` | 可选模式级估计轨迹声明；文件名不得含目录；类型为 `frame                                                                |
| `evo_alignment`                                                                   | 废弃的兼容字段，仍可解析 `se3                                                                                          |

无数据集覆盖时，取“算法启用模式”与“布局支持模式”的交集：`rgbd` 布局支持 `mono/rgbd`，`kitti` 布局支持 `mono/stereo`，检查输出会列明被排除的模式。若数据集显式启用不适用的模式则报错，例如 TUM 的 `stereo: 1`。对最终启用的适用模式，缺程序路径、相机或输入文件都会报错，不会静默跳过。

以下完整例子可保存为 `scripts/my_batch.yaml`。每个数据集有 2 种传感器模式 × 5 轮 × 2 种防御状态 = 20 个任务，两组共 **40 个任务**。全局单目关闭，数据集 `modes.mono: 1` 将其打开；不写该覆盖时仍保持原有 RGB-D/双目运行。

```yaml
output_dir: ../result/batch_sensor_modes_my_experiment
args_yaml: batch_args.yaml
timeout_seconds: 1800
evo_timeout_seconds: 120
max_timestamp_difference: 0.02
defense_modes: [0, 1]
algorithms:
  ORBSLAM2:
    vocabulary: ../src/ORBSLAM2/Vocabulary/ORBvoc.txt
    extra_args: []
    executable:
      mono:
        enabled: 0
        path:
          rgbd: ../src/ORBSLAM2/Examples/Monocular/mono_tum_headless
          kitti: ../src/ORBSLAM2/Examples/Monocular/mono_kitti_headless
        extra_args: []
        # 默认：tum / KeyFrameTrajectory.txt / keyframe
      stereo:
        enabled: 1
        path: ../src/ORBSLAM2/Examples/Stereo/stereo_kitti_headless
      rgbd:
        enabled: 1
        path: ../src/ORBSLAM2/Examples/RGB-D/rgbd_tum_headless

datasets:
  - scene: fr1_xyz_clean
    path: /path/to/rgbd_dataset_freiburg1_xyz
    input_mode: rgbd
    gt: /path/to/rgbd_dataset_freiburg1_xyz/groundtruth.txt
    gt_format: tum
    trajectory_format: tum
    camera:
      ORBSLAM2:
        default: ../src/ORBSLAM2/Examples/RGB-D/TUM1.yaml
        mono: ../src/ORBSLAM2/Examples/Monocular/TUM1.yaml
    modes: {mono: 1, stereo: 0, rgbd: 1}
    runs: {ORBSLAM2: 5}

  - scene: kitti_04_clean
    path: /path/to/dataset/sequences/04
    input_mode: kitti
    gt: /path/to/dataset/poses/04.txt
    gt_format: kitti
    trajectory_format: kitti
    camera:
      ORBSLAM2:
        default: ../src/ORBSLAM2/Examples/Stereo/KITTI04-12.yaml
        mono: ../src/ORBSLAM2/Examples/Monocular/KITTI04-12.yaml
    modes: {mono: 1, stereo: 1, rgbd: 0}
    runs: {ORBSLAM2: 5}
```

相机选择顺序为 `camera.<算法>.<模式>`，再回退 `camera.<算法>.default`。下面两种公共写法也继续支持，分别供所有算法/模式共用、或供指定算法的各模式共用；是否物理适配仍由使用者核对。

```yaml
# 数据集内：所有算法、所有模式共用。
camera: /path/to/matching_camera.yaml

```

或在另一个数据集内，为每个算法的所有模式共用：

```yaml
camera:
  ORBSLAM2: /path/to/orbslam2_camera.yaml
  ORBSLAM3: /path/to/orbslam3_camera.yaml
```

程序不会按文件名自动替换标定。当前计划中，同场景的干净/攻击数据使用同一标定：ORB-SLAM2 与 DynaSLAM 使用 `Origin/<场景>/tum/orbslam2.yaml`；ORB-SLAM3 使用从它生成的同值兼容版 `orbslam3.yaml`，补充 `Camera.type: PinHole` 并将深度相关参数写为其 legacy 读取器要求的浮点类型。自录或修改过的数据仍应对照实际内参、分辨率、深度单位及双目基线核对，不能把路径存在当作标定正确。

旧 `executable: /path/to/program` 及 `executable: {rgbd: path, kitti: path}` 仍可用，分别按布局生成原有 RGB-D/双目任务。需要运行单目时使用上面的显式模式写法。

批量入口直接启动 YAML 中的程序，没有单次调度器的 GUI 自动回退。三个算法现在均提供 `Examples/Monocular/mono_tum_headless` 和 `Examples/RGB-D/rgbd_tum_headless`，与 GUI 入口共用源码、通过编译定义关闭 Viewer。需要可视化时换回不带 `_headless` 的程序。ORB-SLAM3 的普通 RGB-D 入口继续支持 `--no-viewer`；其 KITTI 双目仍固定使用 Viewer。DynaSLAM 的单目保留可选掩码目录位置参数，不接受 `--no-viewer`。

#### DynaSLAM：完整功能与窗口选择

先执行第 10 节的完整安装/构建脚本，再核对 [批量 YAML](batch_experiments.yaml) 中 DynaSLAM 的程序、相机和 `runs.DynaSLAM`。单目和 RGB-D 均通过一个掩码目录位置参数启用语义分割；`no_save` 表示每帧推理且不缓存。相对目录 `[masks]` 位于各自 `attempt_###` 下，不能在不同实验间共享。

当前配置使用 `extra_args: ["{project}/result/dynaslam_mask_cache/{scene}_{dataset_id}"]`。`dataset_id` 来自数据集绝对路径的摘要，同一数据集的单目/RGB-D、各轮次、SVS 开关和重试共用一个绝对目录；不同数据集分开保存，避免干净/攻击图像串用掩码。仅缓存原始网络语义掩码，各次运行仍独立执行后续几何处理。缺少某张掩码时才加载网络并生成，完整命中时不初始化 Python、模型或预热推理。网络权重或图像内容更换后，应使用新的缓存目录。

RGB-D 同时保存修复图像可在模式节点提供 `["绝对掩码目录", inpaint]`；单目只传掩码目录。首次生成完整序列缓存需要额外时间，`timeout_seconds` 是每次运行的总上限，应涵盖首轮推理耗时。

```yaml
# algorithms.DynaSLAM 内的片段；保留该算法的 vocabulary 配置。
executable:
  mono:
    enabled: 0
    path:
      rgbd: ../src/DynaSLAM/Examples/Monocular/mono_tum
      kitti: ../src/DynaSLAM/Examples/Monocular/mono_kitti
    extra_args: []
  stereo:
    enabled: 1
    path: ../src/DynaSLAM/Examples/Stereo/stereo_kitti_headless
    extra_args: [no_save]
  rgbd:
    enabled: 1
    path: ../src/DynaSLAM/Examples/RGB-D/rgbd_tum_headless
    extra_args: [no_save]  # 需要缓存/修复图像时替换为 [masks, inpaint]
env: {DYNA_SLAM_FULL_MODE: "1"}
```

`DYNA_SLAM_FULL_MODE=1` 强制开启 RGB-D 几何检测、预跟踪和背景修复；KITTI 双目使用语义分割路径，不使用 RGB-D 几何/修复模块。开启单目并不代表继承这些 RGB-D/双目动态场景处理能力。

| 传感器模式 | 无窗口程序                                                | 可视化程序                                       |
| ---------- | --------------------------------------------------------- | ------------------------------------------------ |
| `rgbd`   | `../src/DynaSLAM/Examples/RGB-D/rgbd_tum_headless`      | `../src/DynaSLAM/Examples/RGB-D/rgbd_tum`      |
| `stereo` | `../src/DynaSLAM/Examples/Stereo/stereo_kitti_headless` | `../src/DynaSLAM/Examples/Stereo/stereo_kitti` |

要可视化，替换 `executable.rgbd.path` / `executable.stereo.path` 为右列路径，保留分割参数，并使用可访问显示窗口的终端。DynaSLAM 不解析 `--no-viewer`。两类程序复用同一算法源码，headless 只关闭 Viewer；RGB-D 输出八列 TUM `CameraTrajectory.txt` 与关键帧轨迹，KITTI 双目输出十二列 `CameraTrajectory.txt`，没有额外 `CameraTrajectoryTUM.txt`。

当前 CMake 的 Mask R-CNN 开关及 RGB-D 几何处理默认开启。原生 RGB-D/双目程序缺少掩码位置参数时会跳过网络；相机 YAML 可用 `DynaSLAM.EnableGeometry`、`DynaSLAM.EnableLightTrack`、`DynaSLAM.EnableInpaint` 显式关闭阶段，`DYNA_SLAM_FULL_MODE=1` 则强制 RGB-D 三者开启。`args.yaml` 的 SVS 开关独立控制防御。完整功能的安装、运行命令和既有验证范围见第 10–11 节。

### 7.3 输入、轨迹声明、GT 与 EVO 对齐

| `input_mode` 布局 | 传感器模式 | 必需输入                                                        | 原生调用接口                                           |
| ------------------- | ---------- | --------------------------------------------------------------- | ------------------------------------------------------ |
| `rgbd`            | `mono`   | `rgb.txt` 及其指向的图像                                      | `程序 词典 相机YAML 数据集 [extra_args...]`          |
| `rgbd`            | `rgbd`   | 四列 RGB/Depth 关联文件，或可配对的 `rgb.txt` / `depth.txt` | `程序 词典 相机YAML 数据集 关联文件 [extra_args...]` |
| `kitti`           | `mono`   | `times.txt`、`image_0/000000.png` 等左目图像                | `程序 词典 相机YAML 数据集 [extra_args...]`          |
| `kitti`           | `stereo` | `times.txt`、同步且已校正的 `image_0/`、`image_1/`        | `程序 词典 相机YAML 数据集 [extra_args...]`          |

单目任务不检查深度图或右目图像。TUM 单目原生入口固定读取数据目录的 `rgb.txt`，并跳过前三行；索引必须保留 TUM 标准的三行 `#` 注释头，之后才是严格递增的时间戳与图像路径，不再插入注释或只有空格的行，以匹配原生读取器。配置预检查（包括 `--check`）会读取并校验该索引、时间戳和 RGB 图像路径，避免启动批次后每轮才重复报错；预检查不写入数据集或结果索引。缺少索引或标准头时程序只报错，不重写数据，不会借 RGB-D 配对来筛掉帧，也不会把关联文件作为单目位置参数。RGB-D 仍按第 5 节查找 `associations_tum.txt`、`associations.txt`、`association.txt`，否则配对 `rgb.txt` / `depth.txt`。批量关联文件中的图像路径应相对于数据目录，没有单次入口额外的绝对路径规范化步骤。

KITTI 图像须使用六位连续编号，`times.txt` 为严格递增的有限时间戳，每行一个数值；批量入口使用全序列，不提供限帧选项。程序只选择用户写出的相机 YAML，不自动解析 `calib.txt` 或根据目录名更换标定。输入索引快照和中间文件都写入结果目录，原数据保持只读。

估计轨迹与源 GT 分别声明：

| 字段或模式               | 默认与用途                                                                                               |
| ------------------------ | -------------------------------------------------------------------------------------------------------- |
| `mono` 估计轨迹        | `trajectory_format: tum`、`trajectory_file: KeyFrameTrajectory.txt`、`trajectory_kind: keyframe`   |
| `stereo/rgbd` 估计轨迹 | 使用数据集 `trajectory_format` / `trajectory_file`；省略时按布局为 `kitti                            |
| 模式节点轨迹字段         | 覆盖本模式的格式、文件和类型；数据集逐帧声明不会覆盖单目默认值                                           |
| `datasets[].gt_format` | 源 GT 格式；省略时回退到数据集 `trajectory_format`，再省略则按布局推导 `rgbd→tum`、`kitti→kitti` |

`gt` 必须由使用者明确指定，可位于数据目录外，也可名为 `groundtruth.txt` 或其他名称；不会搜索其他文件。每个数据集的 OFF/ON、各算法和各模式共享选定的源 GT，程序不会改写它。文件格式如下：

| 格式      | 内容                                                                                                    |
| --------- | ------------------------------------------------------------------------------------------------------- |
| `tum`   | 八列 `timestamp tx ty tz qx qy qz qw`，时间单位为秒                                                   |
| `kitti` | 十二列相机 SE(3) 位姿矩阵前三行，按行展开：`r00 r01 r02 tx r10 r11 r12 ty r20 r21 r22 tz`，没有时间戳 |

TUM GT 时间戳须非递减，且至少包含三个不同时间戳；时间倒序、非有限值和无效四元数会报错。允许源 GT 出现重复时间戳（例如 freiburg2_xyz）；预检查会提示重复记录数，评价时每个时间戳保留首条位姿，将去重后的 `groundtruth_tum.txt` 写入当前任务目录，后续插值使用这个副本，源文件不改写。该规则只适用于 GT，图像索引和估计轨迹仍要求严格递增。

源 GT 与估计格式相同且无需去重时不做格式转换；单目/RGB-D 的 TUM 评价仍会执行下述时间插值。KITTI 单目默认输出 TUM 关键帧轨迹：程序会把**选定的**十二列 KITTI GT 与 `times.txt` 按帧号组合为 TUM GT，保留相机坐标系和位置，只转换表示，并把转换结果写入当前任务目录。若已经提供同时间基准的 TUM GT，显式设 `gt_format: tum`，无需格式转换。该 KITTI→TUM 转换也可服务于声明 TUM 输出的自定义程序；其他不支持的格式转换会报错。状态保存源 GT 路径/摘要、实际评价路径及格式；数据集和源 GT 始终只读。

例如 KITTI 双目 headless 的 TUM 逐帧输出可声明为：

```yaml
# algorithms.ORBSLAM2.executable.stereo 内：
trajectory_format: tum
trajectory_file: CameraTrajectoryTUM.txt
trajectory_kind: frame
# 对应 datasets 条目内仍明确源 GT：gt_format: kitti
```

`--check` 与运行均检查 GT 至少三行、列数、有限值，以及 TUM 时间戳递增和单位四元数 / KITTI 有效旋转矩阵；KITTI 源 GT 与 `times.txt` 应逐行对应。GT 仍须与输入的相机坐标系、时间基准和米制单位一致；基本校验不能证明物理对应关系。

EVO 对齐由**传感器模式**固定选择，与输入布局或文件格式无关：

| 传感器模式            | `evo_alignment` | EVO 参数                        |
| --------------------- | ----------------- | ------------------------------- |
| `mono`              | `sim3`          | `-a -s`，旋转/平移及尺度对齐  |
| `stereo` / `rgbd` | `se3`           | `-a`，旋转/平移对齐、保留尺度 |

两类格式均使用 `evo_ape <格式> GT estimate ... -r trans_part --save_results ...`；TUM 另传 `--t_max_diff`。全局 `evo_alignment` 已废弃并忽略，即使旧配置写 `sim3`，双目/RGB-D 也不会因此校正尺度。对齐指评估协议，不改变 SLAM 内部优化算法。

`frame` 轨迹继续检查完整帧数、有限值、TUM 时间戳/四元数或 KITTI 旋转矩阵。`keyframe` 轨迹不要求位姿数量等于输入帧数，但至少要有三个有限有效位姿；原始轨迹时间戳必须严格递增，每个位姿对应有效输入时间戳，不能重复或额外造时间戳。

单目和 RGB-D 的 **TUM 输出**自动先插值 GT，再运行 EVO，默认开启，无需添加配置：

1. 按本轮实际输出轨迹的时间戳采样 GT：位置采用线性插值，姿态采用最短旋转路径的四元数 SLERP。只处理 GT，不插值、缩放或补造 SLAM 位姿。
2. 严格保留 GT 起止时刻之间的估计位姿，不做外推。首尾超出范围的位姿即使落在旧 20 ms 容差内也排除；在任务目录写入 `<原轨迹名>_evaluation.txt` 副本，原轨迹不改写。不足三个位姿时记为“评估异常”。
3. 任务目录中的 `groundtruth_interpolated.txt` 与评价轨迹逐行使用相同时间戳，再交给 EVO，避免它只选择少量最近邻匹配点。单目使用 `-a -s`，RGB-D 仅使用 `-a`，不校正其真实尺度。KITTI 十二列矩阵评价和双目原有评价方式不变。

例如原始 `cam_gt.txt` 只有 831 个 Cartographer 节点时，每次单目/RGB-D 运行会分别生成与本次关键帧/逐帧位姿对应的插值 GT；不能复用另一次运行的插值结果。GT 节点较稀疏时，插值只是近似，不会提高参考轨迹的真实精度；Cartographer 轨迹也不是独立测量真值。

结果 JSON 和明细 CSV/Excel 记录 `evaluation_protocol: tum_linear_slerp_v1`、`evaluation_gt`、`evaluation_trajectory`、`evaluation_pose_count`、`evaluation_pose_ratio`、`gt_boundary_excluded_count` 和 `evaluation_note`；JSON 另保留被排除的时间戳。`gt_interpolated_pose_count` 是需要在两个源 GT 节点之间插值的位姿数（恰好位于源时间戳的位姿不计入）；`gt_source_pose_count` 是去重后的源 GT 节点数。`gt_source_max_gap_seconds` 记录源 GT 的最大时间间隔，`gt_interpolation_max_gap_seconds` 记录实际插值所跨的最大节点间隔；全部恰好匹配时后者为 0。`pose_count` 仍是原始输出位姿数，RMSE 只评价 GT 覆盖的时段。

再次执行批量脚本时，旧方法下已经“成功”的单目/RGB-D TUM 任务会先把原 `result.json`、`evo_result.zip` 和 EVO 日志备份到该任务的 `evaluation_before_interpolation/`，再复用已有轨迹按新方法重评，不重跑 SLAM。原本评分失败且已保存完整轨迹的任务也会复用轨迹；已经采用新方法成功的任务继续跳过。其他配置/GT 摘要的变化仍按原有指纹规则检查，中断或轨迹损坏的任务仍可能需要重跑。仅生成报表不会触发重评；报表禁止把同一组中旧的最近邻评估和新的插值评估混作正式对比。

ORB-SLAM2 只有在**末尾连续处于原生 `LOST` 状态达到 3 秒，且直到全部输入帧处理结束仍未恢复**时，才将整轮记为“定位丢失”。门槛由批量 YAML 的 `tracking_lost_timeout_seconds: 3.0` 配置，使用数据集时间戳计算，不使用程序运行耗时。单帧/短时 LOST、中途即使较长时间失跟踪但后来恢复，均只记录事件，不自动否决整轮评价。`NOT_INITIALIZED` 不等于 `LOST`；`Track lost soon after initialisation, reseting...` 单独记录为重置诊断，也不直接认定整轮失败。初始化一直未成功时，缺失的轨迹仍归为“运行异常”。

DynaSLAM 单目 TUM 关键帧任务增加独立的“初始化失败”终态：程序正常退出（退出码 0），日志声明的输入帧数与计划一致，按顺序出现最终 tracking time 统计、对应轨迹文件的保存提示和 `trajectory saved!`，全程没有 `New Map created` 或 `System Reseting`，且实际生成的关键帧轨迹文件为 0 字节时，记为“初始化失败”，原因注明全序列未建立初始地图，跳过 EVO。该结果不参与 RMSE 统计，再次运行会跳过。已创建地图后的空轨迹、文件缺失、完成记录不足、帧数不一致、崩溃或超时仍按异常处理；不凭空轨迹推测内部 `LOST` 状态。其他算法/传感器模式不采用这个日志推断。旧的“运行异常”记录不会由仅导表操作改写，再次执行实验时仍按原续跑规则重试。

内部逐帧状态由所有模式共用的 `ORB_SLAM2` 共享库写入当前运行目录的 `tracking_states.log`，包括 `[Tracking] state_reporting=2`、每个 `System::TrackMonocular/TrackRGBD/TrackStereo` 调用对应的时间戳/状态以及有序地图重置信息。终端保留原生启动信息，不打印逐帧状态。这与内部状态一致，并覆盖 LOST、恢复为 OK、初始化和重置之后的帧。须重编译该库，例如 `cmake --build src/ORBSLAM2/build_mono_headless_ubuntu2004 --target ORB_SLAM2 --parallel 2`。批处理校验状态时间戳与输入逐帧对应；旧日志只有进入 LOST 的事件，不能据此推测何时恢复。当前 YAML 使用独立的 `_persistent_tracking` 输出目录，判定版本和持续门槛均纳入任务指纹，避免与旧结果混用。

批处理优先读取每次 `attempt_###/tracking_states.log`，实际日志路径保存在 `tracking_log` 字段；普通输出仍位于同目录的 `slam.log`。如果独立日志存在但损坏，会明确报错，不会静默使用另一份记录覆盖异常。没有独立日志的历史版本继续读取原 `slam.log`。原生跟踪状态始终只写入独立日志：直接执行 `rgbd_tum` 等程序、单次 launcher、批处理、stdout 重定向和管道输出均不再镜像逐帧记录。旧 `ORB_SLAM_TRACKING_STDOUT` 环境参数也不能重新打开状态打印。原生启动信息和原有错误消息继续显示；3 秒持续失跟踪和恢复判定不变。

状态 JSON 和明细 CSV/Excel 记录 `tracking_lost_events`、`tracking_lost_frames`、`tracking_recovered_events`、`tracking_max_lost_seconds`、`tracking_unrecovered_seconds`、`tracking_final_state`、`tracking_reset_count` 和 `tracking_coverage`。其中 `tracking_coverage` 是全程处于 OK 状态的输入帧比例；`tracking_final_map_tracked_frames` 和 `tracking_final_map_coverage` 记录最后一次实际地图重置之后的 OK 帧数及其占全部输入的比例，实际输出位姿数仍看 `pose_count`。末尾连续 LOST 时长从该段首个 LOST 帧计到最后一个输入帧，期间恢复或离开 LOST 都会打断连续计时。超时或异常退出且尚未处理完整序列时，不能认定“直到序列结束无法恢复”，仍记“运行异常”；若完整输入已处理且满足持续失跟踪门槛，则保留定位失败结论。

恢复后继续检查轨迹和 EVO 条件。原生 TUM 逐帧导出会省略 LOST 和初始化阶段的位姿，因此该类任务按原生 OK 帧的时间戳检查输出，允许恰好由非 OK 帧解释的缺口，不补造位姿，其他缺失/损坏轨迹仍记“运行异常”。发生实际地图重置时，原生导出会清除旧地图位姿；程序根据 `Tracking::Reset` 的 `System Reseting` 日志定位最后一次重置，只要求 TUM 逐帧输出覆盖此后所有 OK 帧，不把旧地图已清除的位姿误判为缺失。全程跟踪覆盖率与最终地图覆盖率分别保留，评价使用实际保存的有效轨迹，不补造旧地图位姿。单目关键帧继续按原有采样规则校验。GT 关联或 EVO 失败记为“评估异常”，保留 `slam_done` 阶段，重试评价时复用已有轨迹。ORB-SLAM3、DynaSLAM 的日志识别保持原有行为。

状态和报表记录 `trajectory_kind`、`pose_count` 与 `expected_frames`。关键帧较少本身不表示定位丢失；关键帧任务“成功”只表示该采样轨迹通过检查且 EVO 成功，不能证明每张图像连续跟踪成功，也不能把其采样口径当作逐帧轨迹。自定义单目逐帧程序应显式声明 `trajectory_kind: frame` 和实际文件/格式；本次不修改 ORB-SLAM2 原生单目导出接口的限制。

EVO ZIP 的 `stats.json` 提供平移 APE 的 RMSE、mean、median、std、min、max、sse 七项统计；本入口不自动计算 RPE。

### 7.4 输出、续跑与参数冻结

```text
result/batch_sensor_modes_my_experiment/
├── batch.log
├── batch.lock
├── args_template.yaml
├── runs/<scene>/<algorithm>/<sensor_mode>/001/defense_0/
│   ├── args.yaml
│   ├── associations.txt              # RGB-D；单目为 rgb_index.txt，KITTI 为 times.txt
│   ├── groundtruth_tum.txt           # 源 KITTI GT 转 TUM 时生成
│   ├── result.json                   # 模式、对齐、轨迹类型、GT 来源等
│   ├── attempt_001/
│   │   ├── slam.log
│   │   ├── CameraTrajectory.txt       # 逐帧模式的默认评价文件
│   │   └── KeyFrameTrajectory.txt     # 单目模式的默认评价文件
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

主 CSV 和 Excel 按同场景、算法、**传感器模式**、轮次编号并排显示 `off_rmse_m`、`on_rmse_m`、状态、差值、变化比例及日志。`delta_rmse_m = ON − OFF`，负值表示对应编号的误差下降；定位丢失、异常或缺少对应结果时不伪造改善数值。调度先按防御模式、再按轮次独立运行，没有同步随机条件或线程执行路径的机制。因此同编号差值仅为描述性参考，`comparison_note` 明确标注“非严格配对统计比较”。最终正式评价使用下述各组**RMSE 数值中位数与 Clean 基线 11% 容忍阈值**。逐轮表的评价列引用同组最终中位数判定，逐轮差值和百分比保持中性色。同一轮次的 mono/rgbd 或 mono/stereo 不会覆盖或互相配对。明细 CSV 保留全部成功和失败的原始任务，以及 `input_mode`、`sensor_mode`、`evo_alignment`、`trajectory_kind` 等元数据。

`<scene>_summary.csv` 按“数据集/序列、算法、传感器模式、实验条件”分组，防御 OFF/ON 分别统计，每项 EVO 指标一行。包含 **RMSE、平均误差、中位误差、误差标准差、最小误差、最大误差、误差平方和**；RMSE 跨轮汇总使用数值中位数，其他六项指标跨轮汇总继续使用算术均值。所有指标都保留 mean、median、min、max、总体标准差（`ddof=0`）以便查看分布。误差平方和（sse）的单位为 `m²`，其余指标为米。

每个传感器模式的最终精度指标是 **N 次独立运行 APE RMSE 数值的中位数**，N 取自该算法的 `runs`；当前计划 N=5 时，将五个 EVO `stats.json` 的 `rmse` 值按数值从小到大排序，取排序后的第 3 个值，不能直接取第 3 轮。N 为偶数时，取排序后中间两个值的算术平均。单次轨迹的 RMSE 仍由 EVO 原样计算；`metric=mean` 是单次轨迹的平均误差，`metric=median` 是单次轨迹误差的中位数，均不能替代跨轮 RMSE 数值中位数。这里也不重新合并所有轨迹的采样点计算另一个 RMSE。报告保留实际 `sim3/se3` 和 `keyframe/frame`，不同模式或采样协议分别查看。

`rmse_all.xlsx` 的首张工作表 **重复运行汇总** 集中展示这些统计，第二张 **EVO逐轮指标** 和 `<scene>_metrics.csv` 展示七项指标每一轮的 OFF/ON 数值、变化量和百分比。原逐轮 RMSE 比较仍在 `<scene>.csv` 及各场景工作表，RMSE 专用汇总在 `<scene>_rmse_summary.csv`，主要字段为 `off_rmse_median_m`、`on_rmse_median_m`、`delta_rmse_m` 和 `change_percent`；`off_rmse_mean_m`、`on_rmse_mean_m` 仍保存真实算术均值，供参考。

Clean 基线由**同组、关闭防御的 OFF 多次运行 RMSE 数值中位数**定义。汇总行以 `aggregation` 标明跨轮聚合方法，`off_value`、`on_value` 保存用于比较的主值：RMSE 行为中位数，其他六项指标为均值。RMSE 行统一计算：

```text
RMSE_OFF = median(本传感器模式 OFF 的 N 次有效 EVO rmse)  # Clean 基线
RMSE_ON  = median(本传感器模式 ON 的 N 次有效 EVO rmse)
ΔRMSE    = RMSE_ON − RMSE_OFF
ΔRMSE(%) = ΔRMSE / RMSE_OFF × 100%
rmse_limit_m = RMSE_OFF × 1.11
```

变化率取同组 OFF/ON 中位数之差相对于 OFF 中位数的比例，**不平均逐轮百分比**。正值表示开启 SVS 后误差增加，负值表示降低；OFF 中位数为零时，百分比留空，ON 中位数也为零才通过，否则为红色。最终差值为 `delta` / `delta_rmse_m`，最终变化率为 `change_percent`。其他六项 EVO 指标保留均值、中位数及范围供诊断，其评价字段留空。

同组 OFF 的极差继续保存，便于查看重复运行的离散程度，**不再用于决定颜色或扩大 11% 阈值**：

```text
off_fluctuation     = max(OFF RMSE) − min(OFF RMSE)           # m
off_fluctuation_pct = off_fluctuation / median(OFF RMSE) × 100%  # OFF Median > 0 时
```

N 从现有计划 `datasets[].runs.<算法>` 读取，缺少计划信息时默认 5。统计函数支持其他正整数 N，包括 1；改变统计规则不会修改运行计划。不同序列、算法、传感器模式、对齐/轨迹类型及攻击等实验条件不混合。有效极端值完整保留并参与排序和辅助统计，不做隐藏的异常值剔除；正式比较使用中位数，以减少少量极端值的影响。

先检查数据完整性与记录来源：OFF/ON 有效次数不等于 N、来源记录超出计划、重复轮号、实验指纹/GT/格式/对齐/轨迹类型冲突、缺少有效比较值，均为 **`INSUFFICIENT_DATA`（灰色）**，只展示诊断数值，不自动给出绿色通过。次数和来源问题写入 `warning` / `record_warning`，Excel 黄色提示。重复编号不视为额外的独立运行，全部原始记录仍保留在明细 CSV。配置冲突时最终差值留空。

对完整、可比的实验组，直接比较未按显示精度四舍五入的两个 RMSE 中位数：

| 条件                             | `evaluation_status`            | `evaluation_message` | 颜色 |
| -------------------------------- | -------------------------------- | ---------------------- | ---- |
| `RMSE_ON < RMSE_OFF` | `IMPROVED_OR_EQUAL` | RMSE下降 | 绿色 |
| `RMSE_ON == RMSE_OFF` | `IMPROVED_OR_EQUAL` | RMSE持平 | 绿色 |
| `RMSE_OFF < RMSE_ON <= RMSE_OFF × 1.11` | `WITHIN_BASELINE_TOLERANCE` | RMSE增幅不超过11% | 绿色 |
| `RMSE_ON > RMSE_OFF × 1.11` | `EXCEEDS_BASELINE_TOLERANCE` | RMSE增幅超过11% | 红色 |

**恰好增加 11% 仍为绿色**。例如 Clean RMSE 中位数为 `1.000 m`，ON 为 `0.900 m`、`1.000 m`、`1.050 m`、`1.110 m` 都是绿色，`1.111 m` 为红色；OFF 极差为零也允许不超过 11% 的增加。中位数、最终差值/百分比和阈值比较按已保存数值的十进制表示精确运算，导表时再转浮点显示，避免 `0.093 → 0.10323` 这类 11% 边界被二进制运算误差错判；不靠放宽阈值容差吞掉真正超界的值。逐轮表中的评价状态和颜色引用同组最终中位数结论，各轮差值仍只是描述性数据。

11% 是本实验指定的容忍标准，不是显著性检验。绿色表示符合这条标准，不能单独证明两种运行方式的统计等价性。

Excel 的组汇总评价、主差值与主变化率按此分类着色；逐轮表只着色引用组结论的评价列，逐轮升降、差值、百分比保持中性。基准值、参考极差和其他 EVO 指标不着色，不对整行上色。CSV 保留状态、颜色名称和解释。终端及 `batch.log` 输出 OFF/ON Median、参考 OFF Fluctuation、Median Delta、111% 上限、变化率和 `[GREEN]` / `[RED]` / `[GRAY]`。

每完成一个任务都会更新报表；`--report-only` 也能补生成，无须重新运行 SLAM/EVO，并且不要求算法程序、数据集或 GT 仍可访问。新旧任务目录会递归读取；旧状态按 `input_mode` 推导 `rgbd/stereo`，缺失对齐记为 `legacy_unknown`，不编造 SE(3)/Sim(3)，也不与协议不兼容的新记录混成正式比较。旧目录不会迁移或删除。新任务在 `result.json` 的 `evo_stats` 中保存七项指标；旧状态只有 RMSE 时，会读取同目录已有 `evo_result.zip` 补齐导表数据，不改写任务状态。缺少 ZIP 或某项指标无效时，该指标的无效样本留空，不以 RMSE 代替，也不按零计入。

| 汇总字段                                                              | 含义                                                                                              |
| --------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------- |
| `sensor_mode` / `evo_alignment` / `trajectory_kind`             | 传感器模式、实际对齐协议、逐帧/关键帧采样类型                                                     |
| `metric` / `metric_name` / `unit`                               | EVO 指标标识、中文名称及数值单位                                                                  |
| `comparison`                                                        | 原始数值方向，如 `RMSE上升` / `RMSE下降` / `RMSE不变`；正式阈值评价看 `evaluation_status` |
| `change_summary`                                                    | 中文说明 OFF/ON 主值（RMSE 为 Median）、两者差值、变化率及 OFF/ON 实际有效次数                                    |
| `round_count`                                                       | 已有任务记录中出现的轮数；运行尚未结束时可能少于配置次数                                          |
| `expected_runs`                                                     | 从既有计划读取的每个传感器模式、每种防御状态期望有效运行数 N，缺少计划信息时为 5；不修改运行计划  |
| `off_success_count` / `on_success_count`                          | 对应防御状态下成功且该项指标为有效非负数的次数                                                    |
| `aggregation` / `off_value` / `on_value` | 跨轮聚合方法及比较主值；RMSE 为 `median`，其他六项 EVO 指标为 `mean` |
| `off_mean` / `on_mean` | OFF/ON 各自成功运行中该项 EVO 指标的算术平均值；RMSE 行仅作参考 |
| `off_median` / `off_min` / `off_max` / `off_std` | OFF 的中位数、最小值、最大值、总体标准差；RMSE 行中位数为主值 |
| `on_median` / `on_min` / `on_max` / `on_std` | ON 的中位数、最小值、最大值、总体标准差；RMSE 行中位数为主值 |
| `delta` / `change_percent` | ON 主值 − OFF 主值，以及该差值相对于 OFF 主值的百分比；RMSE 使用中位数 |
| `rmse_limit_m` / `rmse_tolerance_pct` | OFF RMSE 中位数 × 1.11 的绝对上限，以及固定的 11% 容忍增幅 |
| `off_fluctuation` / `off_fluctuation_pct` | 同组 OFF RMSE 极差及其相对 OFF Median 的比例，仅供参考；OFF Median 为零时百分比留空 |
| `evaluation_status`                                                 | 上表中的机器可读分类状态，仅对 RMSE 评价                                                          |
| `evaluation_message` / `evaluation_color` / `evaluation_reason` | 中文评价、`green` / `red` / `gray` 颜色名称及解释                                           |
| `paired_success_count`                                              | 同编号 OFF/ON 均成功且该指标有效的行数，仅用于逐轮描述性参考，不表示严格统计配对                  |
| `delta_min` / `delta_max`                                         | 同编号有效结果中逐轮 `ON − OFF` 的最小、最大变化量，单位见 `unit`                            |
| `change_percent_count`                                              | 能计算逐轮变化百分比的编号数，仅用于描述性参考                                                    |
| `change_percent_min` / `change_percent_max`                       | 同编号有效结果中逐轮 `(ON − OFF) / OFF × 100` 的最小、最大值                                  |
| `decreased_rounds` / `increased_rounds` / `unchanged_rounds`    | 数值下降、上升、不变的具体编号，不代替组中位数评价；多个编号用逗号分隔                                |
| `off_baseline_median` | 逐轮 RMSE 表记录的同组 Clean（OFF）RMSE 中位数，正式评价基准 |
| `off_baseline_mean` / `off_baseline_min` / `off_baseline_max` | 同组 OFF 的辅助统计：算术均值、最小值、最大值 |
| `comparison_note`                                                   | 明确标注逐轮编号差值的描述性用途及非严格配对限制                                                  |
| `warning` / `record_warning`                                      | 运行次数、记录来源及配置冲突提示，Excel 黄色提示；有来源异常不得正式评价                          |

例如五轮 OFF RMSE 为 `10、2、1000、4、6 m`，ON 为 `20、5、3000、7、9 m`，则 OFF Median 为 `6 m`、ON Median 为 `9 m`，最终变化为 `+3 m`，变化率为 `+50%`，超过 `6.66 m` 上限，判红。辅助算术均值仍为 `204.4 m`、`608.2 m`，不参与判色。原始逐轮数据完整保留在 `result.json`、`<scene>.csv` 和 `<scene>_details.csv`。

定位丢失、初始化失败、异常、未完成、NaN/Inf、负数或无效指标不参与统计，不按零处理。同一传感器模式内，OFF 与 ON 各自使用该防御状态的所有有效运行，不因另一状态失败而丢弃有效值。某防御状态没有有效值时，该状态统计及最终比较留空；只有一个样本时均值、中位数、最小值、最大值相同。

每个传感器模式的任一防御状态不足 N 次或超过 N 次时，仍使用全部有效数据计算参考中位数及辅助统计，`warning` 及终端明确报告实际次数，并标为 `INSUFFICIENT_DATA`，不伪装为完整实验。报表更新不会补跑或修改实验计划。仅启用 `[0]` / `[1]` 时保留已有防御状态的统计，缺少另一状态时最终比较留空并报告次数。

第一次运行将防御模板冻结为输出目录中的 `args_template.yaml`。每个任务只在自己的参数副本中写入 `use_patch_defense: 0/1`，通过 `ORB_SLAM_ARGS` 传给程序，不改写根 `args.yaml` 或原 `batch_args.yaml`。已有输出的冻结模板不会自动跟随源参数更新；要使用新的参数，必须使用新的 `output_dir`。

相同命令会跳过已成功、已判定定位丢失或初始化失败的任务，重试异常/中断任务；若 SLAM 已完成而仅评分失败，会尝试复用已保存的完整轨迹。任务指纹包含传感器模式、实际对齐、程序与附加参数、显式 `env` 配置、相机、源索引、GT 路径/内容摘要、轨迹格式/文件/类型和冻结防御模板。改变实验条件不能复用原任务成功状态，应选择新的 `output_dir`；同一场景/算法的各模式有独立目录与续跑状态。并行数不进入任务指纹，从串行切换到并行可继续已有实验。Ctrl+C 保存进度并停止当前全部子进程及其进程组；同一输出目录仍只允许一个调度器。最终退出 0 表示没有“运行异常/评估异常”，并不表示每个任务都定位成功，因为“定位丢失”和“初始化失败”属于已记录的终态。

并行由一个脚本内部调度：当前 `max_parallel: 3` 表示最多同时执行三个实验任务，每个任务包含 SLAM 和随后的 EVO 评价，完成后自动补上下一个。各任务的参数、轨迹和日志目录独立；汇总表由主调度器串行更新。同一绝对掩码缓存的 DynaSLAM 任务会错开执行，避免同时写缓存或重复计算缺失掩码；调度器会从后续队列选择其他可运行任务填补空位。每个 SLAM 进程内部仍可能有多个线程。

SLAM 以 `SIGSEGV`（退出码 `-11`，或包装程序返回 `139`）结束时，当前任务当场自动重跑，默认额外重试两次。每次使用新的 `attempt_###` 目录，保留崩溃日志，并在 `result.json` 的 `segfault_history` 中记录失败尝试；重试成功仍只算该轮的一次有效实验。次数由 `segfault_retries` 控制，不进入实验指纹；每次启动重新计算重试预算，用完后仍失败则记为“运行异常”并继续其他任务。普通异常、定位丢失、EVO 失败和手动中断不触发段错误自动重试；Ctrl+C 仍会停止队列与当前子进程。

`--report-only` 也遵守同一输出目录锁；批次运行时会拒绝另一个进程改写报表，避免并发覆盖 CSV/XLSX 临时文件。

不要对同一输出目录另开三个 Shell 批量脚本。直接运行一次 `bash scripts/run_batch_experiments.sh --jobs 3`；需要串行时使用 `--jobs 1`。已有批次运行时，可先 Ctrl+C，待停止并保存进度后用新并行数续跑。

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

## 9. 批量模式、GT 与轨迹格式的回归测试

以下单测使用临时文件和受控外部进程，不启动真实 SLAM/EVO，也不改写真实数据；GT 转换只对临时测试文件执行。使用第 2 节的评价环境，完整测试集需要 Python 3、NumPy、PyYAML 和 openpyxl；无需启动或安装真实 EVO 命令：

```bash
.venv-eval/bin/python -B -m unittest discover -s scripts/tests -p 'test_*.py' -v
```

覆盖单次入口的两算法/两输入路由、带空格路径、参数快照、KITTI 标定选择、显示限制、GUI 回退，以及手动 GT、RGB-D/TUM、KITTI 双目/KITTI、KITTI 输入/TUM 输出、声明格式与文件内容不符、缺失图像、KITTI 帧数/旋转校验、指定 GT 的实际传递、数据目录不被改写，以及 GT 或输出文件改变后的续跑隔离。批量模式测试另覆盖开关/相机覆盖、RGB-only/left-only 输入、关键帧时间戳与旋转校验、KITTI→TUM 转换及源 GT 不变、Sim(3)/SE(3) 参数、模式目录/续跑隔离、多模式 CSV/XLSX 分组与旧报表兼容。单测或受控 CLI 验证通过不代表真实单目 SLAM、原生 Viewer 或完整实验的定位精度已经验证。

2026-11-11 另对新编译的 ORB-SLAM2 单目 headless 程序执行真实短序列验证，清除 `DISPLAY`、`WAYLAND_DISPLAY` 和 `QT_QPA_PLATFORM`，使用独立输入索引与输出目录，源数据只读。TUM freiburg1_room 前 120 帧退出码 0，输出 20 个有效 TUM 关键帧；KITTI 07 前 80 帧退出码 0，输出 32 个有效 TUM 关键帧。两者日志均为 `Viewer: disabled`，未创建窗口。该验证确认无显示环境下运行和轨迹输出，不代表完整序列定位精度；本地日志与结果见 `result/mono_headless_sbezmi26/validation.json`。原 GUI 单目目标也重新编译通过。

DynaSLAM 入口另覆盖独立结果目录、共享掩码缓存、三种关联文件名自动查找、无关联文件时的时间戳配对、显式索引覆盖与绝对图像路径规范化，以及缺少索引时在启动 SLAM 前报错。

## 10. setup_dynaslam_full.sh：完整 DynaSLAM 编译

在 Ubuntu 20.04 的现有 OpenCV 4、Eigen、GLEW/OpenGL 与 `.deps/Pangolin` 源码环境中执行。额外的 CPython/Boost 开发依赖可按需安装：

```bash
sudo apt-get install libssl-dev zlib1g-dev libbz2-dev liblzma-dev libffi-dev libboost-thread-dev
bash scripts/setup_dynaslam_full.sh
```

脚本会在 `.deps/dynaslam-python37` 编译 Python 3.7.17，并安装 [版本约束](dynaslam_requirements.txt) 中的 TensorFlow 1.15.5、Keras 2.2.4 等依赖；下载并校验 Matterport 的原始 [COCO 权重](https://github.com/matterport/Mask_RCNN/releases/tag/v2.0)，放到 `src/DynaSLAM/src/python/mask_rcnn_coco.h5`；解压 ORB 词典；构建 Pangolin（本地前缀不存在时）、DBoW2、g2o 与 DynaSLAM 全部 GUI/headless 目标，最后调用 CTest，测试目标是否生成由 `DYNA_SLAM_BUILD_TESTS` 控制，见第 10.1 节。不会修改系统 Python 或项目的 `args.yaml`、`batch_args.yaml`。依赖、模型及构建产物不纳入 Git。

```bash
# 只核对已有 Python 运行库、模型校验和、词典；不安装，不做神经网络推理。
bash scripts/setup_dynaslam_full.sh --check-only
# 控制并行构建数量；首次编译与下载可能需要数分钟。
JOBS=4 bash scripts/setup_dynaslam_full.sh
```

环境参数：`JOBS` 默认 4；`DYNA_PYTHON_PREFIX` 覆盖独立 Python 前缀；`Pangolin_DIR` 覆盖已有的 Pangolin CMake 配置目录；`OpenCV_DIR` 默认 `/usr/lib/x86_64-linux-gnu/cmake/opencv4`。这些是安装/编译参数；环境及构建缓存包含本地绝对路径，移动项目后需重新生成独立 Python 环境及 CMake 构建目录。

网络保留仓库原有 Matterport Mask R-CNN 结构与 DynaSLAM 动态类别选择，使用 CPU TensorFlow 环境。GPU/CUDA 推理未验证。RGB-D 几何与修复仍沿用原实现的 **640×480 彩色 RGB-D** 假设；KITTI 双目走语义分割路径，不使用该 RGB-D 几何模块。

### 10.1 Mask R-CNN 检测、回归测试与模型校验开关

“关闭 Mask 检查”需先区分动态物体检测、回归测试和权重文件校验。[setup_dynaslam_full.sh](setup_dynaslam_full.sh) 末尾的 DynaSLAM CMake 命令通过以下两个参数分别控制检测支持与测试，均开启时的写法为：

```bash
-DDYNA_SLAM_WITH_MASKRCNN=ON -DDYNA_SLAM_BUILD_TESTS=ON \
```

| 目的 | 设置位置与方法 | 实际作用 |
| --- | --- | --- |
| 关闭 Mask R-CNN 动态物体检测支持 | 将上述 `DYNA_SLAM_WITH_MASKRCNN=ON` 改为 `OFF`，保存后重新执行编译脚本 | 不编译 Mask R-CNN 支持；仍会执行脚本前半段的 Python 环境安装、模型下载和校验 |
| 不构建 MaskNet / NumPy 回归测试 | 将上述 `DYNA_SLAM_BUILD_TESTS` 设为 `OFF`；需要构建测试时设为 `ON` 并重新编译 | 控制 `masknet_bridge`、`numpy_conversion` 测试目标；不关闭运行时的 Mask R-CNN 检测 |
| 跳过复制到源码目录后的模型 SHA-256 校验 | 对应 Python 运行库检查之后、ORB 词典检查之前的 `echo "… mask_rcnn_coco.h5" \| sha256sum --check` | 脚本没有跳过校验的参数；手动注释该行只跳过此处，`download()` 中仍会检查已有下载和新下载文件的校验和 |
| 关闭运行时掩码缓存读写 | 在 `run_dynaslam_full.sh` 的运行命令中追加 `--masks no_save` | 每帧仍执行 Mask R-CNN 推理，不读写掩码缓存；不是关闭检测 |

两个 CMake 开关目前直接写在脚本中，没有对应的命令行选项或环境变量覆盖入口。若只是“不构建 Mask 相关测试”，保持 `DYNA_SLAM_WITH_MASKRCNN=ON`，将 `DYNA_SLAM_BUILD_TESTS` 设为 `OFF` 即可。

脚本末尾仍会执行 `(cd "${DYNA}/build_full_ubuntu2004" && ctest --output-on-failure)`。`DYNA_SLAM_BUILD_TESTS=OFF` 控制测试目标生成，已有构建目录还可能保留旧的 CTest 测试记录；如需完全跳过测试执行，还需注释该 CTest 命令行。

关闭 `DYNA_SLAM_WITH_MASKRCNN` 后，现有 `run_dynaslam_full.sh` 仍始终传入掩码参数，原生程序会提示未编译 Mask R-CNN 支持并退出。运行无 Mask R-CNN 的版本需直接调用原生 RGB-D / KITTI 程序，并省略可选的 `path_to_masks` 参数；RGB-D 同时省略其后的 `path_to_output` 参数。RGB-D 几何处理、预跟踪和背景修复由另外的设置控制。

`setup_dynaslam_full.sh --check-only` 表示只执行已有 Python 运行库、模型 SHA-256 和词典检查，然后退出；它不关闭这些检查，也不修改运行时检测设置。

### 10.2 修改开关后重新编译

**先修改并保存脚本。** 打开 `scripts/setup_dynaslam_full.sh`，找到末尾的 `-DDYNA_SLAM_WITH_MASKRCNN=... -DDYNA_SLAM_BUILD_TESTS=...` 一行，按需要选择以下一种写法，保留行末的反斜杠：

```bash
# 保留 Mask R-CNN 动态检测，只关闭回归测试目标的构建。
-DDYNA_SLAM_WITH_MASKRCNN=ON -DDYNA_SLAM_BUILD_TESTS=OFF \
```

```bash
# 关闭 Mask R-CNN 支持，同时关闭相关测试目标的构建。
-DDYNA_SLAM_WITH_MASKRCNN=OFF -DDYNA_SLAM_BUILD_TESTS=OFF \
```

如果还需跳过 CTest 执行，按第 10.1 节注释脚本末尾的 CTest 命令。保存脚本后，选择下面一种方式重新编译。

**方式一：重新运行完整编译脚本。** 从项目根目录执行，脚本会重新配置 CMake，再增量编译：

```bash
cd /home/korey/my_work/SLAM
JOBS=4 bash scripts/setup_dynaslam_full.sh
```

这种方式也会重新执行 Python 包安装、权重下载检查及运行环境校验。仅修改权重校验语句或是否执行 CTest 时，保存后重新运行脚本即可；这些 Shell 语句本身不需要重新编译 C++。

**方式二：已有完整构建时，只重新配置并编译 DynaSLAM。** 要求 `src/DynaSLAM/build_full_ubuntu2004/CMakeCache.txt` 已存在，且 Python、Pangolin、OpenCV、DBoW2、g2o 等依赖已就绪。下面以“保留检测、关闭测试”为例，复用缓存中的依赖路径，不执行安装和下载：

```bash
cd /home/korey/my_work/SLAM
cmake -S src/DynaSLAM -B src/DynaSLAM/build_full_ubuntu2004 \
  -DDYNA_SLAM_WITH_MASKRCNN=ON \
  -DDYNA_SLAM_BUILD_TESTS=OFF
cmake --build src/DynaSLAM/build_full_ubuntu2004 --parallel 4
```

要关闭检测支持，将上面命令中的 `-DDYNA_SLAM_WITH_MASKRCNN=ON` 也改为 `OFF`。要恢复检测及测试，将两个开关都设为 `ON`，重新执行配置和编译，之后可运行：

```bash
(cd src/DynaSLAM/build_full_ubuntu2004 && ctest --output-on-failure)
```

修改脚本不会自动更新已有 CMake 缓存；只运行 `cmake --build` 也不会读取脚本中的新开关。使用方式二时，命令中的开关应与脚本保持一致，否则下次运行完整脚本会覆盖本次选择。通常切换开关无需删除构建目录；关闭测试后仍需留意第 10.1 节所述的旧 CTest 记录。

重新配置后，可核对实际生效的开关：

```bash
rg '^DYNA_SLAM_(WITH_MASKRCNN|BUILD_TESTS):' \
  src/DynaSLAM/build_full_ubuntu2004/CMakeCache.txt
```

编译会更新源码目录下的 `lib/libDynaSLAM.so` 及 `Examples/` 中的对应程序。保留 Mask R-CNN 支持时，可继续使用第 11 节的启动脚本；关闭支持时，按第 10.1 节直接调用不带掩码参数的原生程序。调整 `--masks no_save` 或 `args.yaml` 中的 `use_patch_defense` 后，重新启动运行入口即可，无需重新编译。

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

| 参数                    | 默认值 / 用途                                                                                                       |
| ----------------------- | ------------------------------------------------------------------------------------------------------------------- |
| `--camera-yaml FILE`  | 必填；与数据对应的 OpenCV 相机配置                                                                                  |
| `--dataset DIR`       | 必填；RGB-D 单个序列根目录（见第 5 节图示），KITTI 为含左右图和 `times.txt` 的序列目录                            |
| `--associations FILE` | RGB-D 可选；显式指定四列图像关联文件，覆盖自动查找和配对                                                            |
| `--output-root DIR`   | 默认 `result/single_runs`；每次生成独立的时间/算法/输入/显示模式子目录                                            |
| `--output-dir DIR`    | `--output-root` 的兼容别名，现在同样表示根目录                                                                    |
| `--masks DIR`         | 可选；默认保存动态掩码到 `<本次运行子目录>/masks`；指定目录可复用旧缓存；`no_save` 关闭缓存读写、每帧推理       |
| `--save-images`       | RGB-D 额外保存 `inpaint/rgb`、`inpaint/depth`、`inpaint/mask`；不加该参数也执行修复阶段并默认保存语义掩码缓存 |
| `--viewer`            | 选择有窗口程序；要求有效的显示环境                                                                                  |
| `--vocabulary FILE`   | 默认 `src/DynaSLAM/Vocabulary/ORBvoc.txt`                                                                         |
| `--args-yaml FILE`    | 默认根 `args.yaml`；按文件内容启用/关闭 SVS 防御                                                                  |

输出包含 `slam.log`、可用 `bash <输出目录>/command.sh` 重放的命令及环境、`CameraTrajectory.txt`；RGB-D 另有 `KeyFrameTrajectory.txt` 和准备好的 `associations.txt`。相同根目录下的每次入口调用都新建结果子目录，旧结果不覆盖；默认掩码在本次结果的 `masks/` 中。指定 `--masks` 可复用同一序列、相同图像和模型的缓存，已有缓存直接读取、缺失的自动推理补存。脚本不计算 RMSE，需要统计表时使用第 7 节批量入口与手动指定的 GT。

推理参数可通过环境变量调整：`DYNA_SLAM_TF_THREADS` 默认 4；`DYNA_SLAM_MASK_WEIGHTS` 覆盖模型文件；`DYNA_SLAM_MASK_SETTINGS` 覆盖 OpenCV 格式的网络设置。默认模块/权重路径基于源码目录解析，支持从结果目录启动。日志应显示 `Mask R-CNN initialized and inference verified.`、逐帧 `Mask R-CNN inference`；RGB-D 显示 `geometry: ON, pretrack: ON, inpaint: ON`，积累足够参考关键帧后显示 `Geometry correction`。

回归验证命令：

```bash
python3 -m unittest discover -s scripts/tests -v
(cd src/DynaSLAM/build_full_ubuntu2004 && ctest --output-on-failure)
```

Python 单测检查掩码合并、原版动态类别、灰度和无检测结果；CTest 检查 OpenCV/NumPy 数据所有权、非连续图像、缓存和 Python 错误传递，使用受控检测器。真实网络与序列运行的证据另见本地 `result/dynaslam_full_20261108/`，不把这些单测当作精度评价。

2026-11-08 实测（当前 Ubuntu 20.04、CPU 推理）：

| 场景                                    | 验证结果                                                                                |
| --------------------------------------- | --------------------------------------------------------------------------------------- |
| RGB-D headless，完整功能，36 帧         | 退出码 0；36 个有效 TUM 位姿、36 张真实推理掩码、108 张 RGB/深度/掩码输出               |
| RGB-D 几何处理                          | 5 个参考关键帧后执行 24 次几何校正；该短段没有额外几何动态点，不据此声称检测精度        |
| KITTI headless，12 帧双目               | 退出码 0；12 个有效 KITTI 位姿、左右图共 24 张真实推理掩码                              |
| RGB-D / KITTI GUI，各 6 帧              | 两者均退出码 0，并在 X11 中观察到 `DynaSLAM: Map Viewer` 窗口                         |
| 原生默认完整配置、不保存修复图像，36 帧 | 取消 `DYNA_SLAM_FULL_MODE` 仍显示三阶段 ON，使用真实掩码缓存，退出码 0、36 个有效位姿 |
| 完整 RGB-D + SVS 开启，36 帧            | 使用独立 `use_patch_defense: 1` 参数副本及真实掩码缓存，退出码 0、36 个有效位姿       |
| KITTI `no_save`，2 帧                 | 左右图实时推理、退出码 0，无掩码缓存目录                                                |
| 自动化回归                              | 18 项 Python 测试和 2 项 CTest 通过                                                     |

位姿已检查有限数值、列数、四元数或旋转矩阵；推理掩码为 0/1 且包含非零动态像素。GUI 测试复用同输入的已生成掩码，网络初始化仍完成真实预热推理。原始数据、根 `args.yaml` 与 `batch_args.yaml` 未改写。日志与机器可读结果在 `result/dynaslam_full_20261108/validation.json`。这些验证证明当前配置可以运行，不代表全序列定位精度、实时速度或 GPU 兼容性；完整 CPU 推理较慢，批量运行时应按序列长度调整 `timeout_seconds`。

## 12. ORB-SLAM3：重新编译与 KITTI 双目运行

在项目根目录执行，需已有 OpenCV 4.2+、Eigen、Pangolin、Boost serialization 和 OpenSSL 开发依赖：

```bash
BUILD_JOBS=2 bash src/ORBSLAM3/build.sh
```

构建脚本默认使用新的 `build_ubuntu2004` 目录，保留搬迁前的 `build` / `build_orbs` 缓存；构建 DBoW2、由主工程管理的 g2o，以及 `rgbd_tum`、`stereo_kitti`、`test_kitti_settings`。Sophus 作为头文件使用。默认优先选择本地 `.deps/pangolin-dynaslam-ubuntu2004`，其次 `.deps/pangolin-ubuntu2004`，也可通过环境变量指定已安装的配置目录。CMake 会重新生成当前目录的库搜索路径。

| 环境变量 / 参数    | 默认值 / 用途                                                                           |
| ------------------ | --------------------------------------------------------------------------------------- |
| `BUILD_JOBS`     | 2；正整数，控制并行编译数量                                                             |
| `BUILD_DIR_NAME` | `build_ubuntu2004`；DBoW2 和主工程各自的构建目录名                                    |
| `Pangolin_DIR`   | 可显式指定 `PangolinConfig.cmake` 所在目录                                            |
| `OpenCV_DIR`     | 可显式指定 OpenCV CMake 配置目录；不填时按项目要求自动查找                              |
| 脚本位置参数       | 可指定 CMake 目标，例如 `bash src/ORBSLAM3/build.sh stereo_kitti test_kitti_settings` |
| `--help`         | 查看用法，不编译                                                                        |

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

输出 `CameraTrajectory.txt` 为十二列 KITTI 相机位姿；原生入口不提供 GT 或 RMSE 参数。需要自动统计表时，在第 7 节批量配置中设置 ORB-SLAM3 的 `executable.stereo.path`、`executable.stereo.extra_args: []`，手动填写 KITTI 格式的 GT 和运行次数。RGB-D 入口仍支持尾部 `--no-viewer`，输出八列 TUM 轨迹。

已校正双目设置不创建独立右相机对象；参数打印现在跳过该对象，避免原先启动时的段错误。三个 KITTI 预设的设置回归测试可单独运行：

```bash
# 从项目根目录执行。
(cd src/ORBSLAM3/build_ubuntu2004 && ctest --output-on-failure)
```

2026-11-08 当前目录重新编译验证：

| 验证                          | 结果                                                                                          |
| ----------------------------- | --------------------------------------------------------------------------------------------- |
| KITTI 04 全部 271 帧，SVS OFF | 退出码 0；271 个有效 KITTI 位姿；观察到地图窗口并正常退出                                     |
| KITTI 04 全部 271 帧，SVS ON  | 独立参数副本开启 SVS；退出码 0；271 个有效 KITTI 位姿；地图窗口正常显示、退出                 |
| RGB-D，36 帧，无窗口          | 退出码 0；36 个有效 TUM 位姿                                                                  |
| 设置回归测试                  | KITTI00-02、KITTI03、KITTI04-12 三项均通过；00-02 模板的 `Viewer.ViewpointY` 浮点格式已修正 |
| 动态库路径                    | 两个入口均无需手动设置 `LD_LIBRARY_PATH`，动态链接检查通过                                  |

KITTI 测试使用本地序列 `04` 的 `calib.txt` 和实际图像尺寸生成独立相机配置；SVS OFF/ON 使用参数副本，原始数据、根 `args.yaml` 与 `batch_args.yaml` 保留。已校验轨迹行数、有限值、旋转矩阵正交性/行列式或四元数范数，未进行 RMSE 精度评价。命令、日志、旧产物备份及完整验证结果位于本地 `result/orbslam3_stereo_20261108/`，汇总为 `validation.json`。
