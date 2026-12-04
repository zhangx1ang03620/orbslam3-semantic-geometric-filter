# 单目 ORB-SLAM3 中的语义–几何两级动态特征过滤

[![English](https://img.shields.io/badge/English-switch-lightgrey?style=for-the-badge)](README.md) [![中文](https://img.shields.io/badge/%E4%B8%AD%E6%96%87-%E5%BD%93%E5%89%8D-2ea44f?style=for-the-badge)](README.zh-CN.md)

把 DynaSLAM 的两级思路（先语义掩码，再几何检查）移植到单目 ORB-SLAM3，并在公开序列和一台小型轮式机器人上检验每一级各起什么作用。

![license](https://img.shields.io/badge/license-GPL--3.0-blue) ![slam](https://img.shields.io/badge/SLAM-ORB--SLAM3-informational) ![cpp](https://img.shields.io/badge/C%2B%2B-17-informational) ![python](https://img.shields.io/badge/python-3.10%2B-informational)

![机器人相机与建图](docs/assets/mapping.gif)

*左：机器人相机画面。右：ORB-SLAM3 由该画面建立的稀疏点云地图和相机轨迹（静态场景 S1_run3，离线处理）。*

**课程项目** · ITMO 大学 Machine Learning in Robotics
**参与者：** Xiang Zhang

## 演示视频

https://github.com/user-attachments/assets/231db46e-23c2-468b-a152-3bae8bbac3ce

录像 S4_run1，55 秒，约 2 倍速：左侧是相机画面上 C2 和 C4 的过滤判定，右侧是用 C4 建图时点云逐步增长。下载：[`docs/demo/demo_S4_run1.mp4`](docs/demo/demo_S4_run1.mp4)（8.5 MB）。

---

## 目录
[演示视频](#演示视频) · [研究问题](#研究问题) · [方法](#方法) · [结果](#结果) · [点云地图](#稀疏点云地图) ·
[安装](#安装) · [运行](#运行与使用) · [数据](#数据与产物) ·
[目录结构](#目录结构) · [局限](#局限) · [参考文献](#参考文献)

## 研究问题

基于特征点的 SLAM 假设环境是静止的，行走的人身上的特征点会干扰位姿估计。把所有“可移动”类别的物体整个掩掉可以解决这个问题，但也会丢掉恰好静止的物体（例如停着的车、空椅子），它们从地图里消失。

**问题：** 在语义掩码之上再做几何复核，能否保留有用的静态特征点？定位精度是否优于只用语义掩码？

| 编号 | 配置 | 规则 |
|----|---------------|------|
| C1 | 不过滤 | 原版 ORB-SLAM3 |
| C2 | 仅语义 | 删除实例掩码内的全部特征点 |
| C3 | 仅几何 | 不用掩码，删除违反对极约束的特征点 |
| C4 | 语义 + 几何 | 对掩码内的点做几何复核，保留静止的点 |

## 方法
 
![单帧真实数据上的处理流程](docs/assets/pipeline.png)

过滤器运行在单目 `Frame` 构造函数内部，位于 ORB 提取之后、去畸变之前（[`src/dynfilter`](src/dynfilter)）。它只删除**当前帧**的特征点，已有的地图点不会被删除。

**几何原理。** 静态点在运动相机的两个视角中，当前帧位置 `x` 应落在参考帧对应点 `x'` 的对极线上：`xᵀ F x' = 0`。`x` 到直线 `F x'` 的距离反映该点与相机自身运动的不一致程度。

**C4 的步骤**
1. 用金字塔 Lucas–Kanade 光流把每个特征点向前回溯 3 帧，保留前后向误差 ≤ 1 像素的轨迹。
2. 用掩码**外**成功跟踪的点做 RANSAC，估计基础矩阵 `F`（至少 30 对点）。
3. 掩码内已跟踪的点，若对极距离超过 1 像素，判为*运动*。
4. 某个实例至少有 5 个可检验点且运动点占比不超过 40 % 时，判为*静止*。
5. 只有当实例静止、该点被跟踪到且自身不运动时，才保留这个掩码内的点。
6. 没有参考帧或 `F` 估计失败时，退回 C2。

C2 和 C4 从不删除掩码外的点。参数（`DYN_GAP=3`、`DYN_EPI_TH=1.0`、`DYN_INST_RATIO=0.4`）沿用初始值，**没有调参**。

**与 DynaSLAM 的关系。** DynaSLAM 在 ORB-SLAM2 上结合 Mask R-CNN 与多视图几何，并删除先验动态物体。本项目是改编而非复现：基于 ORB-SLAM3、单目输入、离线计算 YOLO26-seg 掩码、使用对极检验、不做背景修复，且 C4 对所有掩码类别（包括人）都做复核。

## 结果

### 公开序列（TUM RGB-D，按单目使用）

![TUM 结果](docs/assets/results_tum.png)

| 序列 | 指标 | C1 | C2 | C3 | C4 |
|---|---|---|---|---|---|
| fr3/walking_xyz | 单张地图内完整跟踪的运行次数 | 1/5 | **9/10** | 3/5 | 4/5 |
| fr3/walking_halfsphere | ATE RMSE，厘米，5 次中位数 | 2.33 | **1.87** | 无完整运行 | 1.98 |
| fr3/walking_halfsphere | 跟踪耗时，毫秒/帧（不含分割） | 8.9 | 9.3 | 14.0 | 17.1 |

“完整跟踪”在 walking_xyz 上指只有一张地图且至少 97 % 的帧被跟踪；在 walking_halfsphere 上指一张地图且至少 95 %。原始数据：[`results/tum/summary.csv`](results/tum/summary.csv)。

### 实车录像（12 段 × 4 种配置 × 每种 5 次 = 240 次运行）

实车没有外部真值。指标是**回到起点误差**：机器人两次停在地面标记处，用两次估计位置的距离除以估计的路径长度。

![实车回到起点误差](docs/assets/results_car.png)

C4 几何复核的收益不在精度，而在**地图里保留了什么**：

![同一段录像的四种配置](docs/assets/map_compare.png)

![掩码内特征点保留率](docs/assets/results_retention.png)

![相同帧上 C2 与 C4 对比](docs/assets/filtering.gif)

*静止的椅子被 C2 全部删除、被 C4 保留；椅子被推动后，它的大部分特征点被删除。人踩稳的那只脚瞬时静止，部分点被恢复，这是一个失败情形。*

完整表格（英文）：[`docs/RESULTS_CAR.md`](docs/RESULTS_CAR.md)。

### 结论

| 说法 | 结论 |
|---|---|
| 语义过滤改善动态场景下的 SLAM | 两条公开行走序列上**支持**；实车录像上**看不出差别** |
| C4 比 C2 更准 | **不支持**（公开数据和实车上都持平） |
| C4 能保留 C2 会删掉的静止可移动物体 | **支持**：静止椅子的三段录像中，C4 保留 83–85 % 的掩码内特征点 |
| 只用几何（C3）就足够 | **不支持**：在 walking_halfsphere 上跟踪中断 |

在回到起点误差可以比较的 11 段实车录像上，C2 对 C1、C4 对 C1、C4 对 C2 的 5 次运行取值范围从未分开。只有在 S4_run2 和 S4_run3 上 C3 低于 C1，但这两段上 C3 的 5 次运行各有 2 次算不出数值，因此不下结论。实车上没有看到差异，一个可能的解释是：这些录像里运动物体覆盖的特征点很少（S2 中删除约 6–9 %），而不过滤时的误差本来就在 1 % 左右或更低；这一点没有单独验证。

## 稀疏点云地图

![同一张地图的多个视角](docs/assets/map_views.png)

![稀疏点云地图](docs/assets/map_hero.png)

## 安装

### 实验运行环境

| 部分 | 环境 |
|---|---|
| SLAM 与评估 | Apple M4 主机上 VMware 中的 Ubuntu 24.04.3 ARM64，6 个虚拟核心，约 10 GB 内存，g++ 13.3，CMake 3.28，OpenCV 4.6，Eigen 3.4 |
| ORB-SLAM3 | 提交 `4452a3c` 加 [`patches/`](patches)；Pangolin v0.9.4 |
| 掩码 | Google Colab，T4 GPU，`ultralytics==8.4.224` |
| 机器人 | Hiwonder TurboPi，Raspberry Pi 5（16 GB），宿主系统 Debian 12，Ubuntu 22.04 容器内 ROS 2 Humble，USB 相机 640×480 |

SLAM 在录好的图像上**离线**运行，没有测量树莓派上的耗时。

### 从零安装（Ubuntu 24.04）

```bash
sudo apt update
sudo apt install -y build-essential cmake git pkg-config libopencv-dev libeigen3-dev libepoxy-dev libgl1-mesa-dev libglew-dev libboost-serialization-dev libssl-dev python3-numpy python3-venv
```

```bash
git clone https://github.com/zhangx1ang03620/orbslam3-semantic-geometric-filter.git && cd orbslam3-semantic-geometric-filter
python3 -m venv .venv && . .venv/bin/activate && pip install -r requirements.txt
```

```bash
scripts/setup/build_orbslam3.sh
```

编译脚本会克隆 Pangolin 和 ORB-SLAM3、打补丁、编译 `mono_tum`，并运行过滤器的单元测试（输出 `ALL_TESTS_PASSED`）。它在上述虚拟机上用干净的源码验证过（沿用已安装的 Pangolin）。依赖包列表没有在全新安装的系统上测试。

## 运行与使用

所有脚本使用工作目录 `$SLAM_WS`（默认 `~/slam_ws`），见 [`data/README.md`](data/README.md)。

**单条公开序列、单种配置**（`base`、`sem`、`geo`、`semgeo`）：

```bash
scripts/run/run_exp.sh semgeo rgbd_dataset_freiburg3_walking_xyz TUM3.yaml 1 ~/slam_ws/masks/yolo26m-seg/rgbd_dataset_freiburg3_walking_xyz
```

**实车录像，四种配置，每种 5 次：**

```bash
CONFIGS="base sem geo semgeo" scripts/run/run_cfg.sh S3_run2 S3_run3
```

**直接运行过滤器**（任意 TUM 格式序列）：

```bash
DYN_MODE=semantic_geometry DYN_MASK_DIR=<mask dir> SLAM_NO_VIEWER=1 LD_LIBRARY_PATH=~/slam_ws/install/lib ~/slam_ws/ORB_SLAM3/Examples/Monocular/mono_tum ~/slam_ws/ORB_SLAM3/Vocabulary/ORBvoc.txt config/car.yaml <sequence dir>
```

**生成掩码：** 在 Colab 中打开 [`notebooks/colab_car_masks.ipynb`](notebooks/colab_car_masks.ipynb)，或先 `pip install -r requirements-masks.txt`，再运行 `python scripts/masks/gen_masks_car.py --input <zips> --output <dir>`。

**用原始运行日志复现全部实车表格**（不需要运行 SLAM，约一分钟）：

```bash
python3 scripts/eval/reproduce_car.py
```

**画图**（使用仓库内的数据）：

```bash
cd scripts/viz && python3 fig_maps.py && python3 fig_results.py
```

动图和流程图还需要原始录像和特征导出文件（`DYN_DUMP_DIR`），见 `anim.py` 和 `fig_pipeline.py` 的说明。

**导出新的稀疏地图：** 先运行 `scripts/setup/build_map_export.sh`，再运行 `mono_map <vocabulary> <settings.yaml> <sequence dir>`。

**在机器人上录制：** 工具在 [`car/`](car)。设置 `CAR_HOST` 和 `CAR_KEY`，用 `car/calibrate.py` 标定（本项目使用的标定结果是 [`config/car.yaml`](config/car.yaml)，RMS 0.22 像素）。录制程序只订阅相机话题，不会控制电机。

## 数据与产物

| 内容 | 位置 |
|---|---|
| 240 次实车运行的原始日志 | [`results/car/raw_runs.tar.xz`](results/car/raw_runs.tar.xz) |
| 实车逐次指标 | [`results/car/`](results/car) |
| TUM 逐次指标 | [`results/tum/summary.csv`](results/tum/summary.csv) |
| 导出的稀疏地图 | [`results/maps/`](results/maps) |
| 实车录像与掩码 | _云盘链接待补充_ |
| 演示视频 | [`docs/demo/demo_S4_run1.mp4`](docs/demo/demo_S4_run1.mp4) |

## 目录结构

```
src/dynfilter/      C++ 过滤器（头文件、源码、单元测试）
src/map_export/     mono_tum 的变体，同时导出稀疏地图
patches/            对上游 ORB-SLAM3 的修改
config/             机器人相机标定与 ORB 参数
scripts/setup/      编译脚本
scripts/run/        实验运行脚本
scripts/eval/       ATE 与回到起点误差评估、制表、复现检查
scripts/masks/      实例掩码生成与校验
scripts/viz/        图和动画
car/                机器人端与电脑端的录制工具
notebooks/          生成掩码的 Colab 笔记本
results/            指标、原始日志、导出的地图
docs/               结果表和图
data/, models/      仅有说明文件
```

机器人端部分工具的注释和终端提示是中文。

## 局限

- 实车没有外部真值；回到起点误差只检验一个位置，并包含机器人摆放到标记上的误差。
- 只有一个室内房间，约 11 帧/秒，光线偏暗；运动物体只占画面一小部分。
- 掩码离线计算，没有实车端到端耗时。
- 阈值没有调过；TUM fr3 的 sitting 序列没有评估。
- 几何检验发现不了沿对极线方向的运动和瞬时静止的部位（踩稳的脚）。相机静止时基础矩阵估计不可靠。
- 物体后来移动了，之前建立的旧地图点仍留在地图里。
- ORB-SLAM3 按实时节奏运行，结果有波动，并受机器负载影响。

## 参考文献

1. C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel, J. D. Tardós. "ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual–Inertial, and Multimap SLAM." *IEEE Transactions on Robotics*, 37(6):1874–1890, 2021. [doi:10.1109/TRO.2021.3075644](https://doi.org/10.1109/TRO.2021.3075644)
2. B. Bescos, J. M. Fácil, J. Civera, J. Neira. "DynaSLAM: Tracking, Mapping, and Inpainting in Dynamic Scenes." *IEEE Robotics and Automation Letters*, 3(4):4076–4083, 2018. [doi:10.1109/LRA.2018.2860039](https://doi.org/10.1109/LRA.2018.2860039)
3. C. Yu et al. "DS-SLAM: A Semantic Visual SLAM towards Dynamic Environments." *IROS*, 2018, pp. 1168–1174. [doi:10.1109/IROS.2018.8593691](https://doi.org/10.1109/IROS.2018.8593691)
4. J. Sturm, N. Engelhard, F. Endres, W. Burgard, D. Cremers. "A Benchmark for the Evaluation of RGB-D SLAM Systems." *IROS*, 2012, pp. 573–580. [doi:10.1109/IROS.2012.6385773](https://doi.org/10.1109/IROS.2012.6385773)
5. Ultralytics YOLO. <https://github.com/ultralytics/ultralytics> (AGPL-3.0)

## 许可证

GPL-3.0，沿用 ORB-SLAM3（见 [`LICENSE`](LICENSE)）。第三方组件保留各自的许可证。
