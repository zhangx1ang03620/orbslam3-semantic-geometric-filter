# Semantic–Geometric Dynamic Feature Filtering in Monocular ORB-SLAM3

[![English](https://img.shields.io/badge/English-current-2ea44f?style=for-the-badge)](README.md) [![中文](https://img.shields.io/badge/%E4%B8%AD%E6%96%87-%E5%88%87%E6%8D%A2-lightgrey?style=for-the-badge)](README.zh-CN.md)

Adapting the two-stage idea of DynaSLAM (semantic masks, then a geometric check) to monocular ORB-SLAM3,
and testing on public sequences and on a small wheeled robot what each stage contributes.

![license](https://img.shields.io/badge/license-GPL--3.0-blue) ![slam](https://img.shields.io/badge/SLAM-ORB--SLAM3-informational) ![cpp](https://img.shields.io/badge/C%2B%2B-17-informational) ![python](https://img.shields.io/badge/python-3.10%2B-informational)

![Mapping with the robot camera](docs/assets/mapping.gif)

*Left: the robot's camera. Right: the sparse map and camera path that ORB-SLAM3 builds from it (static scene, S1_run3, processed offline).*

**Course project** · Machine Learning in Robotics, ITMO University
**Participants:** Xiang Zhang

## Demonstration

https://github.com/user-attachments/assets/231db46e-23c2-468b-a152-3bae8bbac3ce

Recording S4_run1, 55 s at about 2× real time: the camera view with the C2 and C4 filter decisions on the left,
the sparse map built with C4 growing on the right. Download: [`docs/demo/demo_S4_run1.mp4`](docs/demo/demo_S4_run1.mp4) (8.5 MB).

---

## Contents
[Demonstration](#demonstration) · [Problem](#problem) · [Method](#method) · [Results](#results) · [Maps](#sparse-maps) ·
[Installation](#installation) · [Usage](#running-and-usage) · [Artifacts](#data-and-artifacts) ·
[Layout](#repository-layout) · [Limitations](#limitations) · [References](#references)

## Problem

Feature-based SLAM assumes a static world. Features on a walking person corrupt the pose estimate.
Masking every object of a "movable" class fixes that, but also throws away objects that happen to stand
still, such as a parked car or an empty chair, and removes them from the map.

**Research question.** Does a geometric re-check on top of semantic masking keep the useful static
features, and does it improve localisation compared with semantic masking alone?

| id | configuration | rule |
|----|---------------|------|
| C1 | none | original ORB-SLAM3 |
| C2 | semantic | remove every feature inside an instance mask |
| C3 | geometry | no masks; remove features that violate the epipolar constraint |
| C4 | semantic + geometry | re-check masked features geometrically and keep the static ones |

## Method

![Pipeline on a real frame](docs/assets/pipeline.png)

The filter runs inside the monocular `Frame` constructor, after ORB extraction and before undistortion
([`src/dynfilter`](src/dynfilter)). It only removes features of the **current frame**; existing map points
are never deleted.

**Geometry.** For a static point seen in two views of a moving camera, its position `x` in the current
frame must lie on the epipolar line of its position `x'` in the reference frame: `xᵀ F x' = 0`.
The distance from `x` to the line `F x'` therefore measures how badly a point disagrees with the
camera's own motion.

**C4, step by step**
1. Track every keypoint back 3 frames with pyramidal Lucas–Kanade flow; keep tracks with forward–backward error ≤ 1 px.
2. Estimate the fundamental matrix `F` with RANSAC from tracked points **outside** all masks (at least 30 pairs).
3. A tracked masked point is *moving* if its epipolar distance exceeds 1 px.
4. An instance is *static* if it has at least 5 testable points and at most 40 % of them are moving.
5. Keep a masked point only if its instance is static, the point is tracked, and it is not moving.
6. If there is no reference frame or `F` cannot be estimated, fall back to C2.

Points outside the masks are never removed in C2 and C4. Parameters (`DYN_GAP=3`, `DYN_EPI_TH=1.0`,
`DYN_INST_RATIO=0.4`) were left at their initial values and **not tuned**.

**Relation to DynaSLAM.** DynaSLAM combines Mask R-CNN with multi-view geometry on ORB-SLAM2 and removes
a-priori dynamic objects. This project is an adaptation, not a reproduction: ORB-SLAM3, monocular input,
YOLO26-seg masks computed offline, an epipolar test, no background inpainting, and every masked class
(people included) is re-checked in C4.

## Results

### Public sequences (TUM RGB-D, monocular use)

![TUM results](docs/assets/results_tum.png)

| sequence | metric | C1 | C2 | C3 | C4 |
|---|---|---|---|---|---|
| fr3/walking_xyz | runs tracked end to end in one map | 1/5 | **9/10** | 3/5 | 4/5 |
| fr3/walking_halfsphere | ATE RMSE, cm, median of 5 | 2.33 | **1.87** | no full run | 1.98 |
| fr3/walking_halfsphere | tracking time, ms/frame (without segmentation) | 8.9 | 9.3 | 14.0 | 17.1 |

"End to end" means one map and at least 97 % of frames tracked (walking_xyz); a full run on
walking_halfsphere means one map and at least 95 %. Raw rows: [`results/tum/summary.csv`](results/tum/summary.csv).

### Robot recordings (12 sequences × 4 configurations × 5 runs = 240 runs)

There is no external ground truth on the robot. The metric is the **return-to-start error**: the robot
stops at a floor mark twice, and the distance between the two estimated positions is divided by the
estimated path length.

![Return error on the robot](docs/assets/results_car.png)

Where the C4 geometric check pays off is not accuracy but **what stays in the map**:

![Four configurations on the same recording](docs/assets/map_compare.png)

![Retention of masked features](docs/assets/results_retention.png)

![C2 against C4 on the same frames](docs/assets/filtering.gif)

*The static chair is removed completely by C2 and kept by C4; once it is pushed, most of its features
are removed. The planted foot of the person is momentarily still and is partly restored, a failure case.*

Full tables: [`docs/RESULTS_CAR.md`](docs/RESULTS_CAR.md).

### Conclusions

| statement | verdict |
|---|---|
| Semantic masking improves SLAM in dynamic scenes | **Supported** on both public walking sequences; **not visible** on the robot recordings |
| C4 is more accurate than C2 | **Not supported** (on par on public data and on the robot) |
| C4 keeps static movable objects that C2 deletes | **Supported**: C4 keeps 83–85 % of masked features with a static chair (three recordings) |
| C3 alone is sufficient | **Not supported**: it loses tracking on walking_halfsphere |

On the 11 robot recordings where the return error can be compared, the five-run ranges of C2 vs C1,
C4 vs C1 and C4 vs C2 never separate. C3 is lower than C1 on S4_run2 and S4_run3 only, and fails to give
a value in two of its five runs on each, so no claim is made. A possible explanation for the null result
is that moving objects cover few features in these recordings (about 6–9 % removed in S2) while the
unfiltered error is already around 1 % or less; this was not tested separately.

## Sparse maps

![Several views of one map](docs/assets/map_views.png)

![Sparse map](docs/assets/map_hero.png)

## Installation

### Where the experiments ran

| part | environment |
|---|---|
| SLAM and evaluation | Ubuntu 24.04.3 ARM64 in VMware on an Apple M4 host, 6 virtual cores, about 10 GB RAM, g++ 13.3, CMake 3.28, OpenCV 4.6, Eigen 3.4 |
| ORB-SLAM3 | commit `4452a3c`, plus [`patches/`](patches); Pangolin v0.9.4 |
| Masks | Google Colab, T4 GPU, `ultralytics==8.4.224` |
| Robot | Hiwonder TurboPi, Raspberry Pi 5 (16 GB), Debian 12 host, ROS 2 Humble in an Ubuntu 22.04 container, USB camera 640×480 |

SLAM runs **offline** on the recorded images; timing on the Raspberry Pi has not been measured.

### From scratch (Ubuntu 24.04)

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

The build script clones Pangolin and ORB-SLAM3, applies the patches, builds `mono_tum` and runs the
filter's unit tests (`ALL_TESTS_PASSED`). It was verified from a clean source checkout on the VM above
(with an existing Pangolin install). The package list has not been tested on a freshly installed system.

## Running and usage

All scripts use the workspace `$SLAM_WS` (default `~/slam_ws`); see [`data/README.md`](data/README.md).

**One public sequence, one configuration** (`base`, `sem`, `geo`, `semgeo`):

```bash
scripts/run/run_exp.sh semgeo rgbd_dataset_freiburg3_walking_xyz TUM3.yaml 1 ~/slam_ws/masks/yolo26m-seg/rgbd_dataset_freiburg3_walking_xyz
```

**Robot recordings, all four configurations, five runs each:**

```bash
CONFIGS="base sem geo semgeo" scripts/run/run_cfg.sh S3_run2 S3_run3
```

**The filter directly** (any TUM-layout sequence):

```bash
DYN_MODE=semantic_geometry DYN_MASK_DIR=<mask dir> SLAM_NO_VIEWER=1 LD_LIBRARY_PATH=~/slam_ws/install/lib ~/slam_ws/ORB_SLAM3/Examples/Monocular/mono_tum ~/slam_ws/ORB_SLAM3/Vocabulary/ORBvoc.txt config/car.yaml <sequence dir>
```

**Masks:** open [`notebooks/colab_car_masks.ipynb`](notebooks/colab_car_masks.ipynb) in Colab, or run
`python scripts/masks/gen_masks_car.py --input <zips> --output <dir>` after `pip install -r requirements-masks.txt`.

**Reproduce every robot table from the raw run logs** (no SLAM needed, about a minute):

```bash
python3 scripts/eval/reproduce_car.py
```

**Figures.** From the data in the repository:

```bash
cd scripts/viz && python3 fig_maps.py && python3 fig_results.py
```

The animations and the pipeline figure also need the recordings and feature dumps
(`DYN_DUMP_DIR`); see the docstrings of `anim.py` and `fig_pipeline.py`.

**Export a new sparse map:** `scripts/setup/build_map_export.sh`, then
`mono_map <vocabulary> <settings.yaml> <sequence dir>`.

**Recording on the robot:** tools in [`car/`](car). Set `CAR_HOST` and `CAR_KEY`, calibrate with
`car/calibrate.py` (the calibration used here is [`config/car.yaml`](config/car.yaml), RMS 0.22 px).
The recorder only subscribes to the camera topic and never commands the motors.

## Data and artifacts

| artifact | where |
|---|---|
| Raw per-run logs of the 240 robot runs | [`results/car/raw_runs.tar.xz`](results/car/raw_runs.tar.xz) |
| Per-run metrics, robot | [`results/car/`](results/car) |
| Per-run metrics, TUM | [`results/tum/summary.csv`](results/tum/summary.csv) |
| Exported sparse maps | [`results/maps/`](results/maps) |
| Robot recordings and masks | _cloud folder link to be added_ |
| Demonstration video | [`docs/demo/demo_S4_run1.mp4`](docs/demo/demo_S4_run1.mp4) |

## Repository layout

```
src/dynfilter/      C++ filter (header, source, unit tests)
src/map_export/     mono_tum variant that also writes the sparse map
patches/            changes to upstream ORB-SLAM3
config/             camera calibration and ORB settings of the robot
scripts/setup/      build scripts
scripts/run/        experiment runners
scripts/eval/       ATE and return-error evaluation, table generation, reproduction check
scripts/masks/      instance mask generation and validation
scripts/viz/        figures and animations
car/                recording tools for the robot and the host
notebooks/          Colab notebook for the masks
results/            metrics, raw logs, exported maps
docs/               result tables and figures
data/, models/      instructions only
```

Comments and console messages of some robot-side tools are in Chinese.

## Limitations

- No external ground truth on the robot; the return error checks one location only and includes the
  placement error of the robot on the mark.
- One indoor room, about 11 fps, dim light; moving objects occupy a small part of the view.
- Masks are computed offline; no end-to-end timing on the robot.
- Thresholds were not tuned; the sitting sequences of TUM fr3 have not been evaluated.
- Geometry misses motion along epipolar lines and momentarily still parts (a planted foot). With a
  standing camera the fundamental matrix is poorly defined.
- Old map points of an object that later moves stay in the map.
- ORB-SLAM3 runs in real time pacing, so runs vary and depend on machine load.

## References

1. C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel, J. D. Tardós. "ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual–Inertial, and Multimap SLAM." *IEEE Transactions on Robotics*, 37(6):1874–1890, 2021. [doi:10.1109/TRO.2021.3075644](https://doi.org/10.1109/TRO.2021.3075644)
2. B. Bescos, J. M. Fácil, J. Civera, J. Neira. "DynaSLAM: Tracking, Mapping, and Inpainting in Dynamic Scenes." *IEEE Robotics and Automation Letters*, 3(4):4076–4083, 2018. [doi:10.1109/LRA.2018.2860039](https://doi.org/10.1109/LRA.2018.2860039)
3. C. Yu et al. "DS-SLAM: A Semantic Visual SLAM towards Dynamic Environments." *IROS*, 2018, pp. 1168–1174. [doi:10.1109/IROS.2018.8593691](https://doi.org/10.1109/IROS.2018.8593691)
4. J. Sturm, N. Engelhard, F. Endres, W. Burgard, D. Cremers. "A Benchmark for the Evaluation of RGB-D SLAM Systems." *IROS*, 2012, pp. 573–580. [doi:10.1109/IROS.2012.6385773](https://doi.org/10.1109/IROS.2012.6385773)
5. Ultralytics YOLO. <https://github.com/ultralytics/ultralytics> (AGPL-3.0)

## License

GPL-3.0, following ORB-SLAM3 (see [`LICENSE`](LICENSE)). Third-party components keep their own licenses.
 
