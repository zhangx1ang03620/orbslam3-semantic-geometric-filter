# 单目 ORB-SLAM3 中的语义–几何两级动态特征过滤

英文版见 [README.md](README.md)（以英文版为准）。

![机器人相机与建图](docs/assets/mapping.gif)

[演示视频](README.md#demonstration)（55 秒，约 2 倍速）

## 做了什么
在 ORB-SLAM3（单目）里加入动态特征过滤，用 C++ 实现，四种配置：不过滤（C1）、仅语义（C2）、仅几何（C3）、语义加几何复核（C4）。
在 TUM RGB-D 两条行走序列和实车 12 段录像（240 次运行）上做消融实验。

## 结论
| 说法 | 结果 |
|---|---|
| 语义过滤改善动态场景定位 | 公开 walking 序列上支持；实车上看不出差别 |
| C4 比 C2 更准 | 不支持，两者持平 |
| C4 能保住 C2 会删掉的静止可移动物体 | 支持：静止椅子三段录像保留 83–85% 的掩码内特征 |
| 只用几何就够 | 不支持：在 walking_halfsphere 上跟踪断开 |

实车没有外部真值，用回到起点标记的位置差衡量，局限见英文版。

## 快速开始
```bash
scripts/setup/build_orbslam3.sh
```
```bash
python3 scripts/eval/reproduce_car.py
```
第一条从干净源码编译并运行单元测试，第二条用仓库内的原始日志复现全部实车结果表。
