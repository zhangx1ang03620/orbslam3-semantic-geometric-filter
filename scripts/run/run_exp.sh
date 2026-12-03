#!/bin/bash
# 运行一次单目实验并汇总一行结果。
# 用法：run_exp.sh <配置名> <序列名> <相机配置yaml> <第几次> [掩码目录]
#   配置名：base（不过滤）| sem（仅语义）| geo（仅几何）| semgeo（语义+几何复核）；sem、semgeo 必须给掩码目录
#   序列名：数据集全名，例如 rgbd_dataset_freiburg3_walking_xyz
# 结果在 ~/slam_ws/results/<序列>/<配置>/run<N>/，汇总行追加到 ~/slam_ws/results/summary.csv
set -u
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../.." && pwd)
W=${SLAM_WS:-$HOME/slam_ws}
O=$W/ORB_SLAM3
cfg=$1; seq=$2; yaml=$3; n=$4; masks=${5:-}
D=$W/datasets/seq/$seq
R=$W/results/$seq/$cfg/run$n

case $cfg in
  base) mode=off ;;
  sem)  mode=semantic ;;
  geo)  mode=geometry ;;
  semgeo) mode=semantic_geometry ;;
  *) echo "未知配置 $cfg"; exit 2 ;;
esac
if [[ $mode == semantic* ]] && [ ! -d "$masks" ]; then echo "需要掩码目录"; exit 2; fi
if [ -e "$R" ]; then echo "$R 已存在，换个次数或先处理掉"; exit 2; fi

mkdir -p "$R" && cd "$R" || exit 1
DYN_MODE=$mode DYN_MASK_DIR=$masks LD_LIBRARY_PATH=$W/install/lib SLAM_NO_VIEWER=1 \
  timeout 900 "$O/Examples/Monocular/mono_tum" "$O/Vocabulary/ORBvoc.txt" "$O/Examples/Monocular/$yaml" "$D" > log.txt 2>&1
echo "exit=$?" > exit.txt
python3 "$REPO/scripts/eval/summarize.py" "$cfg" "$seq" "$n" "$R" "$D/groundtruth.txt" | tee -a "$W/results/summary.csv"
