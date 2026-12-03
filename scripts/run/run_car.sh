#!/bin/bash
# 在虚拟机里对一段实车录制跑四种过滤配置。
# 用法：run_car.sh <录制目录> <掩码目录> <相机配置yaml> [每种配置次数，默认 5]
# 结果在 ~/slam_ws/results_car/<录制名>/<配置>/run<N>/
set -u
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../.." && pwd)
W=${SLAM_WS:-$HOME/slam_ws}
O=$W/ORB_SLAM3
if [ $# -lt 3 ]; then echo "用法见脚本开头"; exit 2; fi
rec=$(realpath "$1"); masks=$(realpath "$2"); yaml=$(realpath "$3"); runs=${4:-5}
name=$(basename "$rec")
[ -f "$rec/rgb.txt" ] || { echo "$rec 里没有 rgb.txt"; exit 2; }
[ -f "$yaml" ] || { echo "找不到配置 $yaml"; exit 2; }
# 开跑前确认每一帧都有同名掩码
missing=0
while read -r _ f; do [ -f "$masks/$(basename "$f")" ] || missing=$((missing + 1)); done < <(tail -n +4 "$rec/rgb.txt")
[ $missing -eq 0 ] || { echo "掩码缺 $missing 张"; exit 2; }
out=$W/results_car/$name
[ -e "$out" ] && { echo "$out 已存在，先改名"; exit 2; }
mkdir -p "$out" && cp "$yaml" "$out/camera.yaml" && cp "$rec/rgb.txt" "$out/rgb.txt"
fail=0
for n in $(seq 1 "$runs"); do
  for pair in base:off sem:semantic geo:geometry semgeo:semantic_geometry; do
    cfg=${pair%%:*}; mode=${pair##*:}
    R=$out/$cfg/run$n; mkdir -p "$R"
    ( cd "$R" && DYN_MODE=$mode DYN_MASK_DIR=$masks LD_LIBRARY_PATH=$W/install/lib SLAM_NO_VIEWER=1 \
        timeout 900 "$O/Examples/Monocular/mono_tum" "$O/Vocabulary/ORBvoc.txt" "$yaml" "$rec" > log.txt 2>&1
      echo "exit=$?" > exit.txt )
    code=$(cut -d= -f2 "$R/exit.txt"); echo "$name $cfg run$n exit=$code"
    [ "$code" = 0 ] || fail=$((fail + 1))
  done
done
echo "完成，异常退出 $fail 次。结果在 $out"
