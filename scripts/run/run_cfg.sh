#!/bin/bash
# 对多段实车录像只跑指定的配置，每种 5 次；结果目录结构与 run_car.sh 相同。
# 用法：CONFIGS="base geo" run_cfg.sh <录像名>...    （sem、semgeo 需要掩码）
# 用 flock 保证，同一时间只有一个批次在跑。已有结果的配置不会覆盖。
set -u
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../.." && pwd)
W=${SLAM_WS:-$HOME/slam_ws}; O=$W/ORB_SLAM3; M=$W/car_masks/masks/yolo26m-seg; yaml=$REPO/config/car.yaml
configs=${CONFIGS:?要指定 CONFIGS}; runs=${RUNS:-5}
mkdir -p "$W/results_car"; exec 9>"$W/batch.lock"; flock 9
unset DYN_DUMP_DIR DYN_DUMP_LIST DYN_GAP DYN_EPI_TH DYN_INST_RATIO DYN_DILATE
{ date -Is; echo "recordings: $*"; echo "configs: $configs; params: defaults"
  md5sum "$O/lib/libORB_SLAM3.so" "$O/Examples/Monocular/mono_tum" "$yaml"; } >> "$W/results_car/batch_info.txt"
fail=0
for name in "$@"; do
  rec=$W/car_data/$name; masks=$M/$name; out=$W/results_car/$name
  [ -f "$rec/rgb.txt" ] || { echo "$rec 里没有 rgb.txt"; fail=$((fail+1)); continue; }
  skip=0
  for cfg in $configs; do
    [ -e "$out/$cfg" ] && { echo "$out/$cfg 已存在，跳过 $name"; skip=1; }
    case $cfg in sem|semgeo)
      miss=0; while read -r _ f; do [ -f "$masks/$(basename "$f")" ] || miss=$((miss+1)); done < <(tail -n +4 "$rec/rgb.txt")
      [ $miss -eq 0 ] || { echo "$name 掩码缺 $miss 张，跳过"; skip=1; } ;;
    esac
  done
  [ $skip -eq 0 ] || { fail=$((fail+1)); continue; }
  mkdir -p "$out"; cp "$yaml" "$out/camera.yaml"; cp "$rec/rgb.txt" "$out/rgb.txt"
  echo "$(date -Is) start $name"
  for n in $(seq 1 "$runs"); do
    for cfg in $configs; do
      case $cfg in base) mode=off;; sem) mode=semantic;; geo) mode=geometry;; semgeo) mode=semantic_geometry;; *) echo "未知配置 $cfg"; exit 2;; esac
      R=$out/$cfg/run$n; mkdir -p "$R"
      ( cd "$R" && DYN_MODE=$mode DYN_MASK_DIR=$masks LD_LIBRARY_PATH=$W/install/lib SLAM_NO_VIEWER=1 \
          timeout 900 "$O/Examples/Monocular/mono_tum" "$O/Vocabulary/ORBvoc.txt" "$yaml" "$rec" > log.txt 2>&1
        echo "exit=$?" > exit.txt )
      code=$(cut -d= -f2 "$R/exit.txt"); echo "$name $cfg run$n exit=$code"
      [ "$code" = 0 ] || fail=$((fail+1))
    done
  done
  echo "$(date -Is) end $name"
done
echo "$(date -Is) BATCH_DONE 异常或跳过 $fail"
