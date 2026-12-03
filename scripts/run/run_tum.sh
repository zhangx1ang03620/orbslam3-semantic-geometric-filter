#!/bin/bash
# 排在实车批次后面跑一条 TUM fr3 序列的四种配置，每种 5 次。
# 用法：run_tum.sh <序列全名>   （压缩包在 datasets/，掩码在 masks/yolo26m-seg/）
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
W=${SLAM_WS:-$HOME/slam_ws}; seq=$1; D=$W/datasets/seq/$seq; M=$W/masks/yolo26m-seg/$seq
exec 9>"$W/batch.lock"; flock 9
unset DYN_DUMP_DIR DYN_DUMP_LIST DYN_GAP DYN_EPI_TH DYN_INST_RATIO DYN_DILATE
if [ ! -f "$D/groundtruth.txt" ]; then
  echo "$(date -Is) extract $seq"
  tar -xzf "$W/datasets/$seq.tgz" -C "$W/datasets/seq" "$seq/rgb" "$seq/rgb.txt" "$seq/groundtruth.txt" || { echo "TUM_DONE 解压失败"; exit 1; }
fi
total=0; miss=0
while read -r _ f; do total=$((total+1)); [ -f "$M/$(basename "$f")" ] || miss=$((miss+1)); done < <(grep -v "^#" "$D/rgb.txt")
echo "$(date -Is) frames=$total missing_masks=$miss"
[ $total -gt 0 ] && [ $miss -eq 0 ] || { echo "TUM_DONE 掩码不全"; exit 1; }
for n in 1 2 3 4 5; do
  for cfg in base sem geo semgeo; do
    "$HERE/run_exp.sh" $cfg "$seq" TUM3.yaml $n "$M"
  done
done
echo "$(date -Is) TUM_DONE $seq"
