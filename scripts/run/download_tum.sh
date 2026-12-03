#!/bin/bash
# 依次下载三条 TUM fr3 序列，断线续传；大小与服务器 content-length 一致才算完成。
mkdir -p "${SLAM_WS:-$HOME/slam_ws}/datasets" && cd "${SLAM_WS:-$HOME/slam_ws}/datasets" || exit 1
for pair in walking_halfsphere:639559931 sitting_xyz:775406859 sitting_halfsphere:651422497; do
  s=${pair%%:*}; want=${pair##*:}; f=rgbd_dataset_freiburg3_$s.tgz
  while [ "$(stat -c %s "$f" 2>/dev/null || echo 0)" -lt "$want" ]; do
    free=$(df --output=avail -B1 . | tail -1)
    [ "$free" -gt 1500000000 ] || { echo "磁盘空间不足，停止"; exit 1; }
    curl -sS -L -C - --connect-timeout 30 --speed-limit 1000 --speed-time 120 -o "$f" "https://cvg.cit.tum.de/rgbd/dataset/freiburg3/$f"
    sleep 5
  done
  if [ "$(stat -c %s "$f")" -eq "$want" ] && gzip -t "$f"; then echo "$(date -Is) OK $f"; else echo "$(date -Is) BAD $f"; fi
done
echo "$(date -Is) DOWNLOAD_DONE"
