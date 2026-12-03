#!/bin/bash
# 现场同学在小车上录制用。用法：bash rec.sh <名字> [秒数，默认 50]
# 只订阅相机图像，不控制电机。
set -u
name=${1:-}
case $name in
  ""|*[!A-Za-z0-9_-]*) echo "用法：bash rec.sh S1_run1 [秒数]（名字只用字母、数字、下划线）"; exit 2 ;;
esac
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
cd "$(dirname "$0")" || exit 1
python3 record_tum.py --out "$PWD/$name" --seconds "${2:-50}" ${CAR_TOPIC:+--topic "$CAR_TOPIC"} || exit 1
echo "录完：$name"
df -h . | tail -1 | awk '{print "小车剩余空间：" $4}'
