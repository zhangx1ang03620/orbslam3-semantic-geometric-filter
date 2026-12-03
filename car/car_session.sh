#!/bin/bash
# 在 Mac 上远程控制录制。只订阅相机，不控制电机。
#   car_session.sh check                     查看电量、空间、相机话题
#   car_session.sh setup                     把录制脚本传到小车容器
#   car_session.sh expo <100-1023|auto>      设置相机曝光（单位 0.1 毫秒）；小车重启后需重设
#   car_session.sh record <名字> <秒数>      开始录制（现场准备好后再运行）
#   car_session.sh fetch <名字>              取回到本机并打包 zip，核对帧数
#   car_session.sh remove <名字>             删除小车上的这段录制（只有本机核对通过后才允许）
# 环境变量：CAR_HOST（默认 pi@raspberrypi.local）、CAR_KEY（默认 ~/.ssh/id_ed25519）、CAR_LOCAL（默认 ~/car_recordings）
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
HOST=${CAR_HOST:-pi@raspberrypi.local}
LOCAL=${CAR_LOCAL:-$HOME/car_recordings}
SSH=(ssh -i "${CAR_KEY:-$HOME/.ssh/id_ed25519}" -o BatchMode=yes -o IdentitiesOnly=yes -o ConnectTimeout=8 "$HOST")
ENVS='source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; export ROS_DOMAIN_ID=0'
inside() { "${SSH[@]}" "docker exec -i -u ubuntu TurboPi bash -s"; }
check_name() { case ${1:-} in ""|*[!A-Za-z0-9_-]*) echo "名字只能用字母、数字、下划线、短横线"; exit 2 ;; esac; }
frames_local() { tail -n +4 "$LOCAL/$1/rgb.txt" | wc -l | tr -d ' '; }

case ${1:-} in
  check)
    "${SSH[@]}" 'df -h / | tail -1; vcgencmd get_throttled; docker ps --format "{{.Names}} {{.Status}}"'
    inside <<IN
$ENVS
timeout 15 ros2 topic echo --once /ros_robot_controller/battery </dev/null | head -2
timeout 20 ros2 topic list -t </dev/null | grep sensor_msgs/msg/Image
IN
    ;;
  setup)
    for f in record_tum.py rec.sh car_agent.py; do
      "${SSH[@]}" "docker exec -i -u ubuntu TurboPi bash -c 'mkdir -p /home/ubuntu/rec && cat > /home/ubuntu/rec/$f'" < "$HERE/$f"
    done
    echo "已传到容器 /home/ubuntu/rec/" ;;
  expo)
    v=${2:?需要曝光值或 auto}
    if [ "$v" = auto ]; then set_cmd="v4l2-ctl -d /dev/video0 -c auto_exposure=3"
    elif [[ $v =~ ^[0-9]+$ ]] && [ "$v" -ge 100 ] && [ "$v" -le 1023 ]; then
      set_cmd="v4l2-ctl -d /dev/video0 -c auto_exposure=1 && v4l2-ctl -d /dev/video0 -c exposure_time_absolute=$v"
    else echo "曝光值应为 100-1023 或 auto"; exit 2; fi
    "${SSH[@]}" "$set_cmd && v4l2-ctl -d /dev/video0 -C auto_exposure,exposure_time_absolute" ;;
  record)
    check_name "${2:-}"; secs=${3:?需要秒数}
    inside <<IN
$ENVS
cd /home/ubuntu/rec && python3 record_tum.py --out /home/ubuntu/rec/$2 --seconds $secs ${CAR_TOPIC:+--topic $CAR_TOPIC} </dev/null
IN
    ;;
  fetch)
    check_name "${2:-}"
    [ -e "$LOCAL/$2" ] && { echo "$LOCAL/$2 已存在"; exit 2; }
    mkdir -p "$LOCAL"
    tmp=$(mktemp -d "$LOCAL/.fetch.XXXXXX")
    "${SSH[@]}" "docker exec -u ubuntu TurboPi tar -C /home/ubuntu/rec -cf - $2" | tar -xf - -C "$tmp"
    mv "$tmp/$2" "$LOCAL/$2" && rmdir "$tmp"
    expect=$(python3 -I -c 'import json,sys;print(json.load(open(sys.argv[1]))["frames"])' "$LOCAL/$2/meta.json")
    have=$(find "$LOCAL/$2/rgb" -name '*.png' | wc -l | tr -d ' ')
    listed=$(frames_local "$2")
    cat "$LOCAL/$2/meta.json"; echo
    [ "$expect" = "$have" ] && [ "$expect" = "$listed" ] || { echo "帧数不一致：meta=$expect 图像=$have 列表=$listed"; exit 1; }
    (cd "$LOCAL" && zip -q -r -0 "$2.zip" "$2")
    touch "$LOCAL/$2/.verified"
    echo "核对通过：$have 帧，$LOCAL/$2.zip" ;;
  remove)
    check_name "${2:-}"
    [ -f "$LOCAL/$2/.verified" ] || { echo "本机没有核对通过的副本，不删除"; exit 1; }
    "${SSH[@]}" "docker exec -u ubuntu TurboPi rm -r /home/ubuntu/rec/$2"
    echo "已删除小车上的 $2" ;;
  *) sed -n 2,10p "$0"; exit 2 ;;
esac
