#!/bin/bash
# Build mono_map: mono_tum plus export of the sparse map (points.csv, keyframes.csv).
# It links against the already built libORB_SLAM3 and does not modify it.
# Run build_orbslam3.sh first.   Output: $SLAM_WS/mapdemo/mono_map
set -euo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
W=${SLAM_WS:-$HOME/slam_ws}
O=$W/ORB_SLAM3
D=$W/mapdemo
mkdir -p "$D"
FLAGS=$(sed -n 's/^CXX_DEFINES = //p; s/^CXX_INCLUDES = //p' "$O/build/CMakeFiles/mono_tum.dir/flags.make" | tr '\n' ' ')
OPTS=$(sed -n 's/^CXX_FLAGS = //p' "$O/build/CMakeFiles/mono_tum.dir/flags.make")
eval c++ $OPTS $FLAGS -w -c "'$REPO/src/map_export/mono_map.cc'" -o "'$D/mono_map.o'"
LINK=$(sed -e "s#CMakeFiles/mono_tum.dir/Examples/Monocular/mono_tum.cc.o#$D/mono_map.o#" \
           -e "s#-o $O/Examples/Monocular/mono_tum #-o $D/mono_map #" "$O/build/CMakeFiles/mono_tum.dir/link.txt")
case "$LINK" in *"-o $D/mono_map "*) ;; *) echo "could not rewrite the link command"; exit 1 ;; esac
(cd "$O/build" && eval "$LINK")
echo "Built: $D/mono_map   usage: mono_map <vocabulary> <settings.yaml> <sequence dir>"
