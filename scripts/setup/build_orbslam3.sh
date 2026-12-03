#!/bin/bash
# Fetch ORB-SLAM3, apply the two patches, add the dynamic filter and build mono_tum.
#
# Usage:  scripts/setup/build_orbslam3.sh
# Environment (all optional):
#   SLAM_WS           workspace directory            (default ~/slam_ws)
#   ORB_SLAM3_URL     repository or local clone      (default the official GitHub repository)
#   PANGOLIN_PREFIX   existing Pangolin install      (default $SLAM_WS/install, built if absent)
#   JOBS              parallel compile jobs          (default 4)
set -euo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
W=${SLAM_WS:-$HOME/slam_ws}
URL=${ORB_SLAM3_URL:-https://github.com/UZ-SLAMLab/ORB_SLAM3.git}
COMMIT=4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4
PREFIX=${PANGOLIN_PREFIX:-$W/install}
JOBS=${JOBS:-4}
O=$W/ORB_SLAM3
mkdir -p "$W"

if [ ! -d "$PREFIX/lib/cmake/Pangolin" ]; then
  [ -d "$W/Pangolin" ] || git clone --depth 1 --branch v0.9.4 https://github.com/stevenlovegrove/Pangolin.git "$W/Pangolin"
  cmake -S "$W/Pangolin" -B "$W/Pangolin/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PREFIX" \
    -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_TESTS=OFF -DBUILD_PANGOLIN_FFMPEG=OFF
  cmake --build "$W/Pangolin/build" -j"$JOBS"
  cmake --install "$W/Pangolin/build"
fi

[ -e "$O" ] && { echo "$O already exists; remove it or choose another SLAM_WS"; exit 1; }
git clone -q "$URL" "$O"
git -C "$O" checkout -q "$COMMIT"
git -C "$O" apply "$REPO/patches/orbslam3_ubuntu2404.patch"
cp "$REPO/src/dynfilter/include/DynamicFilter.h" "$O/include/"
cp "$REPO/src/dynfilter/src/DynamicFilter.cc" "$O/src/"
git -C "$O" apply "$REPO/patches/orbslam3_dynfilter.patch"

for lib in DBoW2 g2o; do
  cmake -S "$O/Thirdparty/$lib" -B "$O/Thirdparty/$lib/build" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$O/Thirdparty/$lib/build" -j"$JOBS"
done
cmake -S "$O/Thirdparty/Sophus" -B "$O/Thirdparty/Sophus/build" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF
cmake --build "$O/Thirdparty/Sophus/build" -j"$JOBS"
tar -xzf "$O/Vocabulary/ORBvoc.txt.tar.gz" -C "$O/Vocabulary"
cmake -S "$O" -B "$O/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$PREFIX"
cmake --build "$O/build" --target mono_tum -j"$JOBS"

# unit tests of the filter (no SLAM system needed)
T=$W/test_dynfilter
g++ -std=c++17 -O2 -I"$O/include" "$REPO/src/dynfilter/test/test_dynfilter.cc" "$O/src/DynamicFilter.cc" -o "$T" $(pkg-config --cflags --libs opencv4)
(cd "$W" && "$T")

echo "Built: $O/Examples/Monocular/mono_tum"
echo "At run time: export LD_LIBRARY_PATH=$PREFIX/lib"
