#!/bin/bash
set -e
here="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/utils/ws_livox/install/setup.bash"
source "$HOME/utils/slam/install/setup.bash"
export ROS_DOMAIN_ID=48 ROS_LOCALHOST_ONLY=1 OMP_NUM_THREADS=2
base=$HOME/quad-edge/pointlio
if [[ "$1" == build ]]; then
    cmake -S "$here" -B "$base/build" -DCMAKE_BUILD_TYPE=Release
    exec cmake --build "$base/build" -j2
fi
[[ "$1" =~ ^[a-zA-Z0-9_-]+$ ]] || exit 1
mkdir -p "$base"
mkdir "$base/$1"
cd "$base/$1"
prefix="$(ros2 pkg prefix point_lio)"
cfg="$prefix/share/point_lio/config/mid360.yaml"
cp "$cfg" mid360.yaml
"$prefix/lib/point_lio/pointlio_mapping" --ros-args --params-file "$cfg" \
    -r /livox/lidar:=/drone/livox/lidar -r /livox/imu:=/drone/livox/imu \
    -r /aft_mapped_to_init:=/drone/aft_mapped_to_init \
    -p filter_size_surf:=0.20 -p filter_size_map:=0.20 -p mapping.ivox_grid_resolution:=0.75 -p mapping.plane_thr:=0.055 \
    -p publish.path_en:=false -p publish.scan_publish_en:=false \
    >pointlio.log 2>&1 </dev/null &
lio=$!
trap 'kill -INT "$lio" 2>/dev/null || true; wait "$lio" || true' EXIT
# Workbench starts its simulation clock only after ROS setup and the mapping launch.
if [[ ${QUAD_LIO_HANDSHAKE:-} == 1 ]]; then echo LIO_LAUNCHED; fi
"$base/build/livox_gate" 2>gate.log
