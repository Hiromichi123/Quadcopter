#!/usr/bin/env bash
# Package the WSL PX4 v1.13.2 Classic simulation runtime for the Humble container.
set -euo pipefail
src=${1:-"$HOME/PX4-Autopilot"}
out=$(realpath -m "${2:?pass destination artifacts/px4}")
export PATH="$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin"
cd "$src"
make -j8 px4_sitl_default
build=$PWD/build/px4_sitl_default
plugins=$PWD/build/quad_web_gazebo
cmake -S Tools/sitl_gazebo -B "$plugins" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_GSTREAMER_PLUGIN=ON -DSEND_ODOMETRY_DATA=ON -D_MAVLINK_INCLUDE_DIR="$build/mavlink"
cmake --build "$plugins" -j3 --target gazebo_{multirotor_base_plugin,motor_model,gps_plugin,groundtruth_plugin,magnetometer_plugin,barometer_plugin,mavlink_interface,imu_plugin}
mkdir -p "$out"/{lib,models}
cp -a "$build"/{bin,etc} "$out/"
strip --strip-debug "$out/bin/px4"
cp -a "$plugins"/*.so "$out/lib/"
cp -a Tools/sitl_gazebo/models/{iris,gps} "$out/models/"
cp "$(python3 -c 'from pymavlink.dialects.v20 import common; print(common.__file__)')" "$out/px4_mavlink.py"
git describe --tags --always > "$out/version"
cp LICENSE "$out/LICENSE-PX4"
