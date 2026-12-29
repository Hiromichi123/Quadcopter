#!/bin/bash
set -e
here="$(cd "$(dirname "$0")" && pwd)"
cd "$HOME/ros2/quadcopter"
source /opt/ros/humble/setup.bash
source install/setup.bash
export OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=47
exec python3 -Bu "$here/edge.py" "$@"
