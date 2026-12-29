#!/bin/bash
set -eu
cd "$HOME/quad-edge"
base="$HOME/ros2/quadcopter/support/optional/edge_h25"
python3 -B "$base/stress.py"
for id in "$@"; do
   "$base/run.sh" static "$id"
done
