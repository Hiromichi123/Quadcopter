#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
# WSLg on Intel Arc can lose the D3D12 device when OGRE creates sensor targets.
if [[ -e /dev/dxg ]]; then export LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}; fi
build="$(realpath -m ../../../build/gazebo-web)"
mkdir -p "$build"
if [[ ! -f web/vendor/three/three.module.js ]]; then
  python3 tools/prepare_vendor.py
fi
if [[ ! -x "$build/bridge" || simulation/bridge.cpp -nt "$build/bridge" ]]; then
  tmp=$(mktemp "$build/bridge.XXXXXX")
  trap 'rm -f "$tmp"' EXIT
  g++ -O2 simulation/bridge.cpp $(pkg-config --cflags --libs gazebo jsoncpp) -std=c++17 -ljpeg -o "$tmp"
  mv "$tmp" "$build/bridge"
fi
exec python3 simulation/server.py --bridge "$build/bridge" "$@"
