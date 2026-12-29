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
if [[ ! -f "$build/px4_observer.so" || simulation/flight_plugin.cpp -nt "$build/px4_observer.so" ]]; then
  plugin=$(mktemp "$build/flight.XXXXXX")
  g++ -O2 -shared -fPIC simulation/flight_plugin.cpp $(pkg-config --cflags --libs gazebo) -std=c++17 -o "$plugin"
  mv "$plugin" "$build/px4_observer.so"
fi
if [[ ! -f "$build/circuit.so" || simulation/platform_plugin.cpp -nt "$build/circuit.so" ]]; then
  plugin=$(mktemp "$build/circuit.XXXXXX")
  g++ -O2 -shared -fPIC simulation/platform_plugin.cpp $(pkg-config --cflags --libs gazebo) -std=c++17 -o "$plugin"
  mv "$plugin" "$build/circuit.so"
fi
# Share the actual sensor and wire format with the standalone Point-LIO rig.
lio=../edge_h25/lio
if [[ -d /artifacts/flight && ( ! -f "$build/mid360.so" || "$lio/mid360.cpp" -nt "$build/mid360.so" || "$lio/packets.hpp" -nt "$build/mid360.so" ) ]]; then
  plugin=$(mktemp "$build/mid360.XXXXXX")
  trap 'rm -f "$plugin"' EXIT
  g++ -O3 -shared -fPIC "$lio/mid360.cpp" $(pkg-config --cflags --libs gazebo) -std=c++17 -pthread -o "$plugin"
  mv "$plugin" "$build/mid360.so"
fi
exec python3 simulation/server.py --bridge "$build/bridge" "$@"
