#!/bin/bash
set -eu
cd "$(dirname "$0")"
g++ -O3 -fPIC -shared mid360.cpp -o ../mid360-new.so $(pkg-config --cflags --libs gazebo) -std=c++17 -pthread
mv ../mid360-new.so ../mid360.so
