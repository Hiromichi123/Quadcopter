#!/bin/bash
set -eu
here=$(cd "$(dirname "$0")" && pwd)
cd "$here/../../../../.."
export DISPLAY=${DISPLAY:-:0}
year=${1:-2025}
[[ "$year" =~ ^2025$ ]] || exit 2
config=$here/flight.json
exec "${UE_ROOT:-$HOME/UE5/UE_5.6}/Engine/Binaries/Linux/UnrealEditor" "$PWD/workspace/QuadAir/QuadAir.uproject" "/Game/NUEDC/Field_${year}_Grid" -game -settings="$config" -ddc=NoZenLocalFallback -windowed -ResX=1024 -ResY=768 -vulkan -NoSound -NoSplash -unattended -stdout -FullStdOutLogOutput -ExecCmds="t.MaxFPS 60"
