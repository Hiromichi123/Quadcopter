#!/bin/bash
# One static benchmark at a time. The model is always stopped on exit.
set -eo pipefail
case "$1" in
    8b) service=quad-h25-8b-benchmark.service ;;
    30b) service=quad-h25-30b.service ;;
    *) echo "Usage: $0 {8b|30b} run-id [recorded-flight]" >&2; exit 2 ;;
esac
[[ "$2" =~ ^[A-Za-z0-9_-]+$ && "${3:-lio-flight1}" =~ ^[A-Za-z0-9_-]+$ ]] || exit 2
here="$(cd "$(dirname "$0")" && pwd)"
home="$HOME/quad-edge"
folder="$home/runs/${3:-lio-flight1}"
out="$home/trials/$2/$1"
mkdir -p "$home/trials/$2"
exec 9>"$home/trials/batch.lock"
flock -n 9 || exit 1
for unit in quad-h25.service quad-h25-30b.service quad-h25-8b-benchmark.service; do
    if systemctl --user is-active --quiet "$unit"; then
        echo "$unit is already running" >&2; exit 1
    fi
done
if curl -so /dev/null --max-time 1 http://127.0.0.1:18080/health; then
    echo "Port 18080 already in use" >&2; exit 1
fi
[[ -f "$folder/cells.json" && -d "$home/calibration" ]] || exit 2
mkdir "$out"
cd "$here/../../.."
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=47
unset QUAD_EXECUTOR_KEY QUAD_PLANNER_KEY
mark() { echo "$(date +%s.%N) $1" >> "$out/phases.txt"; }
python3 -Bu "$here/monitor.py" > "$out/resources.jsonl" &
monitor=$!
finish() {
    if [[ "$bench" ]]; then
        kill -TERM "$bench" 2>/dev/null || true
        wait "$bench" 2>/dev/null || true
    fi
    [[ ! "$watchdog" ]] || kill "$watchdog" 2>/dev/null || true
    if [[ "$started" == 1 ]]; then
        systemctl --user show "$service" -p ActiveState -p Result -p MemoryCurrent -p MemoryPeak >"$out/service.log" || true
        systemctl --user stop "$service" || true
    fi
    mark stop
    kill "$monitor" 2>/dev/null || true
    wait "$monitor" 2>/dev/null || true
}
trap finish EXIT
trap 'exit 130' INT TERM HUP
sleep 1
mark loading
if [[ "$1" == 8b ]]; then
    # Match the 30B history cache setting without disturbing the default 8B unit.
    systemd-run --user --collect --quiet --unit="$service" --setenv=LLAMA_ARG_CACHE_RAM=0 \
        -p MemoryAccounting=yes -p MemoryHigh=18G -p MemoryMax=21G -p MemorySwapMax=0 \
        "$here/model.sh" 8b
else
    systemctl --user start "$service"
fi
started=1
(
    low=0
    while sleep 1; do
        avail=$(awk '/^MemAvailable:/{print $2}' /proc/meminfo)
        if ((avail < 2097152)); then low=$((low+1)); else low=0; fi
        if ((low >= 4)); then
            echo "stopped due to low memory" >"$out/low-memory"
            systemctl --user stop "$service"
            exit 1
        fi
    done
) &
watchdog=$!
for ((i=0;i<360;i++)); do
    systemctl --user is-active --quiet "$service" || exit 1
    if curl -fs --max-time 2 http://127.0.0.1:18080/health >"$out/health.json"; then break; fi
    sleep .5
done
grep -q '"ok"' "$out/health.json"
mark ready
curl -fsS http://127.0.0.1:18080/props >"$out/props.json"
for i in 1 2 3; do
    [[ ! -e "$home/runs/$2-$1-static$i" ]] || { echo "use a fresh run id" >&2; exit 1; }
    name="$2-$1-static$i"
    mark "static$i"
    "$here/run.sh" static "$name" 2>"$out/static$i.log" || echo "failed: $name" >&2
    cp -r "$home/runs/$name" "$out/static$i"
done
mark probes
python3 -Bu "$here/probe.py" >"$out/probes.jsonl"
mark review
python3 -Bu "$here/compare_vlm.py" "$folder" review >"$out/review.jsonl"
mark grid
python3 -Bu "$here/compare_vlm.py" "$folder" grid >"$out/grid.jsonl"
mark roi
python3 -Bu "$here/compare_vlm.py" "$folder" roi >"$out/roi.jsonl"
if [[ "${QUAD_BENCH_LIO:-0}" == 1 ]]; then
    mark lio
    "$HOME/quad-bench/bench" selftest --seconds 30 >"$out/lio.log" &
    bench=$!
    sleep 7
    python3 -Bu "$here/probe.py" >"$out/with-lio.jsonl"
    wait "$bench"
    bench=
fi
mark done
