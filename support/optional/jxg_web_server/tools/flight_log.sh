#!/usr/bin/env bash
# Local journal only. No dependency on Docker, ROS, SSH or simulator state.
set -euo pipefail
project="$(cd -P -- "$(dirname "$0")/.." && pwd)"
home="${QUAD_SIM_HOME:-$HOME/quad-sim}"
url=http://127.0.0.1:18774
mkdir -p "$home/logs"
exec 8>"$home/logs/flight-log.lock"
flock 8
ready() { curl --noproxy '*' --max-time 1 -fsS "$url/api/status" >/dev/null 2>&1; }
if ! ready; then
    nohup setsid /usr/bin/python3 -Bu "$project/simulation/workbench/flightlog/server.py" \
        --root "$home/flight-logs" >>"$home/logs/flight-log.log" 2>&1 </dev/null 8>&- 9>&- &
    for attempt in {1..35}; do
        if ready; then break; fi
        sleep .15
    done
fi
ready || { echo "日志服务不可用，请查看 $home/logs/flight-log.log" >&2; exit 1; }
exec 8>&-
[[ "${1:-}" == --no-browser ]] || xdg-open "$url/"
