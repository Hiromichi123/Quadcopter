#!/usr/bin/env bash
set -euo pipefail
cd -P -- "$(dirname -- "$0")/../../../../../.."
export COMPOSE_FILE=compose.yaml:compose.local.yaml
export QUAD_WEB_IMAGE=quad-sim:humble
export DISPLAY=${DISPLAY:-:0}
export NO_PROXY=localhost,127.0.0.1
export no_proxy=$NO_PROXY
mkdir -p logs
exec 9>logs/web-launch.lock
flock 9
compose() { docker compose "$@"; }
check() { curl --noproxy '*' --max-time 3 -fsS "http://127.0.0.1:$1" >/dev/null 2>&1; }
QUAD_SIM_HOME="$PWD" ./workspace/Quadcopter/support/optional/jxg_web_server/tools/flight_log.sh --no-browser ||
    printf '%s\n' '飞行日志服务启动失败，其他工作台功能仍可使用。' >&2
if ! docker image inspect "$QUAD_WEB_IMAGE" >/dev/null 2>&1; then
    sha256sum -c quad-sim-image.tar.gz.sha256
    docker load -i quad-sim-image.tar.gz
fi
if ! compose ps --status running --services | grep -qx sim; then
    compose up -d --no-build sim
fi
if ! check 18772/state; then
    compose exec -d sim /entry bash -c 'exec python3 /artifacts/view/server.py >>/artifacts/view/service.log 2>&1'
fi
if ! check 18771/api/gazebo/status; then
    compose exec -d -e LIBGL_ALWAYS_SOFTWARE=1 sim /entry bash -c 'exec xvfb-run -a ./support/optional/jxg_web_server/tools/gazebo_web.sh --airsim-replay /artifacts/QuadAgent-2025.html >>/artifacts/view/web.log 2>&1'
fi
if ! check 18773/status; then
    nohup setsid /usr/bin/python3 -u workspace/Quadcopter/support/optional/jxg_web_server/simulation/workbench/server.py \
        >>logs/web-control.log 2>&1 </dev/null 9>&- &
fi
for attempt in {1..75}; do
    if check 18771/api/airsim/status && check 18773/status; then
        exec 9>&-
        [[ "${1:-}" == --no-browser ]] || xdg-open 'http://127.0.0.1:18771/?workbench'
        exit 0
    fi
    sleep 1
done
printf '%s\n' '工作台启动超时，请查看 logs/web-control.log 和 artifacts/view/web.log。' >&2
if command -v notify-send >/dev/null; then notify-send 'Quadcopter' '工作台启动超时，请查看日志'; fi
exit 1
