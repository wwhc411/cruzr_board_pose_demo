#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$root/vision_viewer_env.bash"
probe_host="${BOARD_DEMO_VIEWER_BIND:-127.0.0.1}"
if [[ "$probe_host" == 0.0.0.0 ]]; then probe_host=127.0.0.1; fi
probe_url="http://$probe_host:${BOARD_DEMO_VIEWER_PORT:-8766}/"
viewer_url="${BOARD_DEMO_VIEWER_URL:-$probe_url}"
mkdir -p "$root/logs"
exec 9>"$root/logs/board-viewer-start.lock"
flock 9
pidfile="$root/logs/board-viewer.pid"
binary="$(ros2 pkg prefix cruzr_board_pose_demo)/lib/cruzr_board_pose_demo/board_view_server"
test -x "$binary"
if [[ -s "$pidfile" ]]; then
    read -r server_pid <"$pidfile"
    if [[ "$server_pid" =~ ^[0-9]+$ ]] && [[ -r "/proc/$server_pid/cmdline" ]] \
        && grep -qzxF "$binary" "/proc/$server_pid/cmdline"; then
        printf 'Board viewer is running at %s\n' "$viewer_url"
        exit 0
    fi
fi
nohup "$binary" >"$root/logs/board-viewer-http.log" 2>&1 </dev/null 9>&- &
server_pid=$!
printf '%s\n' "$server_pid" >"$pidfile"
for _ in {1..20}; do
    if curl -fsSI --max-time 1 --noproxy '*' "$probe_url" >/dev/null; then
        printf 'Board viewer is running at %s\n' "$viewer_url"
        exit 0
    fi
    if ! kill -0 "$server_pid" 2>/dev/null; then break; fi
    sleep .3
done
cat "$root/logs/board-viewer-http.log" >&2
exit 1
