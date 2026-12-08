#!/usr/bin/env bash
_board_root="$(dirname -- "${BASH_SOURCE[0]}")"
source "$_board_root/vision_env.bash" || return 1
if [[ -n "${BOARD_DEMO_VIEWER_WS:-}" ]]; then
    source "$BOARD_DEMO_VIEWER_WS/install/local_setup.bash" || return 1
fi
unset _board_root
