#!/usr/bin/env bash
source "${BOARD_DEMO_ROS_SETUP:-/opt/ros/humble/setup.bash}" || return 1
if [[ -n "${BOARD_DEMO_CAMERA_SETUP:-}" ]]; then
    source "$BOARD_DEMO_CAMERA_SETUP" || return 1
fi
if [[ -n "${BOARD_DEMO_STEREO_SETUP:-}" ]]; then
    source "$BOARD_DEMO_STEREO_SETUP" || return 1
fi
source "${BOARD_DEMO_WS:-$(dirname -- "${BASH_SOURCE[0]}")/..}/install/local_setup.bash" || return 1
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export ROS_DOMAIN_ID="${BOARD_DEMO_LIVE_DOMAIN_ID:-0}"
