#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

exec "${SCRIPT_DIR}/ros2_env.sh" \
  --use-sim-time="${USE_SIM_TIME:-true}" \
  launch amr_nav2_bringup bringup_slam.launch.py "$@"
