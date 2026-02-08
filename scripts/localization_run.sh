#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ -z "${MAP_YAML:-}" ]]; then
  echo "[localization_run.sh] ERROR: MAP_YAML is required." >&2
  echo "Example: MAP_YAML=/absolute/path/to/map.yaml bash localization_run.sh" >&2
  exit 1
fi

exec "${SCRIPT_DIR}/ros2_env.sh" \
  --use-sim-time="${USE_SIM_TIME:-true}" \
  launch amr_nav2_bringup bringup_localization.launch.py \
  "map:=${MAP_YAML}" "$@"
