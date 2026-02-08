#!/usr/bin/env bash
set -e

use_rviz=""
use_sim_time=""
ros_log_dir=""
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

find_workspace_dir() {
  local probe="${SCRIPT_DIR}"
  while [[ "${probe}" != "/" ]]; do
    if [[ -f "${probe}/install/setup.bash" ]]; then
      echo "${probe}"
      return 0
    fi
    probe="$(dirname "${probe}")"
  done
  return 1
}

WS_DIR="$(find_workspace_dir || true)"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --use-rviz=*)
      use_rviz="${1#*=}"
      shift
      ;;
    --use-sim-time=*)
      use_sim_time="${1#*=}"
      shift
      ;;
    --ros-log-dir=*)
      ros_log_dir="${1#*=}"
      shift
      ;;
    --)
      shift
      break
      ;;
    *)
      break
      ;;
  esac
done

export ROS_LOG_DIR="${ros_log_dir:-/tmp/ros_log}"
export RCUTILS_LOGGING_USE_STDOUT=1

if [[ -n "$use_rviz" ]]; then
  export USE_RVIZ="$use_rviz"
fi
if [[ -n "$use_sim_time" ]]; then
  export USE_SIM_TIME="$use_sim_time"
fi

if [[ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  echo "[ros2_env.sh] ERROR: /opt/ros/${ROS_DISTRO}/setup.bash not found." >&2
  echo "Set ROS_DISTRO correctly, e.g. export ROS_DISTRO=jazzy" >&2
  exit 1
fi

if [[ -z "${WS_DIR}" || ! -f "${WS_DIR}/install/setup.bash" ]]; then
  echo "[ros2_env.sh] ERROR: workspace install/setup.bash not found from ${SCRIPT_DIR}" >&2
  echo "Expected layout: <ws>/src/amr_nav2_bringup/scripts" >&2
  echo "Build workspace first: cd <ws> && colcon build --symlink-install" >&2
  exit 1
fi

# ROS 2 + workspace overlay
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source "${WS_DIR}/install/setup.bash"

exec ros2 "$@"
