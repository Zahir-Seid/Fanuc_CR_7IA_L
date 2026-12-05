#!/usr/bin/env bash
# Reproduce the CI checks locally (build + URDF validation).
set -euo pipefail

if [ -z "${ROS_DISTRO:-}" ]; then
  echo "error: no ROS environment sourced. Run: source /opt/ros/jazzy/setup.bash" >&2
  exit 1
fi

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

"${REPO_ROOT}/scripts/check_urdf.sh"

cd "${REPO_ROOT}/ros2_ws"
colcon build --symlink-install --event-handlers console_direct+

source install/setup.bash
timeout 20 ros2 launch fanuc_cr7ia_l_description display.launch.py use_rviz:=false || true
