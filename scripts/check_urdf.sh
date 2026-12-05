#!/usr/bin/env bash
# Expand the CR-7iA/L xacro and validate the resulting URDF.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
XACRO_FILE="${REPO_ROOT}/ros2_ws/src/fanuc_cr7ia_l_description/urdf/fanuc_cr7ia_l.urdf.xacro"
OUT_FILE="${OUT_FILE:-/tmp/fanuc_cr7ia_l.urdf}"

if ! command -v xacro >/dev/null 2>&1; then
  echo "error: 'xacro' not found. Source your ROS 2 environment first." >&2
  exit 1
fi

echo "Expanding ${XACRO_FILE}"
xacro "${XACRO_FILE}" > "${OUT_FILE}"

if command -v check_urdf >/dev/null 2>&1; then
  echo "Validating ${OUT_FILE}"
  check_urdf "${OUT_FILE}"
else
  echo "warning: 'check_urdf' not found; install liburdfdom-tools." >&2
fi
