#!/usr/bin/env bash
# Start the real-dataset PCB inspection presentation in Gazebo (bash).
#
# Usage: ./start.sh [bare|solder]
# Optional environment overrides:
#   DATASET_DIR, SHUFFLE, INSPECTION_DEVICE, INSPECTION_IMGSZ,
#   INSPECTION_PYTHON, DECISION_MIN_CONFIDENCE, INSPECTION_HOLD, RESULT_DELAY,
#   RESULT_VISIBLE, DECISION_TIMEOUT
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  cat <<'EOF'
Usage: ./start.sh [bare|solder]

Starts the full Gazebo factory cell: the PCB travels to the inspection stop,
one real PCB test image is shown in the Inspection Camera panel and inspected
by the YOLO backend, and the arm sorts the board into the decided bin.

Environment overrides:
  DATASET_DIR             image directory (default: matching test split)
  SHUFFLE                 true|false (default: false)
  INSPECTION_DEVICE       Ultralytics device, e.g. 0 or cpu (default: 0)
  INSPECTION_IMGSZ        YOLO inference size (default: per model, 1024/800)
  INSPECTION_PYTHON       interpreter with ultralytics (default: Local/.venv/bin/python)
  DECISION_MIN_CONFIDENCE default: 0.0
  INSPECTION_HOLD         minimum seconds the result stays shown (default: 10.0)
  RESULT_DELAY            seconds before the verdict appears (default: 5.0)
  RESULT_VISIBLE          minimum seconds the verdict stays after the decision (default: 4.0)
  DECISION_TIMEOUT        seconds to wait for the decision (default: 120.0)
EOF
  exit 0
fi

MODEL="${1:-${PCB_MODEL:-bare}}"
case "${MODEL}" in
  bare)
    MODEL_PATH="${ROOT}/Local/vision-data/weights/pcb-bare-board-defect-detection-yolo26s.pt"
    THRESHOLDS="${ROOT}/Local/vision-data/bare/thresholds.json"
    IMGSZ="1024"
    DATASET_DIR="${DATASET_DIR:-${ROOT}/Local/vision-data/bare/dataset/final_bare/images/test}"
    ;;
  solder)
    MODEL_PATH="${ROOT}/Local/vision-data/weights/pcb-solder-defect-detection-yolo26m.pt"
    THRESHOLDS="${ROOT}/Local/vision-data/solder/thresholds.json"
    IMGSZ="800"
    DATASET_DIR="${DATASET_DIR:-${ROOT}/Local/vision-data/solder/dataset/final_solder/images/test}"
    ;;
  *)
    echo "error: unknown model '${MODEL}' (use bare or solder)" >&2
    exit 2
    ;;
esac

SHUFFLE="${SHUFFLE:-false}"
DEVICE="${INSPECTION_DEVICE:-0}"
IMGSZ="${INSPECTION_IMGSZ:-${IMGSZ}}"
DECISION_MIN_CONFIDENCE="${DECISION_MIN_CONFIDENCE:-0.0}"
INSPECTION_HOLD="${INSPECTION_HOLD:-10.0}"
RESULT_DELAY="${RESULT_DELAY:-5.0}"
RESULT_VISIBLE="${RESULT_VISIBLE:-4.0}"
DECISION_TIMEOUT="${DECISION_TIMEOUT:-120.0}"
PYTHON="${INSPECTION_PYTHON:-${ROOT}/Local/.venv/bin/python}"

check_file() {
  if [[ ! -f "$1" ]]; then
    echo "error: missing required file: $1" >&2
    if [[ "$1" == *"ros2_ws/install/setup.bash" ]]; then
      echo "hint: build the workspace first:" >&2
      echo "  cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install" >&2
    fi
    exit 1
  fi
}

check_file "/opt/ros/jazzy/setup.bash"
check_file "${ROOT}/ros2_ws/install/setup.bash"
check_file "${MODEL_PATH}"
check_file "${THRESHOLDS}"
if [[ ! -x "${PYTHON}" ]]; then
  echo "error: interpreter not executable: ${PYTHON}" >&2
  exit 1
fi
if [[ ! -d "${DATASET_DIR}" ]]; then
  echo "error: dataset image directory not found: ${DATASET_DIR}" >&2
  exit 1
fi

source /opt/ros/jazzy/setup.bash
source "${ROOT}/ros2_ws/install/setup.bash"
set -u

cd "${ROOT}"
echo "Starting PCB vision presentation (${MODEL} YOLO)"
echo "  dataset: ${DATASET_DIR}"
echo "  model:   ${MODEL_PATH}"
echo "  python:  ${PYTHON}"
echo "Press Ctrl+C to stop."

exec ros2 launch fanuc_cr7ia_l_bringup cell.launch.py \
  headless:=false \
  use_rviz:=false \
  inspection_source:=dataset \
  dataset_dir:="${DATASET_DIR}" \
  dataset_shuffle:="${SHUFFLE}" \
  inspection_backend:=yolo \
  inspection_model:="${MODEL_PATH}" \
  inspection_thresholds:="${THRESHOLDS}" \
  inspection_imgsz:="${IMGSZ}" \
  inspection_device:="${DEVICE}" \
  inspection_python:="${PYTHON}" \
  decision_min_confidence:="${DECISION_MIN_CONFIDENCE}" \
  inspection_hold:="${INSPECTION_HOLD}" \
  result_delay:="${RESULT_DELAY}" \
  result_visible:="${RESULT_VISIBLE}" \
  decision_timeout:="${DECISION_TIMEOUT}"
