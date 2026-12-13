#!/usr/bin/env bash

set -euo pipefail

MODE="headless"
if [[ "${1:-}" == "--viewer" ]]; then
  MODE="viewer"
  shift
fi

PX4_DIRECTORY="${PX4_DIRECTORY:-/home/mr_robot/Desktop/PX4-Autopilot}"
PX4_BUILD_DIRECTORY="$PX4_DIRECTORY/build/px4_sitl_default"
MUJOCO_DIRECTORY="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
PYTHON_VENV="$MUJOCO_DIRECTORY/myanmar_readme/.venv/bin/python"

if [[ ! -x "$PX4_BUILD_DIRECTORY/bin/px4" ]]; then
  echo "PX4 SITL binary not found: $PX4_BUILD_DIRECTORY/bin/px4" >&2
  exit 1
fi

if [[ ! -x "$PYTHON_VENV" ]]; then
  echo "Python venv not found: $PYTHON_VENV" >&2
  exit 1
fi

export PX4_SYS_AUTOSTART="${PX4_SYS_AUTOSTART:-10016}"
export PX4_SIM_MODEL="${PX4_SIM_MODEL:-none}"
export PX4_HOME_LAT="${PX4_HOME_LAT:-16.8661}"
export PX4_HOME_LON="${PX4_HOME_LON:-96.1951}"
export PX4_HOME_ALT="${PX4_HOME_ALT:-50}"
export PX4_PARAM_SIM_GZ_EN=0
export PX4_PARAM_EKF2_MULTI_MAG=2
export PX4_PARAM_SENS_MAG_MODE=0
export PX4_PARAM_EKF2_MAG_TYPE=0
export PX4_PARAM_SENS_MAG_RATE=15
export PX4_PARAM_CA_ROTOR0_PX=0.54
export PX4_PARAM_CA_ROTOR0_PY=0.54
export PX4_PARAM_CA_ROTOR1_PX=-0.54
export PX4_PARAM_CA_ROTOR1_PY=-0.54
export PX4_PARAM_CA_ROTOR2_PX=0.54
export PX4_PARAM_CA_ROTOR2_PY=-0.54
export PX4_PARAM_CA_ROTOR3_PX=-0.54
export PX4_PARAM_CA_ROTOR3_PY=0.54
unset PX4_SIMULATOR PX4_GZ_WORLD PX4_GZ_MODEL_POSE PX4_GZ_STANDALONE

cd "$PX4_BUILD_DIRECTORY"
"$PX4_BUILD_DIRECTORY/bin/px4" -d -i 0 -s etc/init.d-posix/rcS &
PX4_PID=$!
MUJOCO_PID=""

PX4_DESCENDANTS=()
collect_px4_descendants() {
  local parent_pid="$1"
  local child_pid

  while read -r child_pid; do
    [[ "$child_pid" =~ ^[0-9]+$ ]] || continue
    collect_px4_descendants "$child_pid"
    PX4_DESCENDANTS+=("$child_pid")
  done < <(ps -o pid= --ppid "$parent_pid")
}

cleanup() {
  if [[ -n "$MUJOCO_PID" ]] && kill -0 "$MUJOCO_PID" 2>/dev/null; then
    kill -TERM "$MUJOCO_PID" 2>/dev/null || true
    wait "$MUJOCO_PID" 2>/dev/null || true
  fi

  collect_px4_descendants "$PX4_PID"
  for child_pid in "${PX4_DESCENDANTS[@]}"; do
    kill -TERM "$child_pid" 2>/dev/null || true
  done
  kill -TERM "$PX4_PID" 2>/dev/null || true
  wait "$PX4_PID" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

sleep 2

if [[ "$MODE" == "viewer" ]]; then
  "$PYTHON_VENV" "$MUJOCO_DIRECTORY/myanmar_readme/drone/box_frame_catchy_drone.py" \
    --sitl \
    --px4-address "${PX4_SIM_ADDRESS:-tcpin:0.0.0.0:4560}" \
    "$@" &
  MUJOCO_PID=$!
  wait "$MUJOCO_PID"
else
  "$PYTHON_VENV" "$MUJOCO_DIRECTORY/myanmar_readme/drone/01_sitl/scripts/sitl_transport.py" \
    --connection "${PX4_SIM_ADDRESS:-tcpin:0.0.0.0:4560}" \
    "$@"
fi
