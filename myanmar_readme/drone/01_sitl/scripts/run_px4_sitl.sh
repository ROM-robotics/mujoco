#!/usr/bin/env bash

set -euo pipefail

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

cd "$PX4_BUILD_DIRECTORY"
"$PX4_BUILD_DIRECTORY/bin/px4" -i 0 -s etc/init.d-posix/rcS &
PX4_PID=$!

cleanup() {
  kill "$PX4_PID" 2>/dev/null || true
  wait "$PX4_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

sleep 2

exec "$PYTHON_VENV" "$MUJOCO_DIRECTORY/myanmar_readme/drone/01_sitl/scripts/sitl_transport.py" \
  --connection "${PX4_SIM_ADDRESS:-tcpin:0.0.0.0:4560}" \
  "$@"
