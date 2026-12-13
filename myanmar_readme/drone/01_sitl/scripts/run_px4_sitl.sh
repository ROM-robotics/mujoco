#!/usr/bin/env bash

set -euo pipefail

MODE="headless"
case "${1:-}" in
  --viewer) MODE="viewer"; shift ;;
  --hover-test) MODE="hover-test"; shift ;;
  --generic) MODE="generic"; shift ;;
  --generic-hover-test) MODE="generic-hover-test"; shift ;;
esac

PX4_DIRECTORY="${PX4_DIRECTORY:-$HOME/Desktop/PX4-Autopilot}"
PX4_BUILD_DIRECTORY="$PX4_DIRECTORY/build/px4_sitl_default"
SCRIPTS_DIRECTORY="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ -z "${MUJOCO_DIRECTORY:-}" ]]; then
  if repository="$(git -C "$SCRIPTS_DIRECTORY" rev-parse --show-toplevel 2>/dev/null)"; then
    MUJOCO_DIRECTORY="$repository"
  else
    MUJOCO_DIRECTORY="$SCRIPTS_DIRECTORY"
  fi
fi
if [[ -n "${PYTHON_BIN:-}" ]]; then
  PYTHON_VENV="$(command -v "$PYTHON_BIN")"
elif [[ -x "$MUJOCO_DIRECTORY/myanmar_readme/.venv/bin/python" ]]; then
  PYTHON_VENV="$MUJOCO_DIRECTORY/myanmar_readme/.venv/bin/python"
elif [[ -x "$MUJOCO_DIRECTORY/.venv/bin/python" ]]; then
  PYTHON_VENV="$MUJOCO_DIRECTORY/.venv/bin/python"
else
  PYTHON_VENV="$(command -v python3)"
fi
BRIDGE_ARGS=("$@")
MODEL_ARGS=()
for ((argument_index = 0; argument_index < ${#BRIDGE_ARGS[@]}; argument_index++)); do
  case "${BRIDGE_ARGS[argument_index]}" in
    --config|--model|--output-dir)
      option="${BRIDGE_ARGS[argument_index]}"
      if ((argument_index + 1 >= ${#BRIDGE_ARGS[@]})); then
        echo "Missing path after $option" >&2
        exit 2
      fi
      path="$(realpath -m -- "${BRIDGE_ARGS[argument_index + 1]}")"
      BRIDGE_ARGS[argument_index + 1]="$path"
      if [[ "$option" != "--output-dir" ]]; then MODEL_ARGS+=("$option" "$path"); fi
      argument_index=$((argument_index + 1))
      ;;
    --config=*|--model=*|--output-dir=*)
      option="${BRIDGE_ARGS[argument_index]%%=*}"
      path="$(realpath -m -- "${BRIDGE_ARGS[argument_index]#*=}")"
      BRIDGE_ARGS[argument_index]="$option=$path"
      if [[ "$option" != "--output-dir" ]]; then MODEL_ARGS+=("$option" "$path"); fi
      ;;
  esac
done
if ((${#MODEL_ARGS[@]})); then
  case "$MODE" in
    headless) MODE="generic" ;;
    viewer) MODE="generic"; BRIDGE_ARGS+=(--viewer) ;;
    hover-test) MODE="generic-hover-test" ;;
  esac
elif [[ "$MODE" == generic* ]]; then
  MODEL_ARGS=(--config "$SCRIPTS_DIRECTORY/configs/catchy.json")
  BRIDGE_ARGS+=("${MODEL_ARGS[@]}")
fi

if [[ ! -x "$PX4_BUILD_DIRECTORY/bin/px4" ]]; then
  echo "PX4 SITL binary not found: $PX4_BUILD_DIRECTORY/bin/px4" >&2
  exit 1
fi

if [[ ! -x "$PYTHON_VENV" ]]; then
  echo "Python venv not found: $PYTHON_VENV" >&2
  exit 1
fi

if [[ "$MODE" == "hover-test" || "$MODE" == generic* ]]; then
  # The flight test must never send arm/takeoff to an existing local instance.
  "$PYTHON_VENV" - <<'PY'
import socket

for protocol, port in ((socket.SOCK_STREAM, 4560), (socket.SOCK_DGRAM, 14540), (socket.SOCK_DGRAM, 18570)):
    with socket.socket(socket.AF_INET, protocol) as connection:
        if protocol == socket.SOCK_STREAM:
            connection.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            connection.bind(("127.0.0.1", port))
        except OSError as exc:
            raise SystemExit(f"Hover test requires unused port {port}: {exc}")
PY
fi

export PX4_SYS_AUTOSTART="${PX4_SYS_AUTOSTART:-10016}"
export PX4_SIM_MODEL="${PX4_SIM_MODEL:-none}"
export PX4_HOME_LAT="${PX4_HOME_LAT:-16.8661}"
export PX4_HOME_LON="${PX4_HOME_LON:-96.1951}"
export PX4_HOME_ALT="${PX4_HOME_ALT:-50}"
export PX4_PARAM_SIM_GZ_EN=0
export PYTHONUNBUFFERED=1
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

PX4_ARGS=(-d -i 0 -s etc/init.d-posix/rcS)
if [[ "$MODE" == generic* ]]; then
  # Per-model parameters must not contaminate the existing Catchy/Gazebo setup.
  PX4_RUN_DIRECTORY="${PX4_RUN_DIRECTORY:-$(mktemp -d /tmp/mujoco_px4_XXXXXX)}"
  mkdir -p "$PX4_RUN_DIRECTORY"
  PX4_RUN_DIRECTORY="$(realpath "$PX4_RUN_DIRECTORY")"
  "$PYTHON_VENV" "$SCRIPTS_DIRECTORY/px4_contract.py" \
    --px4-dir "$PX4_DIRECTORY" "${MODEL_ARGS[@]}" \
    --output "$PX4_RUN_DIRECTORY/compatibility.json" > "$PX4_RUN_DIRECTORY/compatibility_stdout.json" || {
      cat "$PX4_RUN_DIRECTORY/compatibility_stdout.json" >&2
      exit 1
    }
  "$PYTHON_VENV" "$SCRIPTS_DIRECTORY/drone_adapter.py" "${MODEL_ARGS[@]}" \
    --px4-params "$PX4_RUN_DIRECTORY/adapter.env" > "$PX4_RUN_DIRECTORY/model.json"
  while IFS= read -r parameter; do
    if [[ "$parameter" =~ ^PX4_PARAM_[A-Z0-9_]+=[-+0-9.eE]+$ ]]; then
      export "${parameter?}"
    else
      echo "Invalid generated PX4 parameter: $parameter" >&2
      exit 1
    fi
  done < "$PX4_RUN_DIRECTORY/adapter.env"
  echo "PX4 per-model runtime and compatibility report: $PX4_RUN_DIRECTORY"
  PX4_ARGS+=(-w "$PX4_RUN_DIRECTORY" "$PX4_BUILD_DIRECTORY/etc")
fi

cd "$PX4_BUILD_DIRECTORY"
"$PX4_BUILD_DIRECTORY/bin/px4" "${PX4_ARGS[@]}" &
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
if ! kill -0 "$PX4_PID" 2>/dev/null; then
  echo "PX4 exited before the MuJoCo bridge started." >&2
  exit 1
fi

if [[ "$MODE" == "viewer" ]]; then
  "$PYTHON_VENV" "$SCRIPTS_DIRECTORY/../../box_frame_catchy_drone.py" \
    --sitl \
    --px4-address "${PX4_SIM_ADDRESS:-tcpin:0.0.0.0:4560}" \
    --latitude "$PX4_HOME_LAT" --longitude "$PX4_HOME_LON" --altitude "$PX4_HOME_ALT" \
    "${BRIDGE_ARGS[@]}" &
  MUJOCO_PID=$!
  wait "$MUJOCO_PID"
elif [[ "$MODE" == "hover-test" || "$MODE" == "generic-hover-test" ]]; then
  "$PYTHON_VENV" "$SCRIPTS_DIRECTORY/hover_test.py" \
    --px4-bin "$PX4_BUILD_DIRECTORY/bin" \
    --latitude "$PX4_HOME_LAT" --longitude "$PX4_HOME_LON" --altitude "$PX4_HOME_ALT" \
    "${BRIDGE_ARGS[@]}"
else
  "$PYTHON_VENV" "$SCRIPTS_DIRECTORY/sitl_transport.py" \
    --connection "${PX4_SIM_ADDRESS:-tcpin:0.0.0.0:4560}" \
    --latitude "$PX4_HOME_LAT" --longitude "$PX4_HOME_LON" --altitude "$PX4_HOME_ALT" \
    "${BRIDGE_ARGS[@]}"
fi
