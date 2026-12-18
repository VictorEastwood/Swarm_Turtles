#!/usr/bin/env bash

set -Eeuo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
config="${DAMIAO_CONFIG_FILE:-$WORKSPACE/src/drivers/damiao_motor_driver/config/motors.yaml}"
export DAMIAO_CONFIG_FILE="$(realpath "$config")"
AGENT_PID=""

cleanup() {
  if [[ -n "${AGENT_PID}" ]] && sudo kill -0 "${AGENT_PID}" 2>/dev/null; then
    echo "Stopping MicroXRCEAgent (PID: ${AGENT_PID})..."
    sudo kill "${AGENT_PID}" 2>/dev/null || true
    wait "${AGENT_PID}" 2>/dev/null || true
  fi
}

trap cleanup EXIT INT TERM

if [[ ! -f "${WORKSPACE}/scripts/init_can.sh" ]]; then
  echo "Error: ${WORKSPACE}/scripts/init_can.sh not found." >&2
  exit 1
fi

if [[ ! -f "${WORKSPACE}/install/setup.bash" ]]; then
  echo "Error: ${WORKSPACE}/install/setup.bash not found. Build the workspace first." >&2
  exit 1
fi

if ! command -v MicroXRCEAgent >/dev/null 2>&1; then
  echo "Error: MicroXRCEAgent is not installed or is not in PATH." >&2
  exit 1
fi

echo "Checking sudo access..."
sudo -v

echo "Initializing CAN..."
bash "${WORKSPACE}/scripts/init_can.sh"

echo "Starting MicroXRCEAgent..."
sudo MicroXRCEAgent serial --dev /dev/ttyCH343USB1 -b 921600 &
AGENT_PID=$!

sleep 1
if ! sudo kill -0 "${AGENT_PID}" 2>/dev/null; then
  echo "Error: MicroXRCEAgent failed to start." >&2
  wait "${AGENT_PID}"
  exit 1
fi

cd "${WORKSPACE}"
# shellcheck disable=SC1091
source install/setup.bash

echo "Starting swarm_robot_bringup..."
ros2 launch swarm_robot_bringup robot_launch.py damiao_config_file:="$DAMIAO_CONFIG_FILE"
