#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
colcon build --packages-up-to swarm_robot_bringup "$@"
