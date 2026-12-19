#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source install/setup.bash
exec ros2 launch swarm_robot_bringup robot_launch.py "$@"
