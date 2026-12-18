#!/usr/bin/env bash
set -Eeuo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
driver="$root/src/drivers/damiao_motor_driver"
config="${DAMIAO_CONFIG_FILE:-$driver/config/motors.yaml}"
if [[ $# -gt 0 && "$1" != --* ]]; then
  config="$1"
  shift
fi

# Keep inspection and dry runs unprivileged.
command=(/usr/bin/python3 "$driver/scripts/configure_can.py" --config "$config" "$@")
for arg in "$@"; do
  case "$arg" in
    --check|--dry-run|--help) exec "${command[@]}" ;;
  esac
done
exec sudo "${command[@]}"
