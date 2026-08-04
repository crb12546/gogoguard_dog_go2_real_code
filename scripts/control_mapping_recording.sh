#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 2 || ! "$1" =~ ^(start|status|stop)$ \
  || ! "$2" =~ ^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$ ]]; then
  echo "usage: $0 start|status|stop SESSION_ID" >&2
  exit 64
fi

runtime_environment="${GO2_RUNTIME_ENV_FILE:-/home/unitree/.config/go2_runtime.env}"
if [[ ! -f "$runtime_environment" || -L "$runtime_environment" ]]; then
  echo "robot runtime environment is unavailable" >&2
  exit 78
fi
set -a
# shellcheck disable=SC1090
source "$runtime_environment"
set +a

source /home/unitree/go2_fastlio_ws/scripts/env_common.sh

exec python3 \
  /home/unitree/go2_fastlio_ws/scripts/robot_mapping_recorder.py \
  control "$1" "$2"
