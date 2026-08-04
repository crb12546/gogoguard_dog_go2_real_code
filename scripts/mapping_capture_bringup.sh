#!/usr/bin/env bash
set -euo pipefail

GO2_RUNTIME_ENV_FILE=${GO2_RUNTIME_ENV_FILE:-/home/unitree/.config/go2_runtime.env}
if [[ -f "${GO2_RUNTIME_ENV_FILE}" ]]; then
  set -a
  # This is the same administrator-owned environment validated by the robot
  # runtime installer and consumed by the daily services.
  source "${GO2_RUNTIME_ENV_FILE}"
  set +a
fi

source /home/unitree/go2_fastlio_ws/scripts/env_common.sh

: "${GO2_SITE_CONSOLE_URL:?GO2_SITE_CONSOLE_URL is required for mapping mode}"
: "${GO2_SITE_CONSOLE_TOKEN_FILE:?GO2_SITE_CONSOLE_TOKEN_FILE is required for mapping mode}"
if [[ ! "${GO2_SITE_CONSOLE_URL}" =~ ^https?://[^[:space:]]+$ ]]; then
  echo "GO2_SITE_CONSOLE_URL must be one HTTP(S) URL" >&2
  exit 78
fi
if [[ "${GO2_SITE_CONSOLE_URL}" =~ ^https?://(127\.0\.0\.1|localhost)(:|/) ]]; then
  echo "GO2_SITE_CONSOLE_URL must point to the field mapping computer" >&2
  exit 78
fi
if [[ "${GO2_SITE_CONSOLE_TOKEN_FILE}" != /* \
  || ! -f "${GO2_SITE_CONSOLE_TOKEN_FILE}" \
  || -L "${GO2_SITE_CONSOLE_TOKEN_FILE}" ]]; then
  echo "GO2_SITE_CONSOLE_TOKEN_FILE must be an absolute regular non-symlink file" >&2
  exit 78
fi
token_mode="$(stat -c '%a' "${GO2_SITE_CONSOLE_TOKEN_FILE}")"
if [[ ! "$token_mode" =~ ^[46]00$ ]]; then
  echo "GO2_SITE_CONSOLE_TOKEN_FILE must have mode 0400 or 0600" >&2
  exit 78
fi
: "${GO2_MOUNT_CALIBRATION:?GO2_MOUNT_CALIBRATION is required}"
: "${GO2_ROBOT_ID:?GO2_ROBOT_ID is required}"
: "${GO2_LIDAR_SENSOR_ID:?GO2_LIDAR_SENSOR_ID is required}"

exec ros2 launch go2_mapping_capture mid360_mapping_capture.launch.py \
  mount_calibration:="${GO2_MOUNT_CALIBRATION}" \
  robot_id:="${GO2_ROBOT_ID}" \
  sensor_id:="${GO2_LIDAR_SENSOR_ID}" \
  console_base_url:="${GO2_SITE_CONSOLE_URL}" \
  console_token_file:="${GO2_SITE_CONSOLE_TOKEN_FILE}" \
  console_enabled:=true
