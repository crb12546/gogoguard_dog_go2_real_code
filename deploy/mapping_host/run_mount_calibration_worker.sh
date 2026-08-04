#!/usr/bin/env bash
set -euo pipefail

readonly canonical_repository="/opt/go2/gogoguard_dog_go2_real_code"
readonly repository_root="${GO2_REPOSITORY_ROOT:-${canonical_repository}}"
readonly mapping_python_root="${GO2_MAPPING_PYTHON_ROOT:-/opt/go2/mapping-python}"
readonly mapping_python="${GO2_MAPPING_PYTHON:-${mapping_python_root}/bin/python}"
: "${GO2_ROBOT_HOST:?GO2_ROBOT_HOST is required}"
: "${GO2_ROBOT_ID:?GO2_ROBOT_ID is required}"
: "${GO2_LIDAR_SENSOR_ID:?GO2_LIDAR_SENSOR_ID is required}"
[[ "$repository_root" = "$canonical_repository" ]] || exit 78

/usr/bin/python3 "${canonical_repository}/tools/verify_mapping_host_configuration.py" verify \
  --env "${GO2_MAPPING_ENV_FILE:-/etc/go2/mapping-worker.env}" \
  --scope mount \
  --service-home "${HOME:-/var/lib/go2mapping}" \
  --runtime

/usr/bin/python3 "${repository_root}/tools/verify_mapping_python.py" verify \
  --requirements "${repository_root}/dependencies/mapping_python_cp310_x86_64.txt" \
  --environment-root "${mapping_python_root}"
[[ "$(realpath "$mapping_python")" = "$(realpath "${mapping_python_root}/bin/python")" ]] || exit 78

exec "$mapping_python" -m go2_mapping_pipeline run-mount-calibration-worker \
  --campaign-root "${GO2_MOUNT_CALIBRATION_ROOT:-/data/go2/mount-calibration}" \
  --robot-id "$GO2_ROBOT_ID" \
  --sensor-id "$GO2_LIDAR_SENSOR_ID" \
  --robot-host "$GO2_ROBOT_HOST" \
  --robot-user "${GO2_ROBOT_USER:-unitree}" \
  --robot-ssh-port "${GO2_ROBOT_SSH_PORT:-22}" \
  --robot-command "${GO2_ROBOT_MOUNT_CALIBRATION_COMMAND:-/usr/local/sbin/go2-mount-calibration-capture}" \
  --remote-root "${GO2_ROBOT_MOUNT_CALIBRATION_ROOT:-/var/lib/go2/mount-calibration}" \
  --poll-interval-s "${GO2_MOUNT_CALIBRATION_POLL_INTERVAL_S:-1}"
