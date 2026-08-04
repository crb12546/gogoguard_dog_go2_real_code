#!/usr/bin/env bash
set -euo pipefail

canonical_repository="/opt/go2/gogoguard_dog_go2_real_code"
repository_root="${GO2_REPOSITORY_ROOT:-${canonical_repository}}"
mapping_environment="${GO2_MAPPING_ENV_FILE:-/etc/go2/mapping-worker.env}"
mapping_python_root="${GO2_MAPPING_PYTHON_ROOT:-/opt/go2/mapping-python}"
mapping_python="${GO2_MAPPING_PYTHON:-${mapping_python_root}/bin/python}"
static_root="${GO2_SITE_CONSOLE_STATIC_ROOT:-/opt/go2/site-console-frontend}"
: "${GO2_SITE_CONSOLE_BIND:?GO2_SITE_CONSOLE_BIND must name the field Ethernet address}"
: "${GO2_SITE_CONSOLE_TOKEN_FILE:?GO2_SITE_CONSOLE_TOKEN_FILE is required}"
if [[ "$repository_root" != "$canonical_repository" ]]; then
  echo "mapping services require the canonical repository path" >&2
  exit 78
fi
if [[ "$GO2_SITE_CONSOLE_BIND" = "0.0.0.0" || "$GO2_SITE_CONSOLE_BIND" = "::" ]]; then
  echo "GO2_SITE_CONSOLE_BIND must not be a wildcard address" >&2
  exit 78
fi
if [[ "$GO2_SITE_CONSOLE_TOKEN_FILE" != /* \
  || ! -f "$GO2_SITE_CONSOLE_TOKEN_FILE" \
  || -L "$GO2_SITE_CONSOLE_TOKEN_FILE" ]]; then
  echo "GO2_SITE_CONSOLE_TOKEN_FILE must be an absolute regular non-symlink file" >&2
  exit 78
fi
if [[ ! "$(stat -c '%a' "$GO2_SITE_CONSOLE_TOKEN_FILE")" =~ ^[46]00$ ]]; then
  echo "GO2_SITE_CONSOLE_TOKEN_FILE must have mode 0400 or 0600" >&2
  exit 78
fi

/usr/bin/python3 "${canonical_repository}/tools/verify_mapping_host_configuration.py" verify \
  --env "${mapping_environment}" \
  --scope site \
  --service-home "${HOME:-/var/lib/go2mapping}" \
  --runtime

/usr/bin/python3 "${repository_root}/tools/verify_mapping_python.py" verify \
  --requirements "${repository_root}/dependencies/mapping_python_cp310_x86_64.txt" \
  --environment-root "${mapping_python_root}"
if [[ "$(realpath "${mapping_python}")" != "$(realpath "${mapping_python_root}/bin/python")" ]]; then
  echo "GO2_MAPPING_PYTHON must resolve to the sealed environment Python" >&2
  exit 78
fi

/usr/bin/python3 "${repository_root}/tools/verify_site_console_frontend.py" verify \
  --lock "${repository_root}/dependencies/site_console_frontend.lock.json" \
  --source-root "${repository_root}/apps/go2_site_console/frontend" \
  --static-root "$static_root"

command=(
  "${mapping_python}"
  apps/go2_site_console/backend/server.py
  --host "$GO2_SITE_CONSOLE_BIND"
  --port 8765
  --ingest-token-file "$GO2_SITE_CONSOLE_TOKEN_FILE"
  --state-path /data/go2/site-console/session.json
  --static-root "$static_root"
  --map-root /data/go2/maps
  --release-root /data/go2/release
  --mapping-intake-root /data/go2/mapping-intake
  --mapping-jobs-root /data/go2/mapping-jobs
  --capture-root /data/go2/captures
  --potree-runtime-root /opt/go2/potree-runtime
  --coordinate-contract "${GO2_COORDINATE_CONTRACT:-${repository_root}/src/go2_site_ops/config/coordinate_contract.json}"
  --sensor-internal-calibration "${GO2_SENSOR_INTERNAL_CALIBRATION:-${repository_root}/services/go2_mapping_pipeline/config/mid360_internal_calibration.json}"
)

if [[ -n "${GO2_MOUNT_CALIBRATION_ROOT:-}" ]]; then
  command+=(
    --mount-calibration-root "${GO2_MOUNT_CALIBRATION_ROOT}"
    --robot-id "${GO2_ROBOT_ID:-}"
    --sensor-id "${GO2_LIDAR_SENSOR_ID:-}"
  )
fi

if [[ -n "${GO2_MOUNT_CALIBRATION:-}" ]]; then
  command+=(
    --mount-calibration "${GO2_MOUNT_CALIBRATION}"
  )
  if [[ -z "${GO2_MOUNT_CALIBRATION_ROOT:-}" ]]; then
    command+=(
      --robot-id "${GO2_ROBOT_ID:-}"
      --sensor-id "${GO2_LIDAR_SENSOR_ID:-}"
    )
  fi
fi

exec "${command[@]}"
