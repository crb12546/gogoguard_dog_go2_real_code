#!/usr/bin/env bash
set -euo pipefail

canonical_repository="/opt/go2/gogoguard_dog_go2_real_code"
repository_root="${GO2_REPOSITORY_ROOT:-${canonical_repository}}"
mapping_environment="${GO2_MAPPING_ENV_FILE:-/etc/go2/mapping-worker.env}"
mapping_python_root="${GO2_MAPPING_PYTHON_ROOT:-/opt/go2/mapping-python}"
mapping_python="${GO2_MAPPING_PYTHON:-${mapping_python_root}/bin/python}"
if [[ "$repository_root" != "$canonical_repository" ]]; then
  echo "mapping services require the canonical repository path" >&2
  exit 78
fi

/usr/bin/python3 "${canonical_repository}/tools/verify_mapping_host_configuration.py" verify \
  --env "${mapping_environment}" \
  --scope release \
  --service-home "${HOME:-/var/lib/go2mapping}" \
  --runtime

/usr/bin/python3 "${repository_root}/tools/verify_mapping_python.py" verify \
  --requirements "${repository_root}/dependencies/mapping_python_cp310_x86_64.txt" \
  --environment-root "${mapping_python_root}"
if [[ "$(realpath "${mapping_python}")" != "$(realpath "${mapping_python_root}/bin/python")" ]]; then
  echo "GO2_MAPPING_PYTHON must resolve to the sealed environment Python" >&2
  exit 78
fi

exec "${mapping_python}" -m go2_mapping_pipeline run-release-worker \
  --root /data/go2/release \
  --map-root /data/go2/maps \
  --validation-input-root /data/go2/validation-inputs \
  --poll-interval-s "${GO2_MAPPING_POLL_INTERVAL_S:-2}"
