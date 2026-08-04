#!/usr/bin/env bash
set -euo pipefail

readonly SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly REPOSITORY_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
readonly VERIFIER="${SCRIPT_DIR}/verify_geospatial_environment.py"

usage() {
  echo "usage: $0 [--lock /absolute/toolchain.lock.json] [--explicit /absolute/linux-64.explicit.txt] /absolute/geospatial-environment" >&2
}

lock_file="${REPOSITORY_ROOT}/dependencies/geospatial_toolchain.lock.json"
explicit_file="${REPOSITORY_ROOT}/dependencies/geospatial-linux-64.explicit.txt"
environment_root=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --lock)
      lock_file="${2:-}"
      shift 2
      ;;
    --explicit)
      explicit_file="${2:-}"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    -* )
      usage
      exit 2
      ;;
    *)
      if [[ -n "$environment_root" ]]; then
        usage
        exit 2
      fi
      environment_root="$1"
      shift
      ;;
  esac
done
if [[ "${environment_root}" != /* || "${environment_root}" = "/" \
  || "$lock_file" != /* || "$explicit_file" != /* ]]; then
  usage
  exit 2
fi
if [[ ! -f "$lock_file" || -L "$lock_file" \
  || ! -f "$explicit_file" || -L "$explicit_file" \
  || ! -f "$VERIFIER" || -L "$VERIFIER" ]]; then
  echo "geospatial lock, explicit package list, or verifier is missing" >&2
  exit 78
fi
readonly LOCK="$(realpath "$lock_file")"
readonly EXPLICIT="$(realpath "$explicit_file")"
if [[ "$(uname -s)" != "Linux" || "$(uname -m)" != "x86_64" ]]; then
  echo "geospatial environment requires x86_64 Linux" >&2
  exit 78
fi
readonly EXPECTED_OPERATING_SYSTEM="$(
  /usr/bin/python3 - "$LOCK" <<'PY'
import json
import sys

value = json.load(open(sys.argv[1], encoding="utf-8"))
print(value.get("operatingSystem", ""))
PY
)"
readonly EXPECTED_UBUNTU_VERSION="${EXPECTED_OPERATING_SYSTEM#Ubuntu }"
if [[ "$EXPECTED_OPERATING_SYSTEM" != "Ubuntu ${EXPECTED_UBUNTU_VERSION}" \
  || -z "$EXPECTED_UBUNTU_VERSION" ]]; then
  echo "geospatial lock has an invalid operating-system contract" >&2
  exit 78
fi
# shellcheck disable=SC1091
source /etc/os-release
if [[ "${ID:-}" != "ubuntu" || "${VERSION_ID:-}" != "$EXPECTED_UBUNTU_VERSION" ]]; then
  echo "geospatial environment requires ${EXPECTED_OPERATING_SYSTEM}" >&2
  exit 78
fi

receipt="${environment_root}/share/go2-dependency-locks/geospatial.json"
if [[ -f "${receipt}" ]]; then
  /usr/bin/python3 "${VERIFIER}" verify \
    --lock "${LOCK}" \
    --explicit "${EXPLICIT}" \
    --environment-root "${environment_root}" \
    --runtime-probe
  echo "reusing verified geospatial environment at ${environment_root}"
  exit 0
fi
if [[ -e "${environment_root}" || -L "${environment_root}" ]]; then
  echo "refusing to overwrite geospatial environment without a verified receipt" >&2
  exit 78
fi

mapfile -t bootstrap < <(
  /usr/bin/python3 - "${LOCK}" <<'PY'
import json
import sys

value = json.load(open(sys.argv[1], encoding="utf-8"))["micromamba"]
print(value["version"])
print(value["url"])
print(value["archiveSha256"])
PY
)
if [[ ${#bootstrap[@]} -ne 3 ]]; then
  echo "invalid micromamba bootstrap lock" >&2
  exit 78
fi
readonly MICROMAMBA_VERSION="${bootstrap[0]}"
readonly MICROMAMBA_URL="${bootstrap[1]}"
readonly MICROMAMBA_ARCHIVE_SHA256="${bootstrap[2]}"
readonly WORK_DIR="$(mktemp -d /tmp/go2-geospatial-install.XXXXXX)"
created_final=0
cleanup() {
  status=$?
  rm -rf -- "${WORK_DIR}"
  if [[ $status -ne 0 && $created_final -eq 1 && -d "${environment_root}" ]]; then
    rm -rf -- "${environment_root}"
  fi
  exit "$status"
}
trap cleanup EXIT

curl -fsSL "${MICROMAMBA_URL}" -o "${WORK_DIR}/micromamba.tar.bz2"
actual_archive_sha256="$(sha256sum "${WORK_DIR}/micromamba.tar.bz2" | awk '{print $1}')"
if [[ "${actual_archive_sha256}" != "${MICROMAMBA_ARCHIVE_SHA256}" ]]; then
  echo "micromamba ${MICROMAMBA_VERSION} archive hash mismatch" >&2
  exit 78
fi
tar -xjf "${WORK_DIR}/micromamba.tar.bz2" -C "${WORK_DIR}" bin/micromamba
test -x "${WORK_DIR}/bin/micromamba"
test "$("${WORK_DIR}/bin/micromamba" --version)" = "${MICROMAMBA_VERSION}"

created_final=1
MAMBA_ROOT_PREFIX="${WORK_DIR}/root-prefix" \
  "${WORK_DIR}/bin/micromamba" --no-rc create --yes \
  --prefix "${environment_root}" \
  --file "${EXPLICIT}"

/usr/bin/python3 "${VERIFIER}" seal \
  --lock "${LOCK}" \
  --explicit "${EXPLICIT}" \
  --environment-root "${environment_root}"
/usr/bin/python3 "${VERIFIER}" verify \
  --lock "${LOCK}" \
  --explicit "${EXPLICIT}" \
  --environment-root "${environment_root}" \
  --runtime-probe
created_final=0

echo "installed verified PDAL/GDAL environment at ${environment_root}"
