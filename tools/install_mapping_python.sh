#!/usr/bin/env bash
set -euo pipefail

readonly SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly REPOSITORY_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
readonly DEFAULT_REQUIREMENTS="${REPOSITORY_ROOT}/dependencies/mapping_python_cp310_x86_64.txt"
readonly VERIFIER="${SCRIPT_DIR}/verify_mapping_python.py"

usage() {
  echo "usage: $0 [--requirements /absolute/lock.txt] [--os-version 22.04|24.04] [--python-prefix 3.10.|3.12.] /absolute/mapping-python" >&2
}

environment_root=""
requirements="$DEFAULT_REQUIREMENTS"
os_version="22.04"
python_prefix="3.10."
while [[ $# -gt 0 ]]; do
  case "$1" in
    --requirements)
      requirements="${2:-}"
      shift 2
      ;;
    --os-version)
      os_version="${2:-}"
      shift 2
      ;;
    --python-prefix)
      python_prefix="${2:-}"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    -*)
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
if [[ "$environment_root" != /* || "$environment_root" = "/" \
  || "$requirements" != /* || "$requirements" = "/" \
  || ! "$os_version" =~ ^[0-9]+\.[0-9]+$ \
  || ! "$python_prefix" =~ ^[0-9]+\.[0-9]+\.$ ]]; then
  usage
  exit 2
fi
if [[ ! -f "$requirements" || -L "$requirements" ]]; then
  echo "mapping Python wheel lock is missing" >&2
  exit 78
fi
readonly REQUIREMENTS="$(realpath "$requirements")"
if [[ "$(uname -s)" != "Linux" || "$(uname -m)" != "x86_64" ]]; then
  echo "mapping Python wheel lock supports only x86_64 Linux" >&2
  exit 78
fi
# shellcheck disable=SC1091
source /etc/os-release
if [[ "${VERSION_ID:-}" != "$os_version" ]]; then
  echo "mapping Python environment requires Ubuntu ${os_version}" >&2
  exit 78
fi
if [[ "$(/usr/bin/python3 -c 'import platform; print(platform.python_version())')" != "${python_prefix}"* ]]; then
  echo "mapping Python environment requires Ubuntu CPython ${python_prefix%.}" >&2
  exit 78
fi

receipt="${environment_root}/share/go2-dependency-locks/mapping-python.json"
if [[ -f "$receipt" ]]; then
  env -u PYTHONHOME -u PYTHONPATH PYTHONNOUSERSITE=1 \
    /usr/bin/python3 "$VERIFIER" verify \
    --requirements "$REQUIREMENTS" \
    --environment-root "$environment_root" \
    --python-prefix "$python_prefix"
  echo "reusing verified mapping Python environment at $environment_root"
  exit 0
fi
if [[ -e "$environment_root" || -L "$environment_root" ]]; then
  echo "refusing to overwrite mapping Python without a verified receipt" >&2
  exit 78
fi

/usr/bin/python3 -m venv "$environment_root"
env -u PYTHONHOME -u PYTHONPATH PYTHONNOUSERSITE=1 \
  "$environment_root/bin/python" -m pip install \
  --disable-pip-version-check \
  --only-binary=:all: \
  --require-hashes \
  --requirement "$REQUIREMENTS"
env -u PYTHONHOME -u PYTHONPATH PYTHONNOUSERSITE=1 \
  "$environment_root/bin/python" -m pip check
env -u PYTHONHOME -u PYTHONPATH PYTHONNOUSERSITE=1 \
  /usr/bin/python3 "$VERIFIER" seal \
  --requirements "$REQUIREMENTS" \
  --environment-root "$environment_root" \
  --python-prefix "$python_prefix"
env -u PYTHONHOME -u PYTHONPATH PYTHONNOUSERSITE=1 \
  /usr/bin/python3 "$VERIFIER" verify \
  --requirements "$REQUIREMENTS" \
  --environment-root "$environment_root" \
  --python-prefix "$python_prefix"

echo "installed verified mapping Python environment at $environment_root"
