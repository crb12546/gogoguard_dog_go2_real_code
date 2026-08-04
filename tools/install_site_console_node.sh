#!/usr/bin/env bash
set -euo pipefail

readonly SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly REPOSITORY_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
readonly LOCK_FILE="${REPOSITORY_ROOT}/dependencies/site_console_frontend.lock.json"

destination="${1:-}"
if [[ $# -ne 1 || "$destination" != /* || "$destination" = "/" ]]; then
  echo "usage: $0 /absolute/site-console-node" >&2
  exit 2
fi
if [[ ! -f "$LOCK_FILE" ]]; then
  echo "Site Console frontend toolchain lock is missing" >&2
  exit 78
fi
if [[ "$(uname -s)" != "Linux" || ! -f /etc/os-release ]]; then
  echo "Site Console toolchain must be installed on Linux" >&2
  exit 78
fi
# shellcheck disable=SC1091
source /etc/os-release
if [[ "${VERSION_ID:-}" != "22.04" ]]; then
  echo "Site Console mapping-host toolchain requires Ubuntu 22.04" >&2
  exit 78
fi

lock_value() {
  python3 - "$LOCK_FILE" "$1" <<'PY'
import json
import sys

value = json.load(open(sys.argv[1], encoding="utf-8"))
for key in sys.argv[2].split("."):
    value = value[key]
if not isinstance(value, (str, int, float)):
    raise SystemExit("lock value is not scalar: %s" % sys.argv[2])
print(value)
PY
}

case "$(uname -m)" in
  x86_64)
    architecture="x86_64"
    ;;
  aarch64)
    architecture="aarch64"
    ;;
  *)
    echo "Site Console toolchain supports only x86_64 or aarch64 Linux" >&2
    exit 78
    ;;
esac

readonly NODE_VERSION="$(lock_value node.version)"
readonly NODE_URL="$(lock_value node.archives.${architecture}.url)"
readonly NODE_ROOT_NAME="$(lock_value node.archives.${architecture}.root)"
readonly NODE_SHA256="$(lock_value node.archives.${architecture}.sha256)"
readonly PNPM_VERSION="$(lock_value pnpm.version)"
readonly RECEIPT="${destination}/share/go2-dependency-locks/site-console-node.json"

verify_installed() {
  if [[ ! -x "$destination/bin/node" || ! -x "$destination/bin/corepack" \
    || ! -f "$RECEIPT" || -L "$RECEIPT" ]]; then
    return 1
  fi
  export PATH="$destination/bin:$PATH"
  export COREPACK_HOME="$destination/share/corepack"
  python3 - \
    "$LOCK_FILE" "$RECEIPT" "$destination/bin/node" "$destination/bin/corepack" \
    "$NODE_VERSION" "$PNPM_VERSION" "$architecture" <<'PY'
import hashlib
import json
import subprocess
import sys
from pathlib import Path


def digest(filename):
    value = hashlib.sha256()
    with Path(filename).open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


lock, receipt, node, corepack, node_version, pnpm_version, architecture = sys.argv[1:]
value = json.loads(Path(receipt).read_text(encoding="utf-8"))
if value.get("schema") != "go2.site_console_node_installation.v1":
    raise SystemExit("invalid Site Console Node receipt")
if value.get("lockSha256") != digest(lock):
    raise SystemExit("Site Console Node lock changed")
if value.get("architecture") != architecture:
    raise SystemExit("Site Console Node architecture changed")
if value.get("nodeSha256") != digest(node) or value.get("corepackSha256") != digest(corepack):
    raise SystemExit("Site Console Node toolchain bytes changed")
if subprocess.check_output([node, "--version"], text=True).strip() != "v" + node_version:
    raise SystemExit("Site Console Node version changed")
if subprocess.check_output([corepack, "pnpm", "--version"], text=True).strip() != pnpm_version:
    raise SystemExit("Site Console pnpm version changed")
PY
}

if [[ -e "$destination" || -L "$destination" ]]; then
  if verify_installed; then
    echo "reusing verified Site Console Node toolchain at $destination"
    exit 0
  fi
  echo "refusing to overwrite unverified Site Console Node toolchain: $destination" >&2
  exit 78
fi

destination_parent="$(dirname "$destination")"
install -d -m 0755 "$destination_parent"
readonly WORK_DIR="$(mktemp -d /tmp/go2-site-console-node.XXXXXX)"
readonly STAGING="$(mktemp -d "${destination_parent}/.site-console-node.XXXXXX")"
cleanup() {
  if [[ "$WORK_DIR" = /tmp/go2-site-console-node.* && -d "$WORK_DIR" ]]; then
    rm -rf -- "$WORK_DIR"
  fi
  if [[ "$STAGING" = "${destination_parent}"/.site-console-node.* \
    && -d "$STAGING" ]]; then
    rm -rf -- "$STAGING"
  fi
}
trap cleanup EXIT

curl -fL \
  --retry 4 \
  --retry-all-errors \
  --connect-timeout 15 \
  --max-time 1800 \
  -o "$WORK_DIR/node.tar.xz" \
  "$NODE_URL"
if [[ "$(sha256sum "$WORK_DIR/node.tar.xz" | awk '{print $1}')" != "$NODE_SHA256" ]]; then
  echo "Node archive differs from the frontend toolchain lock" >&2
  exit 78
fi
tar -xJf "$WORK_DIR/node.tar.xz" -C "$WORK_DIR"
cp -a "$WORK_DIR/$NODE_ROOT_NAME/." "$STAGING/"
export PATH="$STAGING/bin:$PATH"
export COREPACK_HOME="$STAGING/share/corepack"
corepack install --global "pnpm@${PNPM_VERSION}"
if [[ "$(node --version)" != "v${NODE_VERSION}" \
  || "$(corepack pnpm --version)" != "$PNPM_VERSION" ]]; then
  echo "installed frontend toolchain versions differ from lock" >&2
  exit 78
fi

install -d -m 0755 "$STAGING/share/go2-dependency-locks"
python3 - \
  "$LOCK_FILE" "$STAGING/bin/node" "$STAGING/bin/corepack" \
  "$STAGING/share/go2-dependency-locks/site-console-node.json" \
  "$NODE_VERSION" "$PNPM_VERSION" "$architecture" <<'PY'
import hashlib
import json
import os
import sys
import tempfile
from pathlib import Path


def digest(filename):
    value = hashlib.sha256()
    with Path(filename).open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


lock, node, corepack, receipt, node_version, pnpm_version, architecture = sys.argv[1:]
value = {
    "schema": "go2.site_console_node_installation.v1",
    "lockSha256": digest(lock),
    "architecture": architecture,
    "nodeVersion": node_version,
    "pnpmVersion": pnpm_version,
    "nodeSha256": digest(node),
    "corepackSha256": digest(corepack),
}
target = Path(receipt)
descriptor, temporary = tempfile.mkstemp(prefix=".receipt.", dir=str(target.parent))
with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
    json.dump(value, handle, ensure_ascii=False, sort_keys=True, indent=2)
    handle.write("\n")
    handle.flush()
    os.fsync(handle.fileno())
os.replace(temporary, target)
target.chmod(0o444)
PY

mv "$STAGING" "$destination"
verify_installed
echo "installed verified Site Console Node toolchain at $destination"
