#!/usr/bin/env bash
set -euo pipefail

readonly SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly REPOSITORY_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
readonly SOURCE_ROOT="${REPOSITORY_ROOT}/apps/go2_site_console/frontend"
readonly LOCK_FILE="${REPOSITORY_ROOT}/dependencies/site_console_frontend.lock.json"
readonly VERIFIER="${SCRIPT_DIR}/verify_site_console_frontend.py"
readonly NODE_INSTALLER="${SCRIPT_DIR}/install_site_console_node.sh"

destination="${1:-}"
if [[ $# -ne 1 || "$destination" != /* || "$destination" = "/" ]]; then
  echo "usage: $0 /absolute/site-console-frontend" >&2
  exit 2
fi
if [[ ! -f "$LOCK_FILE" || ! -f "$VERIFIER" ]]; then
  echo "Site Console frontend lock or verifier is missing" >&2
  exit 78
fi
readonly NODE_ROOT="${GO2_SITE_CONSOLE_NODE_ROOT:-/opt/go2/site-console-node}"
"$NODE_INSTALLER" "$NODE_ROOT"

if [[ -f "$destination/go2-site-console-build.json" ]]; then
  python3 "$VERIFIER" verify \
    --lock "$LOCK_FILE" \
    --source-root "$SOURCE_ROOT" \
    --static-root "$destination"
  echo "reusing verified Site Console frontend at $destination"
  exit 0
fi
if [[ -e "$destination" || -L "$destination" ]]; then
  echo "refusing to overwrite frontend without a verified receipt: $destination" >&2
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

readonly PNPM_VERSION="$(lock_value pnpm.version)"

destination_parent="$(dirname "$destination")"
install -d -m 0755 "$destination_parent"
readonly WORK_DIR="$(mktemp -d /tmp/go2-site-console-build.XXXXXX)"
readonly STAGING="$(mktemp -d "${destination_parent}/.site-console-frontend.XXXXXX")"
cleanup() {
  if [[ "$WORK_DIR" = /tmp/go2-site-console-build.* && -d "$WORK_DIR" ]]; then
    rm -rf -- "$WORK_DIR"
  fi
  if [[ "$STAGING" = "${destination_parent}"/.site-console-frontend.* \
    && -d "$STAGING" ]]; then
    rm -rf -- "$STAGING"
  fi
}
trap cleanup EXIT

rsync -a \
  --exclude node_modules \
  --exclude dist \
  --exclude '*.tsbuildinfo' \
  --exclude vite.config.js \
  --exclude vite.config.d.ts \
  "$SOURCE_ROOT/" "$WORK_DIR/source/"

export PATH="$NODE_ROOT/bin:$PATH"
export COREPACK_HOME="$NODE_ROOT/share/corepack"
export PNPM_HOME="$WORK_DIR/pnpm-home"
export XDG_CACHE_HOME="$WORK_DIR/cache"
if [[ "$(corepack pnpm --version)" != "$PNPM_VERSION" ]]; then
  echo "Corepack resolved a pnpm version outside the frontend lock" >&2
  exit 78
fi
(
  cd "$WORK_DIR/source"
  corepack pnpm install --frozen-lockfile --ignore-scripts
  corepack pnpm run build
)

test -f "$WORK_DIR/source/dist/index.html"
test -f "$WORK_DIR/source/dist/potree-comparison.html"
cp -a "$WORK_DIR/source/dist/." "$STAGING/"
mv "$STAGING" "$destination"

python3 "$VERIFIER" seal \
  --lock "$LOCK_FILE" \
  --source-root "$SOURCE_ROOT" \
  --static-root "$destination"
python3 "$VERIFIER" verify \
  --lock "$LOCK_FILE" \
  --source-root "$SOURCE_ROOT" \
  --static-root "$destination"

echo "installed verified Site Console frontend at $destination"
