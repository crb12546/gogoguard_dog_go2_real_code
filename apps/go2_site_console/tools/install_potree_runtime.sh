#!/usr/bin/env bash
set -euo pipefail

repository_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
node_root="${GO2_SITE_CONSOLE_NODE_ROOT:-/opt/go2/site-console-node}"

potree_tag="1.8.2"
potree_commit="3013577379b5c8530ebca3cdc980f7585ae2320f"
potree_archive_url="https://codeload.github.com/potree/potree/tar.gz/refs/tags/1.8.2"
potree_archive_sha256="b5b36a549f4d8ae426f6a50c5cd47b2839156d1ddd3277bb06e6eb2993050f0a"
potree_archive_root="potree-1.8.2"

destination="${1:-}"
archive_input="${2:-}"
if [[ $# -lt 1 || $# -gt 2 || -z "${destination}" || "${destination}" != /* || "${destination}" == "/" ]]; then
  echo "usage: $0 /absolute/path/to/potree-runtime [/absolute/potree-archive.tar.gz]" >&2
  exit 2
fi
if [[ -n "${archive_input}" && ( "${archive_input}" != /* || ! -f "${archive_input}" ) ]]; then
  echo "Potree archive must be an existing absolute file: ${archive_input}" >&2
  exit 2
fi
if [[ -e "${destination}" ]]; then
  echo "refusing to overwrite existing destination: ${destination}" >&2
  exit 2
fi

"${repository_root}/tools/install_site_console_node.sh" "$node_root"
export PATH="$node_root/bin:$PATH"
export COREPACK_HOME="$node_root/share/corepack"

destination_parent="$(dirname "${destination}")"
mkdir -p "${destination_parent}"
source_worktree="$(mktemp -d /tmp/go2-potree-source.XXXXXX)"
runtime_staging="$(mktemp -d "${destination_parent}/.potree-runtime.XXXXXX")"

cleanup() {
  if [[ -n "${source_worktree:-}" && -d "${source_worktree}" ]]; then
    rm -rf -- "${source_worktree}"
  fi
  if [[ -n "${runtime_staging:-}" && -d "${runtime_staging}" ]]; then
    rm -rf -- "${runtime_staging}"
  fi
}
trap cleanup EXIT

source_archive="${archive_input:-${source_worktree}/potree.tar.gz}"
if [[ -z "${archive_input}" ]]; then
  curl -fL \
    --retry 4 \
    --retry-all-errors \
    --connect-timeout 15 \
    --max-time 1800 \
    -o "${source_archive}" \
    "${potree_archive_url}"
fi
actual_archive_sha256="$(sha256sum "${source_archive}" | awk '{print $1}')"
if [[ "${actual_archive_sha256}" != "${potree_archive_sha256}" ]]; then
  echo "Potree source archive mismatch: ${actual_archive_sha256}" >&2
  exit 1
fi
tar -xzf "${source_archive}" -C "${source_worktree}"
potree_source="${source_worktree}/${potree_archive_root}"
test -f "${potree_source}/package.json"
test -f "${potree_source}/LICENSE"

(
  cd "${potree_source}"
  "$node_root/bin/npm" ci --ignore-scripts
  "$node_root/bin/npm" run build
)

test -f "${potree_source}/build/potree/potree.js"
test -f "${potree_source}/build/potree/potree.css"
test -f "${potree_source}/libs/three.js/build/three.module.js"

cp -a "${potree_source}/build" "${runtime_staging}/build"
cp -a "${potree_source}/libs" "${runtime_staging}/libs"
cp -a "${potree_source}/LICENSE" "${runtime_staging}/LICENSE"
cp -a "$(dirname "$0")/../config/potree-runtime-lock.json" "${runtime_staging}/go2-vendor-lock.json"

python3 - "${runtime_staging}" "${potree_tag}" "${potree_commit}" <<'PY'
import hashlib
import json
import sys
from pathlib import Path


root = Path(sys.argv[1]).resolve()
source = {"tag": sys.argv[2], "commit": sys.argv[3]}
files = []
runtime_paths = [path for path in root.rglob("*") if path.is_file() or path.is_symlink()]
for path in sorted(runtime_paths, key=lambda value: value.relative_to(root).as_posix()):
    if path.is_symlink():
        raise SystemExit("Potree runtime cannot contain symlinks: %s" % path)
    if not path.is_file():
        continue
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        while True:
            chunk = handle.read(1024 * 1024)
            if not chunk:
                break
            digest.update(chunk)
    files.append(
        {
            "path": path.relative_to(root).as_posix(),
            "size": path.stat().st_size,
            "sha256": digest.hexdigest(),
        }
    )
identity = json.dumps(
    {"source": source, "files": files},
    ensure_ascii=False,
    sort_keys=True,
    separators=(",", ":"),
    allow_nan=False,
).encode("utf-8")
manifest = {
    "schema": "go2.potree_runtime_manifest.v1",
    "source": source,
    "files": files,
    "contentSha256": hashlib.sha256(identity).hexdigest(),
}
(root / "go2-runtime-manifest.json").write_text(
    json.dumps(manifest, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False)
    + "\n",
    encoding="utf-8",
)
PY

mv "${runtime_staging}" "${destination}"
runtime_staging=""
echo "Potree runtime installed at ${destination}"
