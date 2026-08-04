#!/usr/bin/env bash
set -euo pipefail

readonly REPOSITORY="https://github.com/potree/PotreeConverter.git"
readonly COMMIT="d9387d52807bf8936fe98096b9992ea13b50ba94"
readonly SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly REPOSITORY_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
readonly LOCK="${REPOSITORY_ROOT}/dependencies/potree_converter.lock.json"
readonly VERIFIER="${SCRIPT_DIR}/verify_potree_converter.py"

if [[ $# -ne 1 || "$1" != /* || "$1" == "/" ]]; then
  echo "usage: $0 /absolute/install/prefix" >&2
  exit 2
fi

readonly INSTALL_PREFIX="$1"
readonly RECEIPT="${INSTALL_PREFIX}/share/potree-converter/go2-installation.json"
readonly SOURCE_CACHE="${GO2_POTREE_SOURCE_CACHE:-}"
if [[ "$(uname -s)" != "Linux" || "$(uname -m)" != "x86_64" ]]; then
  echo "PotreeConverter production installation requires x86_64 Linux" >&2
  exit 78
fi
if [[ -n "$SOURCE_CACHE" \
  && ( "$SOURCE_CACHE" != /* || ! -d "$SOURCE_CACHE" || -L "$SOURCE_CACHE" ) ]]; then
  echo "PotreeConverter source cache is unsafe" >&2
  exit 78
fi
if [[ -f "${RECEIPT}" ]]; then
  /usr/bin/python3 "${VERIFIER}" verify \
    --lock "${LOCK}" \
    --installation-root "${INSTALL_PREFIX}" \
    --runtime-probe
  echo "reusing verified PotreeConverter at ${INSTALL_PREFIX}"
  exit 0
fi
if [[ -e "${INSTALL_PREFIX}" || -L "${INSTALL_PREFIX}" ]]; then
  echo "refusing to overwrite PotreeConverter without a verified receipt" >&2
  exit 78
fi

readonly WORK_DIR="$(mktemp -d /tmp/go2-potree-converter-install.XXXXXX)"
created_final=0
cleanup() {
  status=$?
  rm -rf -- "$WORK_DIR"
  if [[ $status -ne 0 && $created_final -eq 1 && -d "${INSTALL_PREFIX}" ]]; then
    rm -rf -- "${INSTALL_PREFIX}"
  fi
  exit "$status"
}
trap cleanup EXIT

if [[ -n "$SOURCE_CACHE" ]]; then
  test "$(git -C "$SOURCE_CACHE" rev-parse "$COMMIT^{commit}")" = "$COMMIT"
  git -C "$SOURCE_CACHE" diff --quiet "$COMMIT" -- \
    CMakeLists.txt LICENSE README.md Converter
  test -z "$(git -C "$SOURCE_CACHE" status --porcelain --untracked-files=all -- \
    CMakeLists.txt LICENSE README.md Converter)"
  test -z "$(find "$SOURCE_CACHE/Converter" \
    \( -type l -o \( ! -type d ! -type f \) \) -print -quit)"
  mkdir "$WORK_DIR/source"
  tar -C "$SOURCE_CACHE" -cf - CMakeLists.txt LICENSE README.md Converter \
    | tar -x -C "$WORK_DIR/source"
else
  git clone --depth 1 --single-branch --branch 2.1.1 \
    "$REPOSITORY" "$WORK_DIR/source"
  git -C "$WORK_DIR/source" checkout --detach "$COMMIT"
fi
test -f "$WORK_DIR/source/CMakeLists.txt"
test -f "$WORK_DIR/source/LICENSE"
test -f "$WORK_DIR/source/README.md"
test -d "$WORK_DIR/source/Converter"
# The locked worker never uses PotreeConverter's optional --generate-page
# mode.  Upstream nevertheless has an unconditional post-build copy for its
# page template, so an empty private build directory is sufficient and keeps
# the runtime installation free of the unrelated web example assets.
mkdir -p "$WORK_DIR/source/resources/page_template"

cmake -S "$WORK_DIR/source" -B "$WORK_DIR/build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_BUILD_RPATH_USE_ORIGIN=ON
cmake --build "$WORK_DIR/build" --parallel
test -x "$WORK_DIR/build/PotreeConverter"
test -f "$WORK_DIR/build/liblaszip.so"

created_final=1
install -d "$INSTALL_PREFIX/bin" "$INSTALL_PREFIX/share/potree-converter"
install -m 0755 "$WORK_DIR/build/PotreeConverter" "$INSTALL_PREFIX/bin/PotreeConverter"
install -m 0755 "$WORK_DIR/build/liblaszip.so" "$INSTALL_PREFIX/bin/liblaszip.so"
install -m 0644 "$WORK_DIR/source/LICENSE" "$INSTALL_PREFIX/share/potree-converter/LICENSE"
install -m 0644 \
  "${LOCK}" \
  "$INSTALL_PREFIX/share/potree-converter/go2-vendor-lock.json"
/usr/bin/python3 "${VERIFIER}" seal \
  --lock "${LOCK}" \
  --installation-root "${INSTALL_PREFIX}"
/usr/bin/python3 "${VERIFIER}" verify \
  --lock "${LOCK}" \
  --installation-root "${INSTALL_PREFIX}" \
  --runtime-probe
if readelf -d "$INSTALL_PREFIX/bin/PotreeConverter" | grep -Fq "$WORK_DIR"; then
  echo "PotreeConverter retained a temporary build RUNPATH" >&2
  exit 78
fi
created_final=0

echo "PotreeConverter $COMMIT installed at $INSTALL_PREFIX/bin/PotreeConverter"
