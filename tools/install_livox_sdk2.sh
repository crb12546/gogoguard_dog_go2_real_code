#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 || "$1" != /* ]]; then
  echo "usage: $0 /absolute/install/prefix" >&2
  exit 2
fi

readonly INSTALL_PREFIX="$1"
readonly REPOSITORY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly SOURCE_ROOT="$REPOSITORY_ROOT/src/Livox-SDK2"
readonly RECEIPT_DIR="$INSTALL_PREFIX/share/go2-dependency-locks"
readonly RECEIPT="$RECEIPT_DIR/livox_sdk2.source-sha256"
readonly SOURCE_SHA256="$(
  cd "$SOURCE_ROOT"
  while IFS= read -r -d '' source_file; do
    printf '%s  %s\n' \
      "$(sha256sum "$source_file" | awk '{print $1}')" \
      "$source_file"
  done < <(find . -type f -print0 | LC_ALL=C sort -z) \
    | sha256sum | awk '{print $1}'
)"
if [[ -f "$INSTALL_PREFIX/lib/liblivox_lidar_sdk_shared.so" \
   && -f "$INSTALL_PREFIX/include/livox_lidar_api.h" \
   && -f "$RECEIPT" \
   && "$(<"$RECEIPT")" = "$SOURCE_SHA256" ]]; then
  echo "reusing locked vendored Livox-SDK2 $SOURCE_SHA256 at $INSTALL_PREFIX"
  exit 0
fi
readonly WORK_DIR="$(mktemp -d /tmp/go2-livox-sdk2-install.XXXXXX)"
cleanup() {
  rm -rf -- "$WORK_DIR"
}
trap cleanup EXIT

test -f "$SOURCE_ROOT/CMakeLists.txt"
test -f "$SOURCE_ROOT/include/livox_lidar_api.h"
cmake -S "$SOURCE_ROOT" -B "$WORK_DIR/build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$INSTALL_PREFIX"
cmake --build "$WORK_DIR/build" --parallel
cmake --install "$WORK_DIR/build"

test -f "$INSTALL_PREFIX/lib/liblivox_lidar_sdk_shared.so"
test -f "$INSTALL_PREFIX/include/livox_lidar_api.h"
install -d -m 0755 "$RECEIPT_DIR"
printf '%s\n' "$SOURCE_SHA256" >"$RECEIPT.tmp"
mv -f "$RECEIPT.tmp" "$RECEIPT"
echo "vendored Livox-SDK2 installed at $INSTALL_PREFIX"
