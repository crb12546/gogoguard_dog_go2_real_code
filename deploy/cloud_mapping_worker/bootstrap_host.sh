#!/usr/bin/env bash
set -euo pipefail

readonly SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly PACKAGE_FILE="${SCRIPT_DIR}/apt-packages.txt"
readonly ROS_APT_SOURCE_VERSION="1.2.0"
readonly ROS_APT_SOURCE_URL="https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.2.0/ros2-apt-source_1.2.0.noble_all.deb"
readonly ROS_APT_SOURCE_SHA256="0804d9b13db770eb87019be414cd78378835228ad5fa801fc88758596dd8f7e5"
readonly ROS_APT_MIRROR="https://mirrors.aliyun.com/ros2/ubuntu"
readonly DATA_ROOT="/data/go2"
readonly SWAP_FILE="${DATA_ROOT}/.mapping-worker.swap"
readonly SWAP_SIZE_GIB="16"
readonly SERVICE_USER="go2mapping"
readonly SERVICE_GROUP="go2mapping"

if [[ "$(id -u)" -ne 0 ]]; then
  echo "cloud mapping bootstrap must run as root" >&2
  exit 77
fi
if [[ "$(uname -s)" != "Linux" || "$(uname -m)" != "x86_64" ]]; then
  echo "cloud mapping worker requires Linux x86_64" >&2
  exit 78
fi
# shellcheck disable=SC1091
source /etc/os-release
if [[ "${ID:-}" != "ubuntu" || "${VERSION_ID:-}" != "24.04" ]]; then
  echo "cloud mapping worker requires Ubuntu 24.04" >&2
  exit 78
fi
if [[ ! -f "$PACKAGE_FILE" || -L "$PACKAGE_FILE" ]]; then
  echo "cloud mapping package manifest is missing" >&2
  exit 78
fi
if ! mountpoint -q "$DATA_ROOT"; then
  echo "$DATA_ROOT must be a real mounted data disk" >&2
  exit 78
fi
if [[ "$(findmnt -n -o FSTYPE --target "$DATA_ROOT")" != "ext4" ]]; then
  echo "$DATA_ROOT must use ext4" >&2
  exit 78
fi

timedatectl set-timezone Asia/Shanghai

work_dir="$(mktemp -d /tmp/go2-cloud-bootstrap.XXXXXX)"
cleanup() {
  if [[ "$work_dir" = /tmp/go2-cloud-bootstrap.* && -d "$work_dir" ]]; then
    rm -rf -- "$work_dir"
  fi
}
trap cleanup EXIT

if [[ -f /etc/apt/sources.list.d/ros2.sources ]]; then
  sed -i \
    "s#http://packages.ros.org/ros2/ubuntu#${ROS_APT_MIRROR}#" \
    /etc/apt/sources.list.d/ros2.sources
fi
apt-get update
apt-get install -y ca-certificates curl
curl -fL --retry 4 --retry-all-errors \
  --connect-timeout 15 --max-time 600 \
  -o "$work_dir/ros2-apt-source.deb" "$ROS_APT_SOURCE_URL"
if [[ "$(sha256sum "$work_dir/ros2-apt-source.deb" | awk '{print $1}')" \
  != "$ROS_APT_SOURCE_SHA256" ]]; then
  echo "ROS apt source ${ROS_APT_SOURCE_VERSION} hash mismatch" >&2
  exit 78
fi
dpkg -i "$work_dir/ros2-apt-source.deb"
sed -i \
  "s#http://packages.ros.org/ros2/ubuntu#${ROS_APT_MIRROR}#" \
  /etc/apt/sources.list.d/ros2.sources
if ! grep -Fqx "URIs: ${ROS_APT_MIRROR}" /etc/apt/sources.list.d/ros2.sources; then
  echo "ROS apt mirror configuration failed" >&2
  exit 78
fi
apt-get update
mapfile -t packages < <(sed -e '/^[[:space:]]*#/d' -e '/^[[:space:]]*$/d' "$PACKAGE_FILE")
if [[ ${#packages[@]} -eq 0 ]]; then
  echo "cloud mapping package manifest is empty" >&2
  exit 78
fi
DEBIAN_FRONTEND=noninteractive apt-get install -y "${packages[@]}"

if ! getent group "$SERVICE_GROUP" >/dev/null; then
  groupadd --system "$SERVICE_GROUP"
fi
if ! getent passwd "$SERVICE_USER" >/dev/null; then
  useradd --system --gid "$SERVICE_GROUP" --home-dir /var/lib/go2mapping \
    --create-home --shell /usr/sbin/nologin "$SERVICE_USER"
fi

install -d -m 0750 -o "$SERVICE_USER" -g "$SERVICE_GROUP" \
  "$DATA_ROOT/mapping-intake" \
  "$DATA_ROOT/mapping-jobs" \
  "$DATA_ROOT/maps" \
  "$DATA_ROOT/release" \
  "$DATA_ROOT/validation-inputs" \
  "$DATA_ROOT/artifacts" \
  "$DATA_ROOT/receipts" \
  "$DATA_ROOT/cache" \
  "$DATA_ROOT/quarantine"

if ! swapon --show=NAME --noheadings | grep -Fxq "$SWAP_FILE"; then
  if [[ ! -e "$SWAP_FILE" ]]; then
    fallocate -l "${SWAP_SIZE_GIB}G" "$SWAP_FILE"
    chmod 0600 "$SWAP_FILE"
    mkswap "$SWAP_FILE"
  fi
  swapon "$SWAP_FILE"
fi
if ! grep -Fqx "$SWAP_FILE none swap sw 0 0" /etc/fstab; then
  printf '%s\n' "$SWAP_FILE none swap sw 0 0" >> /etc/fstab
fi

test -f /opt/ros/jazzy/setup.bash
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
if [[ "${ROS_DISTRO:-}" != "jazzy" ]]; then
  echo "ROS 2 Jazzy did not activate after installation" >&2
  exit 78
fi
python3 - <<'PY'
import json
import os
import platform
import shutil
import subprocess

value = {
    "schema": "go2.cloud_mapping_host_bootstrap.v1",
    "machine": platform.machine(),
    "python": platform.python_version(),
    "rosDistro": os.environ.get("ROS_DISTRO"),
    "ros2": subprocess.check_output(["ros2", "--help"], text=True).splitlines()[0],
    "dataRoot": "/data/go2",
    "pdalInstalled": shutil.which("pdal") is not None,
}
print(json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2))
PY
