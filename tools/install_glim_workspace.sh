#!/usr/bin/env bash
set -euo pipefail

readonly SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly REPOSITORY_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
readonly VERIFIER="${SCRIPT_DIR}/verify_glim_installation.py"

usage() {
  echo "usage: $0 --workspace /absolute/glim_ws --dependency-prefix /absolute/glim_deps --config-root /absolute/glim/config [--profile cpu|gpu] [--lock /absolute/glim.lock.json] [--ros-setup /opt/ros/<distro>/setup.bash]" >&2
}

workspace=""
dependency_prefix=""
config_root=""
profile_name="cpu"
lock_file="${REPOSITORY_ROOT}/dependencies/glim.lock.json"
ros_setup="/opt/ros/humble/setup.bash"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --workspace)
      workspace="${2:-}"
      shift 2
      ;;
    --dependency-prefix)
      dependency_prefix="${2:-}"
      shift 2
      ;;
    --config-root)
      config_root="${2:-}"
      shift 2
      ;;
    --profile)
      profile_name="${2:-}"
      shift 2
      ;;
    --lock)
      lock_file="${2:-}"
      shift 2
      ;;
    --ros-setup)
      ros_setup="${2:-}"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      usage
      exit 2
      ;;
  esac
done

for required_value in "$workspace" "$dependency_prefix" "$config_root" "$lock_file" "$ros_setup"; do
  if [[ "$required_value" != /* || "$required_value" = "/" ]]; then
    usage
    exit 2
  fi
done
if [[ "$profile_name" != "cpu" && "$profile_name" != "gpu" ]]; then
  echo "profile must be cpu or gpu" >&2
  exit 2
fi
if [[ ! -f "$lock_file" || -L "$lock_file" || ! -f "$VERIFIER" ]]; then
  echo "repository GLIM lock or verifier is missing" >&2
  exit 78
fi
readonly LOCK_FILE="$(realpath "$lock_file")"
if [[ ! -f "$ros_setup" ]]; then
  echo "ROS setup is missing: $ros_setup" >&2
  exit 78
fi
if [[ "$(uname -m)" != "x86_64" && "$(uname -m)" != "aarch64" ]]; then
  echo "GLIM mapping host must be x86_64 or aarch64" >&2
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

readonly EXPECTED_OPERATING_SYSTEM="$(lock_value platform.operatingSystem)"
readonly EXPECTED_UBUNTU_VERSION="${EXPECTED_OPERATING_SYSTEM#Ubuntu }"
readonly EXPECTED_ROS_DISTRO="$(lock_value platform.rosDistro)"
readonly ROS_ROOT="$(dirname "$ros_setup")"
readonly ROS2_EXECUTABLE="${ROS_ROOT}/bin/ros2"
if [[ "$EXPECTED_OPERATING_SYSTEM" != "Ubuntu ${EXPECTED_UBUNTU_VERSION}" \
  || -z "$EXPECTED_UBUNTU_VERSION" || -z "$EXPECTED_ROS_DISTRO" ]]; then
  echo "GLIM lock has an invalid platform contract" >&2
  exit 78
fi
# shellcheck disable=SC1091
source /etc/os-release
if [[ "${ID:-}" != "ubuntu" || "${VERSION_ID:-}" != "$EXPECTED_UBUNTU_VERSION" ]]; then
  echo "GLIM mapping host must run ${EXPECTED_OPERATING_SYSTEM}" >&2
  exit 78
fi

readonly GTSAM_REPOSITORY="$(lock_value components.gtsam.repository)"
readonly GTSAM_COMMIT="$(lock_value components.gtsam.commit)"
readonly IRIDESCENCE_REPOSITORY="$(lock_value components.iridescence.repository)"
readonly IRIDESCENCE_COMMIT="$(lock_value components.iridescence.commit)"
readonly GTSAM_POINTS_REPOSITORY="$(lock_value components.gtsam_points.repository)"
readonly GTSAM_POINTS_COMMIT="$(lock_value components.gtsam_points.commit)"
readonly GLIM_REPOSITORY="$(lock_value components.glim.repository)"
readonly GLIM_COMMIT="$(lock_value components.glim.commit)"
readonly GLIM_ROS2_REPOSITORY="$(lock_value components.glim_ros2.repository)"
readonly GLIM_ROS2_COMMIT="$(lock_value components.glim_ros2.commit)"
readonly RECEIPT="${workspace}/install/share/go2-dependency-locks/glim-stack.json"

export_dependency_environment() {
  export CMAKE_PREFIX_PATH="${dependency_prefix}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
  export LD_LIBRARY_PATH="${dependency_prefix}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
  export PKG_CONFIG_PATH="${dependency_prefix}/lib/pkgconfig${PKG_CONFIG_PATH:+:${PKG_CONFIG_PATH}}"
}

source_ros() {
  set +u
  # shellcheck disable=SC1090
  source "$ros_setup"
  set -u
  if [[ "${ROS_DISTRO:-}" != "$EXPECTED_ROS_DISTRO" ]]; then
    echo "ROS setup did not select ROS 2 ${EXPECTED_ROS_DISTRO}" >&2
    exit 78
  fi
  export_dependency_environment
}

if [[ -e "$RECEIPT" ]]; then
  source_ros
  set +u
  # shellcheck disable=SC1090
  source "${workspace}/install/setup.bash"
  set -u
  python3 "$VERIFIER" verify \
    --lock "$LOCK_FILE" \
    --workspace "$workspace" \
    --dependency-prefix "$dependency_prefix" \
    --config-root "$config_root" \
    --profile "$profile_name" \
    --runtime-probe \
    --ros2 "$ROS2_EXECUTABLE"
  echo "reusing verified GLIM ${profile_name} workspace at ${workspace}"
  exit 0
fi

ensure_empty_or_missing() {
  local target="$1"
  local label="$2"
  if [[ -L "$target" || ( -e "$target" && ! -d "$target" ) ]]; then
    echo "$label is not a regular directory: $target" >&2
    exit 78
  fi
  if [[ -d "$target" ]] && [[ -n "$(find "$target" -mindepth 1 -print -quit)" ]]; then
    echo "$label is non-empty but has no matching verified receipt: $target" >&2
    exit 78
  fi
}

ensure_empty_or_missing "$workspace" "GLIM workspace"
ensure_empty_or_missing "$dependency_prefix" "GLIM dependency prefix"
ensure_empty_or_missing "$config_root" "GLIM config root"

if [[ "$profile_name" = "gpu" ]] && ! command -v nvcc >/dev/null 2>&1; then
  echo "GPU profile requires a commissioned CUDA toolkit with nvcc" >&2
  exit 78
fi

install -d -m 0755 "$workspace/src" "$dependency_prefix" "$config_root"
readonly WORK_DIR="$(mktemp -d /tmp/go2-glim-install.XXXXXX)"
cleanup() {
  if [[ "$WORK_DIR" = /tmp/go2-glim-install.* && -d "$WORK_DIR" ]]; then
    rm -rf -- "$WORK_DIR"
  fi
}
trap cleanup EXIT

clone_locked() {
  local repository="$1"
  local commit="$2"
  local destination="$3"
  git clone --filter=blob:none "$repository" "$destination"
  git -C "$destination" checkout --detach "$commit"
  if [[ "$(git -C "$destination" rev-parse HEAD)" != "$commit" ]]; then
    echo "checked out commit differs from lock: $destination" >&2
    exit 78
  fi
}

clone_locked "$GTSAM_REPOSITORY" "$GTSAM_COMMIT" "$WORK_DIR/gtsam"
clone_locked "$IRIDESCENCE_REPOSITORY" "$IRIDESCENCE_COMMIT" "$WORK_DIR/iridescence"
git -C "$WORK_DIR/iridescence" submodule update --init --recursive
if git -C "$WORK_DIR/iridescence" submodule status --recursive | grep -Eq '^[+-U]'; then
  echo "Iridescence submodules do not match the locked repository tree" >&2
  exit 78
fi
clone_locked "$GTSAM_POINTS_REPOSITORY" "$GTSAM_POINTS_COMMIT" "$WORK_DIR/gtsam_points"
clone_locked "$GLIM_REPOSITORY" "$GLIM_COMMIT" "$workspace/src/glim"
clone_locked "$GLIM_ROS2_REPOSITORY" "$GLIM_ROS2_COMMIT" "$workspace/src/glim_ros2"

source_ros

cmake -S "$WORK_DIR/gtsam" -B "$WORK_DIR/build-gtsam" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$dependency_prefix" \
  -DCMAKE_INSTALL_LIBDIR=lib \
  -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
  -DGTSAM_BUILD_TESTS=OFF \
  -DGTSAM_BUILD_UNSTABLE=ON \
  -DGTSAM_WITH_TBB=OFF \
  -DGTSAM_USE_SYSTEM_EIGEN=ON \
  -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF
cmake --build "$WORK_DIR/build-gtsam" --parallel
cmake --install "$WORK_DIR/build-gtsam"

cmake -S "$WORK_DIR/iridescence" -B "$WORK_DIR/build-iridescence" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$dependency_prefix" \
  -DCMAKE_INSTALL_LIBDIR=lib \
  -DBUILD_EXAMPLES=OFF \
  -DBUILD_PYTHON_BINDINGS=OFF \
  -DBUILD_EXT_TESTS=OFF \
  -DBUILD_SHARED_LIBS=ON \
  -DBUILD_WITH_MARCH_NATIVE=OFF
cmake --build "$WORK_DIR/build-iridescence" --parallel
cmake --install "$WORK_DIR/build-iridescence"

cuda_option="OFF"
if [[ "$profile_name" = "gpu" ]]; then
  cuda_option="ON"
fi
cmake -S "$WORK_DIR/gtsam_points" -B "$WORK_DIR/build-gtsam-points" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$dependency_prefix" \
  -DCMAKE_INSTALL_LIBDIR=lib \
  -DBUILD_TESTS=OFF \
  -DBUILD_TESTS_PCL=OFF \
  -DBUILD_DEMO=OFF \
  -DBUILD_EXAMPLE=OFF \
  -DBUILD_TOOLS=OFF \
  -DBUILD_WITH_TBB=OFF \
  -DBUILD_WITH_OPENMP=ON \
  -DBUILD_WITH_CUDA="$cuda_option" \
  -DBUILD_WITH_CUDA_MULTIARCH=OFF \
  -DBUILD_WITH_MARCH_NATIVE=OFF
cmake --build "$WORK_DIR/build-gtsam-points" --parallel
cmake --install "$WORK_DIR/build-gtsam-points"

colcon --log-base "$workspace/log" build \
  --merge-install \
  --base-paths "$workspace/src" \
  --build-base "$workspace/build" \
  --install-base "$workspace/install" \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_WITH_CUDA="$cuda_option" \
    -DBUILD_WITH_VIEWER=ON \
    -DBUILD_WITH_MARCH_NATIVE=OFF \
    -DBUILD_WITH_OPENCV=OFF \
    -DBUILD_WITH_CV_BRIDGE=OFF

cp "$workspace/src/glim/config/"*.json "$config_root/"

install -d -m 0755 \
  "$dependency_prefix/share/go2-vendor-licenses/gtsam" \
  "$dependency_prefix/share/go2-vendor-licenses/iridescence" \
  "$dependency_prefix/share/go2-vendor-licenses/gtsam_points" \
  "$workspace/install/share/go2-vendor-licenses/glim"
install -m 0644 "$WORK_DIR/gtsam/LICENSE" \
  "$dependency_prefix/share/go2-vendor-licenses/gtsam/LICENSE"
install -m 0644 "$WORK_DIR/iridescence/LICENSE" \
  "$dependency_prefix/share/go2-vendor-licenses/iridescence/LICENSE"
install -m 0644 "$WORK_DIR/gtsam_points/LICENSE" \
  "$dependency_prefix/share/go2-vendor-licenses/gtsam_points/LICENSE"
install -m 0644 "$workspace/src/glim/LICENSE" \
  "$workspace/install/share/go2-vendor-licenses/glim/LICENSE"

python3 "$VERIFIER" seal \
  --lock "$LOCK_FILE" \
  --workspace "$workspace" \
  --dependency-prefix "$dependency_prefix" \
  --config-root "$config_root" \
  --profile "$profile_name" \
  --source "gtsam=$WORK_DIR/gtsam" \
  --source "iridescence=$WORK_DIR/iridescence" \
  --source "gtsam_points=$WORK_DIR/gtsam_points" \
  --source "glim=$workspace/src/glim" \
  --source "glim_ros2=$workspace/src/glim_ros2"

find "$config_root" -type f -exec chmod 0444 {} +
find "$config_root" -type d -exec chmod 0555 {} +

set +u
# shellcheck disable=SC1090
source "$workspace/install/setup.bash"
set -u
python3 "$VERIFIER" verify \
  --lock "$LOCK_FILE" \
  --workspace "$workspace" \
  --dependency-prefix "$dependency_prefix" \
  --config-root "$config_root" \
  --profile "$profile_name" \
  --runtime-probe \
  --ros2 "$ROS2_EXECUTABLE"

echo "installed and verified locked GLIM ${profile_name} workspace at ${workspace}"
