#!/usr/bin/env bash
set -euo pipefail

readonly UNITREE_ROS2_COMMIT="668d1ec5a05d1c38d3306bdca7d59f2ba3581a88"

if [[ $# -ne 2 || "$1" != /* || "$2" != /* ]]; then
  echo "usage: $0 /absolute/unitree_ros2/source /absolute/dependency/prefix" >&2
  exit 2
fi

readonly UNITREE_ROS2_ROOT="$1"
readonly DEPENDENCY_PREFIX="$2"
readonly REPOSITORY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly UNITREE_GO_ROOT="$UNITREE_ROS2_ROOT/cyclonedds_ws/src/unitree/unitree_go"

[[ "$(uname -s)" = "Linux" && "$(uname -m)" = "aarch64" ]] || {
  echo "Humble robot workspace must be built on Linux aarch64" >&2
  exit 3
}
[[ -r /etc/os-release ]] || {
  echo "/etc/os-release is unavailable" >&2
  exit 3
}
# shellcheck disable=SC1091
source /etc/os-release
[[ "${ID:-}" = "ubuntu" && "${VERSION_ID:-}" = "22.04" ]] || {
  echo "robot target must be Ubuntu 22.04" >&2
  exit 3
}

test -f /opt/ros/humble/setup.bash
test "$(git -C "$UNITREE_ROS2_ROOT" rev-parse HEAD)" = "$UNITREE_ROS2_COMMIT"
test -f "$UNITREE_GO_ROOT/package.xml"
test -f "$DEPENDENCY_PREFIX/lib/libunitree_sdk2.a"
test -f "$DEPENDENCY_PREFIX/lib/libddscxx.so"
test -f "$DEPENDENCY_PREFIX/lib/liblivox_lidar_sdk_shared.so"
test -f "$DEPENDENCY_PREFIX/lib/cmake/small_gicp/small_gicp-config.cmake" \
  || test -f "$DEPENDENCY_PREFIX/lib/cmake/small_gicp/small_gicpConfig.cmake"

set +u
# ROS setup files probe optional variables before defining them. Keep the
# workspace build strict, but do not make the upstream setup file nounset-fatal.
source /opt/ros/humble/setup.bash
set -u
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "ROS_DISTRO must resolve to humble" >&2
  exit 3
fi
export CMAKE_PREFIX_PATH="$DEPENDENCY_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$DEPENDENCY_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

cd "$REPOSITORY_ROOT"
colcon build \
  --base-paths "$REPOSITORY_ROOT/src" "$UNITREE_GO_ROOT" \
  --merge-install \
  --event-handlers console_cohesion+ \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DROS_EDITION=ROS2 \
    -DDISTRO_ROS=humble \
    -DCMAKE_PREFIX_PATH="$CMAKE_PREFIX_PATH"

set +u
source "$REPOSITORY_ROOT/install/setup.bash"
set -u
readonly TEST_RESULT_ROOT="$(mktemp -d /tmp/go2-humble-test-results.XXXXXX)"
cleanup_test_results() {
  rm -rf -- "$TEST_RESULT_ROOT"
}
trap cleanup_test_results EXIT
colcon test \
  --base-paths "$REPOSITORY_ROOT/src" "$UNITREE_GO_ROOT" \
  --merge-install \
  --test-result-base "$TEST_RESULT_ROOT" \
  --return-code-on-test-failure \
  --packages-skip livox_ros_driver2 \
  --event-handlers console_cohesion+
# The vendored Livox driver is compiled above. Its upstream style suite rejects
# its own released source, so product tests do not pretend that vendor lint is
# our acceptance signal.
colcon test-result --test-result-base "$TEST_RESULT_ROOT" --verbose
