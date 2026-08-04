#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 3 ]]; then
  echo "usage: $0 IMAGE /absolute/repository /absolute/trial-state" >&2
  exit 2
fi

readonly IMAGE="$1"
readonly REPOSITORY="$2"
readonly TRIAL_STATE="$3"
readonly CONTAINER_NAME="go2-humble-build-trial"

[[ "$REPOSITORY" = /* && "$TRIAL_STATE" = /* ]] || {
  echo "repository and trial-state paths must be absolute" >&2
  exit 2
}
test -f "$REPOSITORY/tools/build_humble_workspace.sh"
test -f "$REPOSITORY/deploy/robot_humble/apt-packages.txt"
docker image inspect "$IMAGE" >/dev/null
if docker container inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  echo "refusing to replace an existing container: $CONTAINER_NAME" >&2
  exit 3
fi

readonly HOST_UID="${SUDO_UID:-$(id -u)}"
readonly HOST_GID="${SUDO_GID:-$(id -g)}"

install -d -m 0755 \
  "$TRIAL_STATE" \
  "$TRIAL_STATE/home" \
  "$TRIAL_STATE/dependencies"
if [[ "$(id -u)" = "0" ]]; then
  chown "$HOST_UID:$HOST_GID" \
    "$TRIAL_STATE" \
    "$TRIAL_STATE/home" \
    "$TRIAL_STATE/dependencies"
fi

if [[ -e "$TRIAL_STATE/unitree_ros2" && ! -d "$TRIAL_STATE/unitree_ros2/.git" ]]; then
  echo "refusing non-git Unitree source state: $TRIAL_STATE/unitree_ros2" >&2
  exit 3
fi

docker run --rm \
  --name "$CONTAINER_NAME" \
  --network bridge \
  --read-only \
  --cap-drop ALL \
  --security-opt no-new-privileges \
  --pids-limit 4096 \
  --tmpfs /tmp:rw,nosuid,nodev,exec,size=4g \
  --user "$HOST_UID:$HOST_GID" \
  --env HOME=/trial/home \
  --mount "type=bind,src=$REPOSITORY,dst=/workspace" \
  --mount "type=bind,src=$TRIAL_STATE,dst=/trial" \
  --workdir /workspace \
  "$IMAGE" \
  bash -lc '
    set -euo pipefail
    tools/prepare_unitree_ros2_interfaces.sh /trial/unitree_ros2
    tools/install_unitree_sdk2.sh /trial/dependencies
    tools/install_livox_sdk2.sh /trial/dependencies
    tools/install_small_gicp.sh /trial/dependencies
    tools/build_humble_workspace.sh /trial/unitree_ros2 /trial/dependencies
  '
