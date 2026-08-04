#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 || $# -gt 2 ]]; then
  echo "usage: $0 IMAGE [NETWORK_INTERFACE]" >&2
  exit 2
fi

readonly IMAGE="$1"
readonly NETWORK_INTERFACE="${2:-eth0}"
readonly CONTAINER_NAME="go2-humble-read-only-probe"

[[ "$NETWORK_INTERFACE" =~ ^[a-zA-Z0-9_.:-]+$ ]] || {
  echo "invalid network interface: $NETWORK_INTERFACE" >&2
  exit 2
}
docker image inspect "$IMAGE" >/dev/null
if docker container inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  echo "refusing to replace an existing container: $CONTAINER_NAME" >&2
  exit 3
fi

readonly CYCLONEDDS_CONFIG="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"${NETWORK_INTERFACE}\" priority=\"default\" multicast=\"default\"/></Interfaces></General></Domain></CycloneDDS>"

docker run --rm \
  --name "$CONTAINER_NAME" \
  --network host \
  --read-only \
  --cap-drop ALL \
  --security-opt no-new-privileges \
  --tmpfs /tmp:rw,nosuid,nodev,noexec,size=64m \
  --tmpfs /root/.ros:rw,nosuid,nodev,noexec,size=16m \
  --env "CYCLONEDDS_URI=$CYCLONEDDS_CONFIG" \
  --env GO2_GRAPH_WAIT_SECONDS=12 \
  "$IMAGE"
