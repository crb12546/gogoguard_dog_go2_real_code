#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 3 ]]; then
  echo "usage: $0 IMAGE /absolute/repository /absolute/evidence-dir" >&2
  exit 2
fi

readonly IMAGE="$1"
readonly REPOSITORY="$2"
readonly EVIDENCE_DIR="$3"
readonly CONTAINER_NAME="go2-humble-candidate-static-smoke"
readonly ROS_DOMAIN_ID_VALUE="187"

[[ "$REPOSITORY" = /* && "$EVIDENCE_DIR" = /* ]] || {
  echo "repository and evidence directory must be absolute" >&2
  exit 2
}
test -f "$REPOSITORY/install/setup.bash"
test -f "$REPOSITORY/tools/prepare_candidate_static_smoke.py"
docker image inspect "$IMAGE" >/dev/null
if docker container inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  echo "refusing to replace an existing container: $CONTAINER_NAME" >&2
  exit 3
fi
if [[ -e "$EVIDENCE_DIR" ]]; then
  echo "evidence directory already exists: $EVIDENCE_DIR" >&2
  exit 3
fi

readonly HOST_UID="${SUDO_UID:-$(id -u)}"
readonly HOST_GID="${SUDO_GID:-$(id -g)}"
install -d -m 0755 "$EVIDENCE_DIR" "$EVIDENCE_DIR/receipt"
if [[ "$(id -u)" = "0" ]]; then
  chown "$HOST_UID:$HOST_GID" "$EVIDENCE_DIR" "$EVIDENCE_DIR/receipt"
fi
python3 "$REPOSITORY/tools/prepare_candidate_static_smoke.py" \
  "$EVIDENCE_DIR/candidate" >"$EVIDENCE_DIR/preparation.json"

docker run --rm \
  --name "$CONTAINER_NAME" \
  --network none \
  --read-only \
  --cap-drop ALL \
  --security-opt no-new-privileges \
  --pids-limit 2048 \
  --user "$HOST_UID:$HOST_GID" \
  --tmpfs /tmp:rw,nosuid,nodev,exec,size=512m \
  --env HOME=/tmp \
  --env GO2_STATIC_SMOKE_ISOLATED=1 \
  --env ROS_LOCALHOST_ONLY=1 \
  --env "ROS_DOMAIN_ID=$ROS_DOMAIN_ID_VALUE" \
  --env RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  --mount "type=bind,src=$REPOSITORY,dst=/workspace,readonly" \
  --mount "type=bind,src=$EVIDENCE_DIR/candidate,dst=/candidate,readonly" \
  --mount "type=bind,src=$EVIDENCE_DIR/receipt,dst=/evidence" \
  --workdir /workspace \
  "$IMAGE" \
  bash -lc '
    set -euo pipefail
    set +u
    source /opt/ros/humble/setup.bash
    source /workspace/install/setup.bash
    set -u
    ros2 launch go2_validation_runtime candidate_static_smoke.launch.py \
      manifest_path:=/candidate/manifest.json \
      output_dir:=/evidence \
      timeout_s:=30.0
  ' 2>&1 | tee "$EVIDENCE_DIR/container.log"

test "$(find "$EVIDENCE_DIR/receipt" -maxdepth 1 -name '*.json' -type f | wc -l)" -eq 1
(
  cd "$EVIDENCE_DIR"
  find . -type f ! -name SHA256SUMS -print0 \
    | sort -z \
    | xargs -0 sha256sum
) >"$EVIDENCE_DIR/SHA256SUMS"
echo "candidate static smoke passed: $EVIDENCE_DIR"
