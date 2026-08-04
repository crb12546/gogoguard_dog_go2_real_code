#!/usr/bin/env bash
set -euo pipefail

if [[ "${1:-}" = "--capture" ]]; then
  shift
  if [[ $# -ne 8 ]]; then
    echo "usage: sudo $0 --capture IMAGE /absolute/repository /absolute/trial-state CAPTURE_ID ROBOT_ID SENSOR_ID DURATION_S PASSIVE_OPERATOR_MOVEMENT_CONFIRMED" >&2
    exit 2
  fi
  readonly TRIAL_MODE="capture"
  readonly IMAGE="$1"
  readonly REPOSITORY="$2"
  readonly TRIAL_STATE="$3"
  readonly CAPTURE_ID="$4"
  readonly ROBOT_ID="$5"
  readonly SENSOR_ID="$6"
  readonly TRIAL_DURATION_S="$7"
  readonly CONFIRMATION="$8"
  readonly RECEIPT_NAME="${CAPTURE_ID}-safety.json"
  readonly CONTAINER_NAME="go2-humble-mount-calibration-capture"
else
  if [[ $# -ne 4 ]]; then
    echo "usage: sudo $0 IMAGE /absolute/repository /absolute/trial-state RECEIPT_NAME" >&2
    exit 2
  fi
  readonly TRIAL_MODE="static"
  readonly IMAGE="$1"
  readonly REPOSITORY="$2"
  readonly TRIAL_STATE="$3"
  readonly RECEIPT_NAME="$4"
  readonly CAPTURE_ID="${RECEIPT_NAME%.json}-capture"
  readonly ROBOT_ID="go2-static-trial"
  readonly SENSOR_ID="mid360-static-trial"
  readonly TRIAL_DURATION_S="15"
  readonly CONFIRMATION="NOT_REQUIRED_FOR_STATIC_TRIAL"
  readonly CONTAINER_NAME="go2-humble-mount-calibration-static-trial"
fi
readonly SAAS_SERVICE="go2-saas-command.service"

[[ "$(id -u)" = "0" ]] || {
  echo "this guarded trial must run through sudo" >&2
  exit 2
}
[[ "$REPOSITORY" = /* && "$TRIAL_STATE" = /* ]] || {
  echo "repository and trial-state paths must be absolute" >&2
  exit 2
}
[[ "$RECEIPT_NAME" =~ ^[a-z0-9][a-z0-9_.-]*\.json$ ]] || {
  echo "receipt name must be a simple .json filename" >&2
  exit 2
}
if [[ "$TRIAL_MODE" = "capture" ]]; then
  [[ "$CONFIRMATION" = "PASSIVE_OPERATOR_MOVEMENT_CONFIRMED" ]] || {
    echo "explicit confirmation of passive, operator-controlled movement is required" >&2
    exit 2
  }
  [[ "$CAPTURE_ID" =~ ^[a-z0-9][a-z0-9_.-]*$ ]] || {
    echo "capture id must be a simple lower-case identity" >&2
    exit 2
  }
  [[ "$ROBOT_ID" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] || {
    echo "robot id is invalid" >&2
    exit 2
  }
  [[ "$SENSOR_ID" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] || {
    echo "sensor id is invalid" >&2
    exit 2
  }
  [[ "$TRIAL_DURATION_S" =~ ^[0-9]+$ ]] || {
    echo "duration must be an integer number of seconds" >&2
    exit 2
  }
  (( TRIAL_DURATION_S >= 30 && TRIAL_DURATION_S <= 120 )) || {
    echo "duration must be between 30 and 120 seconds" >&2
    exit 2
  }
fi
test -f "$REPOSITORY/tools/probe_mount_calibration_mode.py"
test -f "$REPOSITORY/install/setup.bash"
test -f "$TRIAL_STATE/dependencies/lib/liblivox_lidar_sdk_shared.so"
docker image inspect "$IMAGE" >/dev/null
if docker container inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  echo "refusing to replace an existing container: $CONTAINER_NAME" >&2
  exit 3
fi
if pgrep -f 'livox_ros_driver2_node|fastlio_mapping|laserMapping|waypoint_follower|unitree_safe_cmd_node|cmd_vel_udp_sender|patrol_runtime_manager' >/dev/null; then
  echo "refusing calibration trial while sensor, localization, or motion runtime is active" >&2
  exit 3
fi

readonly HOST_UID="${SUDO_UID:-1000}"
readonly HOST_GID="${SUDO_GID:-1000}"
readonly RECEIPT_PATH="$TRIAL_STATE/$RECEIPT_NAME"
readonly CAPTURE_PATH="$TRIAL_STATE/$CAPTURE_ID.jsonl"
readonly CAPTURE_CHECKSUM_PATH="$CAPTURE_PATH.sha256"
readonly LOG_PATH="$TRIAL_STATE/${RECEIPT_NAME%.json}.launch.log"
readonly STARTUP_RECEIPT_PATH="$TRIAL_STATE/$CAPTURE_ID-startup-preflight.json"
readonly ARM_RECEIPT_PATH="$TRIAL_STATE/$CAPTURE_ID-arm-preflight.json"
for target in "$RECEIPT_PATH" "$RECEIPT_PATH.sha256" "$CAPTURE_PATH" "$CAPTURE_CHECKSUM_PATH" "$LOG_PATH"; do
  test ! -e "$target"
done
if [[ "$TRIAL_MODE" = "capture" ]]; then
  test ! -e "$STARTUP_RECEIPT_PATH"
  test ! -e "$STARTUP_RECEIPT_PATH.sha256"
  test ! -e "$ARM_RECEIPT_PATH"
  test ! -e "$ARM_RECEIPT_PATH.sha256"
fi
install -d -m 0755 "$TRIAL_STATE"
chown "$HOST_UID:$HOST_GID" "$TRIAL_STATE"

readonly SAAS_WAS_ACTIVE="$(systemctl is-active "$SAAS_SERVICE" || true)"
wait_for_saas_state() {
  local expected="$1"
  local current=""
  for _ in $(seq 1 20); do
    current="$(systemctl is-active "$SAAS_SERVICE" || true)"
    [[ "$current" = "$expected" ]] && return 0
    sleep 0.25
  done
  echo "failed to restore $SAAS_SERVICE to $expected; current=$current" >&2
  return 1
}
restore_trial() {
  docker rm -f "$CONTAINER_NAME" >/dev/null 2>&1 || true
  if [[ "$SAAS_WAS_ACTIVE" = "active" ]]; then
    systemctl start "$SAAS_SERVICE"
    wait_for_saas_state active
  else
    systemctl stop "$SAAS_SERVICE" || true
  fi
}
trap restore_trial EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

systemctl stop "$SAAS_SERVICE"
[[ "$(systemctl is-active "$SAAS_SERVICE" || true)" != "active" ]]

docker run --rm \
  --interactive \
  --name "$CONTAINER_NAME" \
  --network host \
  --read-only \
  --cap-drop ALL \
  --security-opt no-new-privileges \
  --pids-limit 2048 \
  --tmpfs /tmp:rw,nosuid,nodev,exec,size=2g \
  --user "$HOST_UID:$HOST_GID" \
  --env HOME=/tmp/go2-home \
  --env ROS_LOG_DIR=/tmp/go2-ros-logs \
  --env ROS2CLI_DISABLE_DAEMON=1 \
  --env PYTHONDONTWRITEBYTECODE=1 \
  --env GO2_RECEIPT_NAME="$RECEIPT_NAME" \
  --env GO2_CAPTURE_ID="$CAPTURE_ID" \
  --env GO2_TRIAL_MODE="$TRIAL_MODE" \
  --env GO2_TRIAL_DURATION_S="$TRIAL_DURATION_S" \
  --env GO2_ROBOT_ID="$ROBOT_ID" \
  --env GO2_SENSOR_ID="$SENSOR_ID" \
  --mount "type=bind,src=$REPOSITORY,dst=/workspace,readonly" \
  --mount "type=bind,src=$TRIAL_STATE,dst=/trial" \
  --workdir /tmp \
  "$IMAGE" \
  bash -lc '
    set -euo pipefail
    set +u
    source /workspace/install/setup.bash
    set -u
    export LD_LIBRARY_PATH="/trial/dependencies/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    mkdir -p "$HOME" "$ROS_LOG_DIR"
    readonly launch_log="/trial/${GO2_RECEIPT_NAME%.json}.launch.log"
    # Non-interactive shells start background jobs with SIGINT ignored. Reset
    # the dispositions before exec so the launch supervisor can coordinate a
    # normal ROS shutdown when asked.
    python3 -c "import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); signal.signal(signal.SIGTERM, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])" \
      ros2 launch go2_mapping_capture mount_calibration_capture.launch.py \
      robot_id:="$GO2_ROBOT_ID" \
      sensor_id:="$GO2_SENSOR_ID" \
      capture_id:="$GO2_CAPTURE_ID" \
      recording_root:=/trial \
      > "$launch_log" 2>&1 &
    readonly launch_pid=$!
    launch_cleaned=0
    cleanup_launch() {
      [[ "$launch_cleaned" = 0 ]] || return 0
      launch_cleaned=1
      # Signal only the launch supervisor. It propagates one coordinated
      # shutdown to its children, avoiding duplicate process-group signals.
      kill -INT "$launch_pid" >/dev/null 2>&1 || true
      for _ in $(seq 1 150); do
        kill -0 "$launch_pid" >/dev/null 2>&1 || break
        sleep 0.1
      done
      kill -TERM "$launch_pid" >/dev/null 2>&1 || true
      for _ in $(seq 1 50); do
        kill -0 "$launch_pid" >/dev/null 2>&1 || break
        sleep 0.1
      done
      kill -KILL "$launch_pid" >/dev/null 2>&1 || true
      wait "$launch_pid" >/dev/null 2>&1 || true
    }
    trap cleanup_launch EXIT INT TERM
    set_recording_enabled() {
      local requested="$1"
      local response=""
      response="$(ros2 param set /mount_calibration_recorder recording_enabled "$requested")"
      echo "$response"
      grep -qi "successful" <<<"$response"
    }
    ready=0
    for _ in $(seq 1 80); do
      if ! kill -0 "$launch_pid" >/dev/null 2>&1; then
        cat "$launch_log" >&2
        exit 4
      fi
      nodes="$(ros2 node list 2>/dev/null || true)"
      if grep -qx /mount_calibration_lidar_odometry <<<"$nodes" \
        && grep -qx /mount_calibration_recorder <<<"$nodes" \
        && grep -qx /livox_mount_calibration_source <<<"$nodes"; then
        ready=1
        break
      fi
      sleep 0.25
    done
    [[ "$ready" = 1 ]]
    if [[ "$GO2_TRIAL_MODE" = "capture" ]]; then
      # A node name appearing once is not enough: a Livox startup race can
      # terminate the source immediately afterwards.  Hold the robot still and
      # prove ten seconds of stable LiDAR odometry before telling the operator
      # to move.  This preflight is itself read-only and has no command surface.
      python3 /workspace/tools/probe_mount_calibration_mode.py \
        --mode static \
        --duration-s 10 \
        --require-standing \
        --output "/trial/$GO2_CAPTURE_ID-startup-preflight.json"
      echo "PASSIVE_CAPTURE_READY_WAITING_FOR_ARM capture=$GO2_CAPTURE_ID timeout_s=300"
      arm_token=""
      if ! IFS= read -r -t 300 arm_token; then
        echo "timed out waiting for the operator-safety arm token" >&2
        exit 6
      fi
      [[ "$arm_token" = "ARM_PASSIVE_CAPTURE_$GO2_CAPTURE_ID" ]] || {
        echo "invalid operator-safety arm token" >&2
        exit 6
      }
      echo "PASSIVE_CAPTURE_STARTING_IN_5_SECONDS duration=$GO2_TRIAL_DURATION_S"
      sleep 5
      # The operator may have changed posture while engineering reviewed the
      # first receipt.  Re-prove a stationary upright body immediately before
      # arming, then start one clean recording window.
      python3 /workspace/tools/probe_mount_calibration_mode.py \
        --mode static \
        --duration-s 3 \
        --require-standing \
        --output "/trial/$GO2_CAPTURE_ID-arm-preflight.json"
      nodes="$(ros2 node list 2>/dev/null || true)"
      grep -qx /mount_calibration_lidar_odometry <<<"$nodes"
      grep -qx /mount_calibration_recorder <<<"$nodes"
      grep -qx /livox_mount_calibration_source <<<"$nodes"
      kill -0 "$launch_pid"
      set_recording_enabled true
      echo "PASSIVE_CAPTURE_GO duration=$GO2_TRIAL_DURATION_S"
    else
      set_recording_enabled true
    fi
    set +e
    python3 /workspace/tools/probe_mount_calibration_mode.py \
      --mode "$GO2_TRIAL_MODE" \
      --duration-s "$GO2_TRIAL_DURATION_S" \
      --output "/trial/$GO2_RECEIPT_NAME"
    probe_status=$?
    set -e
    set_recording_enabled false
    cleanup_launch
    trap - EXIT INT TERM
    if grep -q "process has died" "$launch_log"; then
      echo "a calibration trial child process exited abnormally" >&2
      exit 5
    fi
    test -f "/trial/$GO2_CAPTURE_ID.jsonl"
    chmod 0444 "/trial/$GO2_CAPTURE_ID.jsonl" "$launch_log"
    exit "$probe_status"
  '

test -f "$RECEIPT_PATH"
test -f "$RECEIPT_PATH.sha256"
test -f "$CAPTURE_PATH"
test -f "$LOG_PATH"
[[ "$(stat -c '%a' "$RECEIPT_PATH")" = "444" ]]
[[ "$(stat -c '%a' "$RECEIPT_PATH.sha256")" = "444" ]]
grep -q '"passed": true' "$RECEIPT_PATH"
grep -q '"recordType": "summary"' "$CAPTURE_PATH"
if [[ "$TRIAL_MODE" = "capture" ]]; then
  test -f "$STARTUP_RECEIPT_PATH"
  test -f "$STARTUP_RECEIPT_PATH.sha256"
  test -f "$ARM_RECEIPT_PATH"
  test -f "$ARM_RECEIPT_PATH.sha256"
  grep -q '"schema": "go2.mount_calibration_static_trial.v2"' "$STARTUP_RECEIPT_PATH"
  grep -q '"passed": true' "$STARTUP_RECEIPT_PATH"
  grep -q '"passed": true' "$ARM_RECEIPT_PATH"
  grep -q '"standingRequired": true' "$STARTUP_RECEIPT_PATH"
  grep -q '"standingRequired": true' "$ARM_RECEIPT_PATH"
  grep -q '"schema": "go2.mount_calibration_capture_trial.v1"' "$RECEIPT_PATH"
  python3 - "$CAPTURE_PATH" "$CAPTURE_ID" "$ROBOT_ID" "$SENSOR_ID" <<'PY'
import json
import sys

path, capture_id, robot_id, sensor_id = sys.argv[1:]
with open(path, encoding="utf-8") as handle:
    metadata = json.loads(handle.readline())
if metadata.get("recordType") != "metadata":
    raise SystemExit("capture metadata is missing")
for key, expected in (
    ("captureId", capture_id),
    ("robotId", robot_id),
    ("sensorId", sensor_id),
):
    if metadata.get(key) != expected:
        raise SystemExit("capture %s does not match requested identity" % key)
PY
  sha256sum "$CAPTURE_PATH" > "$CAPTURE_CHECKSUM_PATH"
  chmod 0444 \
    "$CAPTURE_CHECKSUM_PATH" \
    "$STARTUP_RECEIPT_PATH" \
    "$STARTUP_RECEIPT_PATH.sha256" \
    "$ARM_RECEIPT_PATH" \
    "$ARM_RECEIPT_PATH.sha256"
else
  grep -q '"schema": "go2.mount_calibration_static_trial.v2"' "$RECEIPT_PATH"
fi
chmod 0444 "$CAPTURE_PATH" "$LOG_PATH"

restore_trial
trap - EXIT INT TERM
wait_for_saas_state "$SAAS_WAS_ACTIVE"
[[ -z "$(docker ps -q --filter "name=^/${CONTAINER_NAME}$")" ]]
if [[ "$TRIAL_MODE" = "capture" ]]; then
  echo "MOUNT_CALIBRATION_CAPTURE_COMPLETE capture=$CAPTURE_PATH receipt=$RECEIPT_PATH saas=$SAAS_WAS_ACTIVE"
else
  echo "MOUNT_CALIBRATION_STATIC_TRIAL_COMPLETE receipt=$RECEIPT_PATH saas=$SAAS_WAS_ACTIVE"
fi
