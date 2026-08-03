#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 4 || $# -gt 6 ]]; then
  echo "usage: sudo $0 IMAGE /absolute/repository /absolute/trial-state RECEIPT_NAME [custom|mapping] [6|30]" >&2
  exit 2
fi

readonly IMAGE="$1"
readonly REPOSITORY="$2"
readonly TRIAL_STATE="$3"
readonly RECEIPT_NAME="$4"
readonly TRIAL_MODE="${5:-custom}"
readonly TRIAL_DURATION_S="${6:-6}"
readonly CONTAINER_NAME="go2-humble-live-source-trial"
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
[[ "$TRIAL_MODE" = "custom" || "$TRIAL_MODE" = "mapping" ]] || {
  echo "trial mode must be custom or mapping" >&2
  exit 2
}
[[ "$TRIAL_DURATION_S" = "6" || "$TRIAL_DURATION_S" = "30" ]] || {
  echo "trial duration must be the guarded 6 or 30 second profile" >&2
  exit 2
}

test -f "$REPOSITORY/tools/probe_sensor_stack.py"
test -f "$REPOSITORY/install/setup.bash"
test -f "$TRIAL_STATE/dependencies/lib/liblivox_lidar_sdk_shared.so"
docker image inspect "$IMAGE" >/dev/null
if docker container inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  echo "refusing to replace an existing container: $CONTAINER_NAME" >&2
  exit 3
fi
if pgrep -f 'livox_ros_driver2_node|fastlio_mapping|laserMapping|waypoint_follower|unitree_safe_cmd_node|cmd_vel_udp_sender|patrol_runtime_manager' >/dev/null; then
  echo "refusing live-source trial while sensor, localization, or motion runtime is active" >&2
  exit 3
fi

readonly HOST_UID="${SUDO_UID:-1000}"
readonly HOST_GID="${SUDO_GID:-1000}"
readonly RECEIPT_PATH="$TRIAL_STATE/$RECEIPT_NAME"
readonly DRIVER_LOG_PATH="$TRIAL_STATE/${RECEIPT_NAME%.json}.driver.log"
test ! -e "$RECEIPT_PATH"
test ! -e "$RECEIPT_PATH.sha256"
test ! -e "$DRIVER_LOG_PATH"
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
  --name "$CONTAINER_NAME" \
  --network host \
  --read-only \
  --cap-drop ALL \
  --security-opt no-new-privileges \
  --pids-limit 1024 \
  --tmpfs /tmp:rw,nosuid,nodev,exec,size=1g \
  --user "$HOST_UID:$HOST_GID" \
  --env HOME=/tmp/go2-home \
  --env ROS_LOG_DIR=/tmp/go2-ros-logs \
  --env ROS2CLI_DISABLE_DAEMON=1 \
  --env PYTHONDONTWRITEBYTECODE=1 \
  --env GO2_RECEIPT_NAME="$RECEIPT_NAME" \
  --env GO2_TRIAL_MODE="$TRIAL_MODE" \
  --env GO2_TRIAL_DURATION_S="$TRIAL_DURATION_S" \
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
    readonly driver_log="/trial/${GO2_RECEIPT_NAME%.json}.driver.log"
    if [[ "$GO2_TRIAL_MODE" = "mapping" ]]; then
      ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
        -r __node:=livox_mapping_source_trial \
        -r /livox/lidar:=/mapping/livox/lidar \
        -r /livox/imu:=/mapping/livox/imu \
        -p xfer_format:=0 \
        -p multi_topic:=0 \
        -p data_src:=0 \
        -p publish_freq:=10.0 \
        -p output_data_type:=0 \
        -p frame_id:=lidar_link \
        -p imu_frame_id:=lidar_imu \
        -p user_config_path:=/workspace/install/share/livox_ros_driver2/config/MID360s_config.json \
        > "$driver_log" 2>&1 &
      readonly lidar_topic="/mapping/livox/lidar"
      readonly imu_topic="/mapping/livox/imu"
      readonly probe_flag="--mapping-source-only"
    else
      ros2 launch livox_ros_driver2 msg_MID360s_launch.py \
        > "$driver_log" 2>&1 &
      readonly lidar_topic="/livox/lidar"
      readonly imu_topic="/livox/imu"
      readonly probe_flag="--source-only"
    fi
    readonly driver_pid=$!
    cleanup_driver() {
      kill -INT "$driver_pid" >/dev/null 2>&1 || true
      for _ in $(seq 1 20); do
        kill -0 "$driver_pid" >/dev/null 2>&1 || break
        sleep 0.1
      done
      kill -TERM "$driver_pid" >/dev/null 2>&1 || true
      wait "$driver_pid" >/dev/null 2>&1 || true
    }
    trap cleanup_driver EXIT INT TERM
    ready=0
    for _ in $(seq 1 30); do
      if ! kill -0 "$driver_pid" >/dev/null 2>&1; then
        cat "$driver_log" >&2
        exit 4
      fi
      topics="$(ros2 topic list 2>/dev/null || true)"
      if grep -qx "$lidar_topic" <<<"$topics" && grep -qx "$imu_topic" <<<"$topics"; then
        ready=1
        break
      fi
      sleep 0.5
    done
    [[ "$ready" = 1 ]]
    python3 /workspace/tools/probe_sensor_stack.py \
      "$probe_flag" \
      --duration-s "$GO2_TRIAL_DURATION_S" \
      --output "/trial/$GO2_RECEIPT_NAME"
  '

test -f "$RECEIPT_PATH"
test -f "$RECEIPT_PATH.sha256"
test -f "$DRIVER_LOG_PATH"
[[ "$(stat -c '%a' "$RECEIPT_PATH")" = "444" ]]
[[ "$(stat -c '%a' "$RECEIPT_PATH.sha256")" = "444" ]]
chmod 0444 "$DRIVER_LOG_PATH"

restore_trial
trap - EXIT INT TERM
wait_for_saas_state "$SAAS_WAS_ACTIVE"
[[ -z "$(docker ps -q --filter "name=^/${CONTAINER_NAME}$")" ]]
echo "LIVE_SOURCE_TRIAL_COMPLETE receipt=$RECEIPT_PATH mode=$TRIAL_MODE saas=$SAAS_WAS_ACTIVE"
