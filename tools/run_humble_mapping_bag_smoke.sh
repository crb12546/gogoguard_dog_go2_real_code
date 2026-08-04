#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 4 || $# -gt 5 ]]; then
  echo "usage: sudo $0 IMAGE /absolute/repository /absolute/trial-state CAPTURE_ID [15|30]" >&2
  exit 2
fi

readonly IMAGE="$1"
readonly REPOSITORY="$2"
readonly TRIAL_STATE="$3"
readonly CAPTURE_ID="$4"
readonly CAPTURE_DURATION_S="${5:-30}"
readonly CONTAINER_NAME="go2-humble-mapping-bag-smoke"
readonly SAAS_SERVICE="go2-saas-command.service"
readonly POINTS_TOPIC="/mapping/livox/lidar"
readonly IMU_TOPIC="/mapping/livox/imu"

[[ "$(id -u)" = "0" ]] || {
  echo "this guarded capture must run through sudo" >&2
  exit 2
}
[[ "$REPOSITORY" = /* && "$TRIAL_STATE" = /* ]] || {
  echo "repository and trial-state paths must be absolute" >&2
  exit 2
}
[[ "$CAPTURE_ID" =~ ^[a-z0-9][a-z0-9_.-]{2,79}$ ]] || {
  echo "capture id must be a simple lowercase identifier" >&2
  exit 2
}
[[ "$CAPTURE_DURATION_S" = "15" || "$CAPTURE_DURATION_S" = "30" ]] || {
  echo "capture duration must be the guarded 15 or 30 second profile" >&2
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
  echo "refusing mapping bag capture while sensor, localization, or motion runtime is active" >&2
  exit 3
fi

readonly HOST_UID="${SUDO_UID:-1000}"
readonly HOST_GID="${SUDO_GID:-1000}"
readonly CAPTURE_PARENT="$TRIAL_STATE/mapping-bag-smoke"
readonly CAPTURE_PATH="$CAPTURE_PARENT/$CAPTURE_ID"
readonly EVIDENCE_PATH="$TRIAL_STATE/${CAPTURE_ID}.mapping-bag-smoke"
readonly PROBE_RECEIPT="$EVIDENCE_PATH/sensor-safety.json"
readonly DRIVER_LOG="$EVIDENCE_PATH/livox-driver.log"
readonly BAG_LOG="$EVIDENCE_PATH/rosbag-record.log"
readonly BAG_INFO="$EVIDENCE_PATH/rosbag-info.txt"
readonly MANIFEST="$EVIDENCE_PATH/manifest.json"

test ! -e "$CAPTURE_PATH"
test ! -L "$CAPTURE_PATH"
test ! -e "$EVIDENCE_PATH"
test ! -L "$EVIDENCE_PATH"
install -d -m 0755 -o "$HOST_UID" -g "$HOST_GID" "$CAPTURE_PARENT"
install -d -m 0755 -o "$HOST_UID" -g "$HOST_GID" "$EVIDENCE_PATH"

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
restore_capture() {
  docker rm -f "$CONTAINER_NAME" >/dev/null 2>&1 || true
  if [[ "$SAAS_WAS_ACTIVE" = "active" ]]; then
    systemctl start "$SAAS_SERVICE"
    wait_for_saas_state active
  else
    systemctl stop "$SAAS_SERVICE" || true
  fi
}
trap restore_capture EXIT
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
  --env GO2_CAPTURE_ID="$CAPTURE_ID" \
  --env GO2_CAPTURE_DURATION_S="$CAPTURE_DURATION_S" \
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

    readonly capture_path="/trial/mapping-bag-smoke/$GO2_CAPTURE_ID"
    readonly evidence_path="/trial/${GO2_CAPTURE_ID}.mapping-bag-smoke"
    readonly probe_receipt="$evidence_path/sensor-safety.json"
    readonly driver_log="$evidence_path/livox-driver.log"
    readonly bag_log="$evidence_path/rosbag-record.log"
    readonly bag_info="$evidence_path/rosbag-info.txt"
    driver_pid=""
    recorder_pid=""

    stop_pid() {
      local pid="$1"
      [[ -n "$pid" ]] || return 0
      kill -INT "$pid" >/dev/null 2>&1 || true
      for _ in $(seq 1 40); do
        kill -0 "$pid" >/dev/null 2>&1 || break
        sleep 0.1
      done
      kill -TERM "$pid" >/dev/null 2>&1 || true
      wait "$pid" >/dev/null 2>&1 || true
    }
    cleanup_runtime() {
      stop_pid "$recorder_pid"
      stop_pid "$driver_pid"
    }
    trap cleanup_runtime EXIT
    trap "exit 130" INT
    trap "exit 143" TERM

    ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
      -r __node:=livox_mapping_bag_smoke_source \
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
    driver_pid=$!

    ready=0
    for _ in $(seq 1 30); do
      if ! kill -0 "$driver_pid" >/dev/null 2>&1; then
        cat "$driver_log" >&2
        exit 4
      fi
      points_type="$(ros2 topic type /mapping/livox/lidar 2>/dev/null || true)"
      imu_type="$(ros2 topic type /mapping/livox/imu 2>/dev/null || true)"
      if [[ "$points_type" = "sensor_msgs/msg/PointCloud2" && "$imu_type" = "sensor_msgs/msg/Imu" ]]; then
        ready=1
        break
      fi
      sleep 0.5
    done
    [[ "$ready" = 1 ]]

    ros2 bag record \
      --output "$capture_path" \
      /mapping/livox/lidar \
      /mapping/livox/imu \
      > "$bag_log" 2>&1 &
    recorder_pid=$!
    for _ in $(seq 1 30); do
      recording_file="$(find "$capture_path" -maxdepth 1 -type f \( -name "*.db3" -o -name "*.mcap" \) -size +0c -print -quit 2>/dev/null || true)"
      [[ -n "$recording_file" ]] && break
      kill -0 "$recorder_pid" >/dev/null 2>&1 || {
        cat "$bag_log" >&2
        exit 5
      }
      sleep 0.2
    done
    [[ -n "${recording_file:-}" ]]

    python3 /workspace/tools/probe_sensor_stack.py \
      --mapping-source-only \
      --duration-s "$GO2_CAPTURE_DURATION_S" \
      --output "$probe_receipt"

    stop_pid "$recorder_pid"
    recorder_pid=""
    stop_pid "$driver_pid"
    driver_pid=""
    trap - EXIT INT TERM

    test -f "$capture_path/metadata.yaml"
    test -n "$(find "$capture_path" -maxdepth 1 -type f \( -name "*.db3" -o -name "*.mcap" \) -size +0c -print -quit)"
    ros2 bag info "$capture_path" > "$bag_info"
  '

test -f "$PROBE_RECEIPT"
test -f "$PROBE_RECEIPT.sha256"
test -f "$DRIVER_LOG"
test -f "$BAG_LOG"
test -f "$BAG_INFO"
test -f "$CAPTURE_PATH/metadata.yaml"
test -n "$(find "$CAPTURE_PATH" -maxdepth 1 -type f \( -name '*.db3' -o -name '*.mcap' \) -size +0c -print -quit)"

python3 - "$MANIFEST" "$CAPTURE_ID" "$CAPTURE_DURATION_S" "$CAPTURE_PATH" "$PROBE_RECEIPT" "$BAG_INFO" <<'PY'
import hashlib
import json
import pathlib
import sys

manifest_path = pathlib.Path(sys.argv[1])
capture_path = pathlib.Path(sys.argv[4])
probe_path = pathlib.Path(sys.argv[5])
bag_info_path = pathlib.Path(sys.argv[6])

files = []
for path in sorted(capture_path.iterdir()):
    if path.is_file():
        files.append(
            {
                "name": path.name,
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                "sizeBytes": path.stat().st_size,
            }
        )
payload = {
    "schemaVersion": 1,
    "captureId": sys.argv[2],
    "captureClass": "engineering_static_raw_sensor_smoke",
    "productionMapEligible": False,
    "motionAuthorized": False,
    "durationSeconds": int(sys.argv[3]),
    "topics": ["/mapping/livox/lidar", "/mapping/livox/imu"],
    "captureFiles": files,
    "sensorSafetyReceiptSha256": hashlib.sha256(probe_path.read_bytes()).hexdigest(),
    "bagInfoSha256": hashlib.sha256(bag_info_path.read_bytes()).hexdigest(),
}
manifest_path.write_text(
    json.dumps(payload, ensure_ascii=False, sort_keys=True, indent=2) + "\n",
    encoding="utf-8",
)
PY

sha256sum "$MANIFEST" > "$MANIFEST.sha256"
chmod 0444 "$DRIVER_LOG" "$BAG_LOG" "$BAG_INFO" "$MANIFEST" "$MANIFEST.sha256"
find "$CAPTURE_PATH" -type f -exec chmod 0444 {} +
find "$CAPTURE_PATH" -type d -exec chmod 0555 {} +
chmod 0555 "$EVIDENCE_PATH"

restore_capture
trap - EXIT INT TERM
wait_for_saas_state "$SAAS_WAS_ACTIVE"
[[ -z "$(docker ps -q --filter "name=^/${CONTAINER_NAME}$")" ]]
echo "MAPPING_BAG_SMOKE_COMPLETE capture=$CAPTURE_PATH evidence=$EVIDENCE_PATH saas=$SAAS_WAS_ACTIVE"
