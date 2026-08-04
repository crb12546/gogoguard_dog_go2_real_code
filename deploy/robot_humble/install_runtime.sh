#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "usage: $0 --env /absolute/go2_runtime.env [--enable] [--start]" >&2
}

runtime_env=""
enable_services=0
start_services=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --env)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      runtime_env="$2"
      shift 2
      ;;
    --enable)
      enable_services=1
      shift
      ;;
    --start)
      enable_services=1
      start_services=1
      shift
      ;;
    *)
      usage
      exit 2
      ;;
  esac
done

[[ "$runtime_env" = /* && -f "$runtime_env" && ! -L "$runtime_env" ]] || {
  echo "--env must name one absolute regular file" >&2
  exit 2
}

readonly repository_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
readonly production_workspace="/home/unitree/go2_fastlio_ws"
readonly user_unit_root="${HOME}/.config/systemd/user"
readonly installed_env="${HOME}/.config/go2_runtime.env"

[[ "$(uname -s)" = "Linux" ]] || {
  echo "robot runtime installer can run only on Linux" >&2
  exit 3
}
[[ "$(uname -m)" = "aarch64" ]] || {
  echo "robot runtime requires aarch64" >&2
  exit 3
}
[[ -r /etc/os-release ]] || {
  echo "/etc/os-release is unavailable" >&2
  exit 3
}
# shellcheck disable=SC1091
source /etc/os-release
[[ "${ID:-}" = "ubuntu" && "${VERSION_ID:-}" = "22.04" ]] || {
  echo "robot runtime requires Ubuntu 22.04" >&2
  exit 3
}
[[ "$(id -un)" = "unitree" && "$HOME" = "/home/unitree" ]] || {
  echo "robot runtime must be installed as the unitree user" >&2
  exit 3
}
[[ "$repository_root" = "$production_workspace" ]] || {
  echo "repository must be deployed at $production_workspace" >&2
  exit 3
}
[[ -f /opt/ros/humble/setup.bash ]] || {
  echo "ROS 2 Humble is not installed" >&2
  exit 3
}

bash -n "$runtime_env"
set -a
# The runtime environment is an administrator-owned deployment input and is
# also consumed by systemd/base_bringup, so validate the exact same shell file.
source "$runtime_env"
set +a
[[ "${GO2_ROS_DISTRO:-}" = "humble" ]] || {
  echo "GO2_ROS_DISTRO must be humble" >&2
  exit 3
}
[[ "${GO2_MAP_STORE_ROOT:-}" = "/data/go2/maps" ]] || {
  echo "GO2_MAP_STORE_ROOT must be /data/go2/maps" >&2
  exit 3
}
[[ "${GO2_RUNTIME_LOG_DIR:-}" = "/data/go2/runtime_logs" ]] || {
  echo "GO2_RUNTIME_LOG_DIR must be /data/go2/runtime_logs" >&2
  exit 3
}
[[ "${GO2_MAPPING_CAPTURE_ROOT:-}" = "/data/go2/mapping-captures" ]] || {
  echo "GO2_MAPPING_CAPTURE_ROOT must be /data/go2/mapping-captures" >&2
  exit 3
}
[[ "${ROS_LOG_DIR:-}" = "/data/go2/runtime_logs/ros" ]] || {
  echo "ROS_LOG_DIR must be /data/go2/runtime_logs/ros" >&2
  exit 3
}
for required_name in \
  GO2_SITE_ID \
  GO2_ROBOT_ID \
  GO2_LIDAR_SENSOR_ID \
  GO2_MOUNT_CALIBRATION \
  GO2_SITE_CONSOLE_URL \
  GO2_SITE_CONSOLE_TOKEN_FILE \
  GO2_SDK_IF
do
  [[ -n "${!required_name:-}" ]] || {
    echo "$required_name is required in the runtime environment" >&2
    exit 3
  }
done
for recorder_script in \
  scripts/control_mapping_recording.sh \
  scripts/robot_mapping_recording_bringup.sh \
  scripts/robot_mapping_recorder.py
do
  [[ -x "$repository_root/$recorder_script" ]] || {
    echo "robot-side mapping recorder is missing or not executable: $recorder_script" >&2
    exit 4
  }
done
bash -n \
  "$repository_root/scripts/control_mapping_recording.sh" \
  "$repository_root/scripts/robot_mapping_recording_bringup.sh"
python3 -m py_compile "$repository_root/scripts/robot_mapping_recorder.py"
[[ "$GO2_MOUNT_CALIBRATION" = /* \
  && -f "$GO2_MOUNT_CALIBRATION" \
  && ! -L "$GO2_MOUNT_CALIBRATION" ]] || {
  echo "GO2_MOUNT_CALIBRATION must name one absolute regular non-symlink file" >&2
  exit 3
}
[[ "$GO2_SITE_CONSOLE_TOKEN_FILE" = /* \
  && -f "$GO2_SITE_CONSOLE_TOKEN_FILE" \
  && ! -L "$GO2_SITE_CONSOLE_TOKEN_FILE" ]] || {
  echo "GO2_SITE_CONSOLE_TOKEN_FILE must name one absolute regular non-symlink file" >&2
  exit 3
}
[[ "$(stat -c '%a' "$GO2_SITE_CONSOLE_TOKEN_FILE")" =~ ^[46]00$ ]] || {
  echo "GO2_SITE_CONSOLE_TOKEN_FILE must have mode 0400 or 0600" >&2
  exit 3
}

required_binaries=(
  install/lib/go2_nav2_runtime/patrol_runtime_manager
  install/lib/go2_nav2_runtime/runtime_trace_recorder
  install/lib/go2_nav2_runtime/runtime_diagnostics
  install/lib/go2_site_ops/install_runtime_release
  install/lib/go2_site_ops/site_console_capture_adapter
  install/lib/go2_site_ops/mount_tf_publisher
  install/lib/go2_map_manager/continuous_map_localizer
  install/lib/go2_map_manager/calibrated_cloud_transformer
  install/lib/go2_map_manager/localization_registration_benchmark
  install/lib/go2_fastlio_patrol/unitree_safe_cmd_node
  install/lib/go2_cmd_vel_bridge/cmd_vel_udp_sender
  install/lib/go2_cmd_vel_bridge/go2_sdk2_udp_receiver
  install/lib/go2_cmd_vel_bridge/go2_voice_control
  install/lib/go2_validation_runtime/static_runtime_commissioning
  install/lib/fast_lio/fastlio_mapping
  install/lib/livox_ros_driver2/livox_ros_driver2_node
)
for relative_path in "${required_binaries[@]}"; do
  [[ -x "$repository_root/$relative_path" ]] || {
    echo "built runtime executable is missing: $relative_path" >&2
    exit 4
  }
done
[[ -r "$repository_root/scripts/patrol_performance_monitor.py" ]] || {
  echo "production performance monitor is missing" >&2
  exit 4
}
[[ -r "$repository_root/services/go2_interaction_gateway/go2_interaction_gateway/server.py" ]] || {
  echo "interaction gateway source is missing" >&2
  exit 4
}
[[ -f "$repository_root/install/share/go2_nav2_interfaces/srv/StartPatrol.srv" ]] || {
  echo "built StartPatrol service interface is missing" >&2
  exit 4
}
[[ -f "$repository_root/install/share/go2_mapping_capture/launch/mid360_mapping_capture.launch.py" ]] || {
  echo "built mapping capture launch is missing" >&2
  exit 4
}
# shellcheck disable=SC1091
set +u
source "$repository_root/install/setup.bash"
set -u
python3 -c 'from go2_nav2_interfaces.srv import StartPatrol; assert StartPatrol.Request is not None' || {
  echo "generated Python StartPatrol interface cannot be imported" >&2
  exit 4
}
required_system_binaries=(
  /opt/ros/humble/lib/nav2_controller/controller_server
  /opt/ros/humble/lib/nav2_velocity_smoother/velocity_smoother
  /opt/ros/humble/lib/nav2_collision_monitor/collision_monitor
  /opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager
  /opt/ros/humble/lib/libnav2_mppi_controller.so
)
for binary_path in "${required_system_binaries[@]}"; do
  [[ -x "$binary_path" || ( "$binary_path" = *.so && -r "$binary_path" ) ]] || {
    echo "Humble navigation runtime is missing: $binary_path" >&2
    exit 4
  }
done
export LD_LIBRARY_PATH="${GO2_DEPENDENCY_PREFIX}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
for binary_path in \
  "$repository_root/install/lib/go2_map_manager/continuous_map_localizer" \
  "$repository_root/install/lib/go2_cmd_vel_bridge/go2_sdk2_udp_receiver" \
  "$repository_root/install/lib/fast_lio/fastlio_mapping" \
  "$repository_root/install/lib/livox_ros_driver2/livox_ros_driver2_node" \
  /opt/ros/humble/lib/libnav2_mppi_controller.so
do
  if ldd "$binary_path" 2>&1 | grep -q "not found"; then
    echo "runtime binary has unresolved shared libraries: $binary_path" >&2
    ldd "$binary_path" >&2 || true
    exit 4
  fi
done
python3 -m go2_site_ops.validate_calibration \
  "$GO2_MOUNT_CALIBRATION" \
  --require-validated \
  --robot-id "$GO2_ROBOT_ID" \
  --sensor-id "$GO2_LIDAR_SENSOR_ID" || {
  echo "validated mount calibration does not match this robot and sensor" >&2
  exit 4
}

# The command loop owns the warm ROS service client used by startPatrol.  It is
# a system unit (so it survives without a user login), while localization and
# Nav2 are user units.  Select one coherent activation mode now, but install it
# only after the user runtime has been staged so a --start deployment cannot
# restart command intake against a half-updated navigation generation.
saas_install_mode="--install-only"
if [[ "$enable_services" = 1 ]]; then
  saas_install_mode="--enable"
fi
if [[ "$start_services" = 1 ]]; then
  saas_install_mode="--start"
fi

sudo install -d -o unitree -g "$(id -gn)" -m 0755 \
  /data/go2/maps \
  /data/go2/maps/versions \
  /data/go2/maps/sites \
  /data/go2/maps/.staging \
  /data/go2/maps/.incoming \
  /data/go2/acceptance \
  /data/go2/mapping-captures
sudo install -d -o unitree -g "$(id -gn)" -m 0700 \
  /data/go2/runtime_logs \
  /data/go2/runtime_logs/ros
install -d -m 0755 "$user_unit_root" "${HOME}/.config"
if [[ "$(realpath "$runtime_env")" != "$(realpath -m "$installed_env")" ]]; then
  install -m 0600 "$runtime_env" "$installed_env"
else
  chmod 0600 "$installed_env"
fi
install -m 0644 \
  "$repository_root/deploy/systemd_user/go2-fastlio-base.service" \
  "$user_unit_root/go2-fastlio-base.service"
install -m 0644 \
  "$repository_root/deploy/systemd_user/go2-active-map-runtime.service" \
  "$user_unit_root/go2-active-map-runtime.service"
install -m 0644 \
  "$repository_root/deploy/systemd_user/go2-mapping-capture.service" \
  "$user_unit_root/go2-mapping-capture.service"
install -m 0644 \
  "$repository_root/deploy/systemd_user/go2-mapping-recorder@.service" \
  "$user_unit_root/go2-mapping-recorder@.service"
install -m 0644 \
  "$repository_root/deploy/systemd_user/go2-interaction-gateway.service" \
  "$user_unit_root/go2-interaction-gateway.service"

systemctl --user daemon-reload
# Mapping mode is an operator-requested maintenance mode and must never start
# merely because the robot boots.
systemctl --user disable go2-mapping-capture.service >/dev/null 2>&1 || true
if [[ "$enable_services" = 1 ]]; then
  systemctl --user enable go2-fastlio-base.service go2-active-map-runtime.service go2-interaction-gateway.service
fi
if [[ "$start_services" = 1 ]]; then
  systemctl --user restart go2-fastlio-base.service go2-active-map-runtime.service go2-interaction-gateway.service
fi

# Install both service families as one release.  In --start mode the new daily
# runtime is already running (and fail-closed at zero velocity) before command
# intake is restarted.  In install-only/enable modes no service is started.
"$repository_root/scripts/install_saas_autostart.sh" "$saas_install_mode"

echo "robot runtime installation verified"
echo "environment: $installed_env"
echo "map store: /data/go2/maps"
echo "SaaS command service: installed with 0.25 s cached polling"
if [[ "$start_services" = 0 ]]; then
  echo "services were not started; use --start only during an approved commissioning window"
fi
echo "for boot without login, an administrator must run: sudo loginctl enable-linger unitree"
