#!/usr/bin/env bash
set -e

export WS=/home/unitree/go2_fastlio_ws
export PATROL_PKG=go2_fastlio_patrol
export ROUTE_ROOT=${WS}/src/go2_fastlio_patrol/routes
export RECORD_ROOT=${ROUTE_ROOT}/records
export LOG_DIR=${WS}/patrol_logs
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

if [ -z "${GO2_ROS_DISTRO:-}" ]; then
  if [ -f /opt/ros/humble/setup.bash ]; then
    export GO2_ROS_DISTRO=humble
  elif [ -f /opt/ros/foxy/setup.bash ]; then
    export GO2_ROS_DISTRO=foxy
  else
    echo "[env_common] ERROR: neither ROS 2 Humble nor Foxy is installed" >&2
    return 2
  fi
fi
case "${GO2_ROS_DISTRO}" in
  humble|foxy) ;;
  *)
    echo "[env_common] ERROR: unsupported GO2_ROS_DISTRO=${GO2_ROS_DISTRO}" >&2
    return 2
    ;;
esac
if [ ! -f "/opt/ros/${GO2_ROS_DISTRO}/setup.bash" ]; then
  echo "[env_common] ERROR: /opt/ros/${GO2_ROS_DISTRO}/setup.bash missing" >&2
  return 2
fi

export GO2_DEPENDENCY_PREFIX=${GO2_DEPENDENCY_PREFIX:-/opt/go2/deps}
if [ -d "${GO2_DEPENDENCY_PREFIX}/lib" ]; then
  export LD_LIBRARY_PATH="${GO2_DEPENDENCY_PREFIX}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
  export CMAKE_PREFIX_PATH="${GO2_DEPENDENCY_PREFIX}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
fi

export GO2_WIRED_MAC=${GO2_WIRED_MAC:-4c:bb:47:ab:e4:c2}

find_iface_by_mac() {
  local target iface addr
  target=$(printf '%s' "${1:-}" | tr 'A-Z' 'a-z')
  [ -n "$target" ] || return 1
  for iface in /sys/class/net/*; do
    [ -r "$iface/address" ] || continue
    addr=$(cat "$iface/address" 2>/dev/null | tr 'A-Z' 'a-z')
    if [ "$addr" = "$target" ]; then
      basename "$iface"
      return 0
    fi
  done
  return 1
}

export GO2_WIRED_IF=${GO2_WIRED_IF:-$(find_iface_by_mac "$GO2_WIRED_MAC" 2>/dev/null || printf eth1)}
export GO2_SDK_IF=${GO2_SDK_IF:-$GO2_WIRED_IF}
export GO2_CYCLONEDDS_CONFIG=${GO2_CYCLONEDDS_CONFIG:-/tmp/go2_cyclonedds_${GO2_WIRED_IF}.xml}

if [ -n "$GO2_WIRED_IF" ]; then
  cat >"$GO2_CYCLONEDDS_CONFIG" <<EOF
<CycloneDDS>
  <Domain id='any'>
    <General>
      <NetworkInterfaceAddress>$GO2_WIRED_IF</NetworkInterfaceAddress>
      <AllowMulticast>true</AllowMulticast>
    </General>
  </Domain>
</CycloneDDS>
EOF
  export CYCLONEDDS_URI=${CYCLONEDDS_URI:-file://${GO2_CYCLONEDDS_CONFIG}}
fi

source "/opt/ros/${GO2_ROS_DISTRO}/setup.bash"

if [ "${GO2_ROS_DISTRO}" = "foxy" ] && [ -f /unitree/module/graph_pid_ws/install/setup.bash ]; then
  source /unitree/module/graph_pid_ws/install/setup.bash
fi

source ${WS}/install/setup.bash
