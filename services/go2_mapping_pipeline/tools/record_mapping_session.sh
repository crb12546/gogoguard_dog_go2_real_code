#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "usage: $0 ABSOLUTE_BAG_OUTPUT_DIRECTORY" >&2
  exit 64
fi

bag_output="$1"
if [[ "${bag_output}" != /* || "${bag_output}" == "/" ]]; then
  echo "bag output must be a specific absolute directory" >&2
  exit 64
fi
if [[ -e "${bag_output}" || -L "${bag_output}" ]]; then
  echo "bag output already exists: ${bag_output}" >&2
  exit 73
fi

points_type="$(ros2 topic type /mapping/livox/lidar 2>/dev/null || true)"
imu_type="$(ros2 topic type /mapping/livox/imu 2>/dev/null || true)"
pass_type="$(ros2 topic type /mapping/acquisition_pass 2>/dev/null || true)"
if [[ "${points_type}" != "sensor_msgs/msg/PointCloud2" ]]; then
  echo "mapping LiDAR topic has wrong type: ${points_type:-missing}" >&2
  exit 69
fi
if [[ "${imu_type}" != "sensor_msgs/msg/Imu" ]]; then
  echo "mapping IMU topic has wrong type: ${imu_type:-missing}" >&2
  exit 69
fi
if [[ "${pass_type}" != "std_msgs/msg/String" ]]; then
  echo "mapping pass marker has wrong type: ${pass_type:-missing}" >&2
  exit 69
fi

exec ros2 bag record \
  --output "${bag_output}" \
  /mapping/livox/lidar \
  /mapping/livox/imu \
  /mapping/acquisition_pass \
  /Odometry \
  /cloud_registered \
  /tf \
  /tf_static
