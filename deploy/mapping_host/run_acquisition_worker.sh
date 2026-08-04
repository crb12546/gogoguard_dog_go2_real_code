#!/usr/bin/env bash
set -euo pipefail

canonical_repository="/opt/go2/gogoguard_dog_go2_real_code"
repository_root="${GO2_REPOSITORY_ROOT:-${canonical_repository}}"
mapping_environment="${GO2_MAPPING_ENV_FILE:-/etc/go2/mapping-worker.env}"
mapping_python_root="${GO2_MAPPING_PYTHON_ROOT:-/opt/go2/mapping-python}"
mapping_python="${GO2_MAPPING_PYTHON:-${mapping_python_root}/bin/python}"
ros_setup="${GO2_ROS_SETUP:-/opt/ros/humble/setup.bash}"
glim_setup="${GO2_GLIM_SETUP:-/opt/go2/glim_ws/install/setup.bash}"
glim_workspace="${GO2_GLIM_WORKSPACE:-/opt/go2/glim_ws}"
glim_dependency_prefix="${GO2_GLIM_DEPENDENCY_PREFIX:-/opt/go2/glim_deps}"
glim_config="${GO2_GLIM_CONFIG:-/opt/go2/glim/config}"
glim_profile="${GO2_GLIM_PROFILE:-cpu}"
analysis_setup="${GO2_ANALYSIS_SETUP:-/opt/go2/mapping_analysis/install/setup.bash}"
analysis_workspace="${GO2_ANALYSIS_WORKSPACE:-/opt/go2/mapping_analysis}"
potree_converter_root="${GO2_POTREE_CONVERTER_ROOT:-/opt/go2/potree-converter}"
geospatial_root="${GO2_GEOSPATIAL_ROOT:-/opt/go2/geospatial}"
pdal="${GO2_PDAL:-${geospatial_root}/bin/pdal}"
gdal_translate="${GO2_GDAL_TRANSLATE:-${geospatial_root}/bin/gdal_translate}"
: "${GO2_ROBOT_HOST:?GO2_ROBOT_HOST is required for capture mode switching}"
if [[ "$repository_root" != "$canonical_repository" ]]; then
  echo "mapping services require the canonical repository path" >&2
  exit 78
fi

/usr/bin/python3 "${canonical_repository}/tools/verify_mapping_host_configuration.py" verify \
  --env "${mapping_environment}" \
  --scope acquisition \
  --service-home "${HOME:-/var/lib/go2mapping}" \
  --runtime

/usr/bin/python3 "${repository_root}/tools/verify_mapping_python.py" verify \
  --requirements "${repository_root}/dependencies/mapping_python_cp310_x86_64.txt" \
  --environment-root "${mapping_python_root}"
if [[ "$(realpath "${mapping_python}")" != "$(realpath "${mapping_python_root}/bin/python")" ]]; then
  echo "GO2_MAPPING_PYTHON must resolve to the sealed environment Python" >&2
  exit 78
fi

if [[ ! -f "${ros_setup}" ]]; then
  echo "ROS setup is missing: ${ros_setup}" >&2
  exit 78
fi
if [[ ! -f "${glim_setup}" ]]; then
  echo "GLIM workspace setup is missing: ${glim_setup}" >&2
  exit 78
fi
if [[ ! -f "${analysis_setup}" ]]; then
  echo "mapping analysis setup is missing: ${analysis_setup}" >&2
  exit 78
fi

# ROS environment setup files are shell fragments by design. They establish
# the ament prefix and shared-library paths used by both ros2 bag and GLIM.
set +u
source "${ros_setup}"
source "${glim_setup}"
source "${analysis_setup}"
set -u

export CMAKE_PREFIX_PATH="${glim_dependency_prefix}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
export LD_LIBRARY_PATH="${glim_dependency_prefix}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export PKG_CONFIG_PATH="${glim_dependency_prefix}/lib/pkgconfig${PKG_CONFIG_PATH:+:${PKG_CONFIG_PATH}}"

/usr/bin/python3 "${repository_root}/tools/verify_mapping_analysis.py" verify \
  --source-root "${repository_root}/services/go2_mapping_pipeline/native" \
  --workspace "${analysis_workspace}" \
  --runtime-probe

/usr/bin/python3 "${repository_root}/tools/verify_potree_converter.py" verify \
  --lock "${repository_root}/dependencies/potree_converter.lock.json" \
  --installation-root "${potree_converter_root}" \
  --runtime-probe

/usr/bin/python3 "${repository_root}/tools/verify_geospatial_environment.py" verify \
  --lock "${repository_root}/dependencies/geospatial_toolchain.lock.json" \
  --explicit "${repository_root}/dependencies/geospatial-linux-64.explicit.txt" \
  --environment-root "${geospatial_root}" \
  --runtime-probe
if [[ "$(realpath "${pdal}")" != "$(realpath "${geospatial_root}/bin/pdal")" \
  || "$(realpath "${gdal_translate}")" != "$(realpath "${geospatial_root}/bin/gdal_translate")" ]]; then
  echo "PDAL and GDAL must resolve to the sealed geospatial environment" >&2
  exit 78
fi

/usr/bin/python3 "${repository_root}/tools/verify_glim_installation.py" verify \
  --lock "${repository_root}/dependencies/glim.lock.json" \
  --workspace "${glim_workspace}" \
  --dependency-prefix "${glim_dependency_prefix}" \
  --config-root "${glim_config}" \
  --profile "${glim_profile}" \
  --runtime-probe \
  --ros2 "${GO2_ROS2_EXECUTABLE:-/opt/ros/humble/bin/ros2}"

exec "${mapping_python}" -m go2_mapping_pipeline run-acquisition-worker \
  --root /data/go2/mapping-jobs \
  --glim-config "${glim_config}" \
  --compute-profile "${glim_profile}" \
  --calibration "${repository_root}/services/go2_mapping_pipeline/config/mid360_internal_calibration.json" \
  --state-path /data/go2/site-console/session.json \
  --intake-root /data/go2/mapping-intake \
  --capture-root /data/go2/captures \
  --recorder-script "${repository_root}/services/go2_mapping_pipeline/tools/record_mapping_session.sh" \
  --map-root /data/go2/maps \
  --coordinate-contract "${repository_root}/src/go2_site_ops/config/coordinate_contract.json" \
  --mount-calibration "${GO2_MOUNT_CALIBRATION}" \
  --robot-id "${GO2_ROBOT_ID}" \
  --sensor-id "${GO2_LIDAR_SENSOR_ID}" \
  --ros2 "${GO2_ROS2_EXECUTABLE:-/opt/ros/humble/bin/ros2}" \
  --potree-converter "${GO2_POTREE_CONVERTER:-${potree_converter_root}/bin/PotreeConverter}" \
  --pdal "${pdal}" \
  --gdal-translate "${gdal_translate}" \
  --stability-extractor "${GO2_STABILITY_EXTRACTOR:-/opt/go2/mapping_analysis/install/lib/go2_mapping_analysis/go2_stability_observation_extractor}" \
  --robot-host "${GO2_ROBOT_HOST}" \
  --robot-user "${GO2_ROBOT_USER:-unitree}" \
  --robot-ssh-port "${GO2_ROBOT_SSH_PORT:-22}" \
  --robot-mapping-mode-command "${GO2_ROBOT_MAPPING_MODE_COMMAND:-/home/unitree/go2_fastlio_ws/scripts/control_mapping_mode.sh}" \
  --robot-recorder-command "${GO2_ROBOT_RECORDER_COMMAND:-/home/unitree/go2_fastlio_ws/scripts/control_mapping_recording.sh}" \
  --robot-capture-root "${GO2_ROBOT_CAPTURE_ROOT:-/data/go2/mapping-captures}" \
  --mapping-source-ready-timeout-s "${GO2_MAPPING_SOURCE_READY_TIMEOUT_S:-90}" \
  --preflight-lease-s "${GO2_MAPPING_PREFLIGHT_LEASE_S:-900}" \
  --poll-interval-s "${GO2_MAPPING_POLL_INTERVAL_S:-2}"
