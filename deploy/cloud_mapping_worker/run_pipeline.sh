#!/usr/bin/env bash
set -euo pipefail

readonly CANONICAL_REPOSITORY="/opt/go2/gogoguard_dog_go2_real_code"
readonly REPOSITORY_ROOT="${GO2_REPOSITORY_ROOT:-${CANONICAL_REPOSITORY}}"
readonly MAPPING_PYTHON_ROOT="${GO2_MAPPING_PYTHON_ROOT:-/opt/go2/mapping-python-jazzy}"
readonly GEOSPATIAL_ROOT="${GO2_GEOSPATIAL_ROOT:-/opt/go2/geospatial}"
readonly POTREE_CONVERTER_ROOT="${GO2_POTREE_CONVERTER_ROOT:-/opt/go2/potree-converter}"
readonly GLIM_WORKSPACE="${GO2_GLIM_WORKSPACE:-/opt/go2/glim_jazzy_ws}"
readonly GLIM_DEPENDENCY_PREFIX="${GO2_GLIM_DEPENDENCY_PREFIX:-/opt/go2/glim_jazzy_deps}"
readonly ROS_SETUP="/opt/ros/jazzy/setup.bash"
readonly GLIM_SETUP="${GLIM_WORKSPACE}/install/setup.bash"
readonly PYTHON_LOCK="${REPOSITORY_ROOT}/dependencies/mapping_python_cp312_x86_64.txt"
readonly GEOSPATIAL_LOCK="${REPOSITORY_ROOT}/dependencies/geospatial_noble.lock.json"
readonly GEOSPATIAL_EXPLICIT="${REPOSITORY_ROOT}/dependencies/geospatial-linux-64.explicit.txt"
readonly POTREE_CONVERTER_LOCK="${REPOSITORY_ROOT}/dependencies/potree_converter.lock.json"
readonly PIPELINE_PACKAGE="${REPOSITORY_ROOT}/services/go2_mapping_pipeline"
readonly SITE_OPS_PACKAGE="${REPOSITORY_ROOT}/src/go2_site_ops"
readonly SERVICE_HOME="/var/lib/go2mapping"

if [[ "$REPOSITORY_ROOT" != "$CANONICAL_REPOSITORY" ]]; then
  echo "cloud mapping jobs require the canonical repository path" >&2
  exit 78
fi
if [[ "$(id -u)" -eq 0 || "$(id -un)" != "go2mapping" ]]; then
  echo "cloud mapping jobs must run as the unprivileged go2mapping user" >&2
  exit 77
fi
if [[ ! -d "$SERVICE_HOME" || -L "$SERVICE_HOME" \
  || "$(stat -c %U "$SERVICE_HOME")" != "go2mapping" ]]; then
  echo "go2mapping service home is missing or unsafe" >&2
  exit 78
fi
export HOME="$SERVICE_HOME"
cd "$SERVICE_HOME"
for required in \
  "$ROS_SETUP" \
  "$GLIM_SETUP" \
  "$PYTHON_LOCK" \
  "${REPOSITORY_ROOT}/tools/verify_mapping_python.py"; do
  if [[ ! -f "$required" || -L "$required" ]]; then
    echo "cloud mapping runtime input is missing or unsafe: $required" >&2
    exit 78
  fi
done
if [[ ! -x "${MAPPING_PYTHON_ROOT}/bin/python" ]]; then
  echo "sealed mapping Python executable is missing" >&2
  exit 78
fi

/usr/bin/python3 "${REPOSITORY_ROOT}/tools/verify_mapping_python.py" verify \
  --requirements "$PYTHON_LOCK" \
  --environment-root "$MAPPING_PYTHON_ROOT" \
  --python-prefix 3.12. >/dev/null

case "${1:-}" in
  produce-review-artifacts)
    for argument in "$@"; do
      case "$argument" in
        --pdal|--pdal=*|--gdal-translate|--gdal-translate=*|--potree-converter|--potree-converter=*|--xvfb-run|--xvfb-run=*)
          echo "cloud artifact tools are fixed by their sealed installations" >&2
          exit 78
          ;;
      esac
    done
    /usr/bin/python3 "${REPOSITORY_ROOT}/tools/verify_geospatial_environment.py" verify \
      --lock "$GEOSPATIAL_LOCK" \
      --explicit "$GEOSPATIAL_EXPLICIT" \
      --environment-root "$GEOSPATIAL_ROOT" \
      --runtime-probe >/dev/null
    /usr/bin/python3 "${REPOSITORY_ROOT}/tools/verify_potree_converter.py" verify \
      --lock "$POTREE_CONVERTER_LOCK" \
      --installation-root "$POTREE_CONVERTER_ROOT" \
      --runtime-probe >/dev/null
    set -- "$@" \
      --pdal "${GEOSPATIAL_ROOT}/bin/pdal" \
      --gdal-translate "${GEOSPATIAL_ROOT}/bin/gdal_translate" \
      --potree-converter "${POTREE_CONVERTER_ROOT}/bin/PotreeConverter" \
      --xvfb-run /usr/bin/xvfb-run
    ;;
esac

# ROS environment hooks are not guaranteed to be nounset-safe.
set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$GLIM_SETUP"
set -u

if [[ "${ROS_DISTRO:-}" != "jazzy" ]]; then
  echo "cloud mapping jobs require ROS 2 Jazzy" >&2
  exit 78
fi
export LD_LIBRARY_PATH="${GLIM_DEPENDENCY_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
export PYTHONNOUSERSITE=1
# Keep ROS's Python path for the ros2 subprocess and prepend only the two
# application packages needed by the engineering CLI.
export PYTHONPATH="${PIPELINE_PACKAGE}:${SITE_OPS_PACKAGE}:${PYTHONPATH:-}"

exec "${MAPPING_PYTHON_ROOT}/bin/python" -m go2_mapping_pipeline "$@"
