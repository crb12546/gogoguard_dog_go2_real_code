#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 || "$1" != /* || "$1" == "/" ]]; then
  echo "usage: $0 /absolute/mapping-analysis-workspace" >&2
  exit 2
fi

readonly ANALYSIS_WORKSPACE="$1"
readonly REPOSITORY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly SOURCE_ROOT="${REPOSITORY_ROOT}/services/go2_mapping_pipeline/native"
readonly VERIFIER="${REPOSITORY_ROOT}/tools/verify_mapping_analysis.py"
readonly RECEIPT="${ANALYSIS_WORKSPACE}/share/go2-dependency-locks/mapping-analysis.json"

test -f /opt/ros/humble/setup.bash
test -f "${SOURCE_ROOT}/go2_mapping_analysis/package.xml"

set +u
source /opt/ros/humble/setup.bash
set -u
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "ROS_DISTRO must resolve to humble" >&2
  exit 3
fi

if [[ -f "${RECEIPT}" ]]; then
  set +u
  source "${ANALYSIS_WORKSPACE}/install/setup.bash"
  set -u
  /usr/bin/python3 "${VERIFIER}" verify \
    --source-root "${SOURCE_ROOT}" \
    --workspace "${ANALYSIS_WORKSPACE}" \
    --runtime-probe
  echo "reusing verified mapping analysis at ${ANALYSIS_WORKSPACE}"
  exit 0
fi
if [[ -e "${ANALYSIS_WORKSPACE}" || -L "${ANALYSIS_WORKSPACE}" ]]; then
  echo "refusing to overwrite mapping analysis without a verified receipt" >&2
  exit 78
fi

readonly ANALYSIS_PARENT="$(dirname "${ANALYSIS_WORKSPACE}")"
mkdir -p "${ANALYSIS_PARENT}"
temporary_workspace="$(mktemp -d "${ANALYSIS_PARENT}/.go2-mapping-analysis-build.XXXXXX")"
created_final=0
cleanup() {
  status=$?
  if [[ -d "${temporary_workspace}" ]]; then
    rm -rf -- "${temporary_workspace}"
  fi
  if [[ $status -ne 0 && $created_final -eq 1 && -d "${ANALYSIS_WORKSPACE}" ]]; then
    rm -rf -- "${ANALYSIS_WORKSPACE}"
  fi
  exit "$status"
}
trap cleanup EXIT

colcon --log-base "${temporary_workspace}/log" build \
  --base-paths "${SOURCE_ROOT}" \
  --build-base "${temporary_workspace}/build" \
  --install-base "${temporary_workspace}/install" \
  --merge-install \
  --event-handlers console_cohesion+ \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

test -x "${temporary_workspace}/install/lib/go2_mapping_analysis/go2_stability_observation_extractor"
mv "${temporary_workspace}" "${ANALYSIS_WORKSPACE}"
created_final=1

/usr/bin/python3 "${VERIFIER}" seal \
  --source-root "${SOURCE_ROOT}" \
  --workspace "${ANALYSIS_WORKSPACE}"
set +u
source "${ANALYSIS_WORKSPACE}/install/setup.bash"
set -u
/usr/bin/python3 "${VERIFIER}" verify \
  --source-root "${SOURCE_ROOT}" \
  --workspace "${ANALYSIS_WORKSPACE}" \
  --runtime-probe
created_final=0
