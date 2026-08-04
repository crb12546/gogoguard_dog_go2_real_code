#!/usr/bin/env bash
set -euo pipefail

action="${1:-}"
if [[ $# -ne 1 || ! "${action}" =~ ^(enter|exit|status)$ ]]; then
  echo "usage: $0 enter|exit|status" >&2
  exit 64
fi

unit_active() {
  systemctl --user is-active --quiet "$1"
}

recorder_active() {
  systemctl --user list-units \
    --state=active \
    --plain \
    --no-legend \
    'go2-mapping-recorder@*.service' 2>/dev/null | grep -q .
}

emit_receipt() {
  local mapping=false base=false runtime=false recorder=false
  unit_active go2-mapping-capture.service && mapping=true
  unit_active go2-fastlio-base.service && base=true
  unit_active go2-active-map-runtime.service && runtime=true
  recorder_active && recorder=true
  printf '{"schema":"go2.robot_mapping_mode.v1","action":"%s","mappingActive":%s,"baseActive":%s,"runtimeActive":%s,"recorderActive":%s}\n' \
    "${action}" "${mapping}" "${base}" "${runtime}" "${recorder}"
}

case "${action}" in
  enter)
    # Conflicts= on the mapping unit stops both motion/runtime and the normal
    # CustomMsg LiDAR generation before the PointCloud2 driver can bind.
    systemctl --user start go2-mapping-capture.service
    unit_active go2-mapping-capture.service
    ! unit_active go2-fastlio-base.service
    ! unit_active go2-active-map-runtime.service
    ;;
  exit)
    if recorder_active; then
      echo "cannot exit mapping mode while robot-side recording is active" >&2
      exit 75
    fi
    systemctl --user stop go2-mapping-capture.service
    systemctl --user start go2-fastlio-base.service go2-active-map-runtime.service
    ! unit_active go2-mapping-capture.service
    unit_active go2-fastlio-base.service
    ;;
  status)
    ;;
esac

emit_receipt
