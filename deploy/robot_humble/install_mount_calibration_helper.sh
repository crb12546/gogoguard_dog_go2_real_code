#!/usr/bin/env bash
set -euo pipefail

[[ "$(id -u)" = "0" ]] || { echo "run through sudo" >&2; exit 77; }
[[ $# -eq 5 ]] || {
  echo "usage: sudo $0 IMAGE REPOSITORY TRIAL_STATE ROBOT_ID SENSOR_ID" >&2
  exit 64
}
readonly script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
readonly repository_root="$(cd -- "$script_dir/../.." && pwd)"
readonly image="$1"
readonly repository="$2"
readonly trial_state="$3"
readonly robot_id="$4"
readonly sensor_id="$5"
[[ "$repository" = /* && "$trial_state" = /* ]] || exit 64
[[ "$image" =~ ^[A-Za-z0-9][A-Za-z0-9._/:@-]*$ ]] || exit 64
[[ "$robot_id" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] || exit 64
[[ "$sensor_id" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] || exit 64
test -f "$repository/tools/probe_mount_calibration_mode.py"
test -f "$repository/install/setup.bash"
docker image inspect "$image" >/dev/null

install -d -o root -g root -m 0755 /usr/local/libexec/go2 /etc/go2
install -o root -g root -m 0755 \
  "$repository_root/tools/run_humble_mount_calibration_capture.sh" \
  /usr/local/libexec/go2/run_humble_mount_calibration_capture.sh
install -o root -g root -m 0755 \
  "$repository_root/tools/run_humble_mount_calibration_static_trial.sh" \
  /usr/local/libexec/go2/run_humble_mount_calibration_static_trial.sh
install -o root -g root -m 0755 \
  "$script_dir/go2-mount-calibration-capture" \
  /usr/local/sbin/go2-mount-calibration-capture

temporary="$(mktemp /etc/go2/.mount-calibration.env.XXXXXX)"
trap 'rm -f "$temporary"' EXIT
{
  printf 'GO2_MOUNT_IMAGE=%q\n' "$image"
  printf 'GO2_MOUNT_REPOSITORY=%q\n' "$repository"
  printf 'GO2_MOUNT_TRIAL_STATE=%q\n' "$trial_state"
  printf 'GO2_ROBOT_ID=%q\n' "$robot_id"
  printf 'GO2_LIDAR_SENSOR_ID=%q\n' "$sensor_id"
} > "$temporary"
chown root:root "$temporary"
chmod 0600 "$temporary"
mv -f "$temporary" /etc/go2/mount-calibration.env
trap - EXIT

cat > /etc/sudoers.d/go2-mount-calibration <<'EOF'
unitree ALL=(root) NOPASSWD: /usr/local/sbin/go2-mount-calibration-capture *
EOF
chown root:root /etc/sudoers.d/go2-mount-calibration
chmod 0440 /etc/sudoers.d/go2-mount-calibration
visudo -cf /etc/sudoers.d/go2-mount-calibration >/dev/null
echo "installed passive mount-calibration helper"
