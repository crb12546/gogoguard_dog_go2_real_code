#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "usage: sudo $0 --env /absolute/mapping-worker.env [--install-only|--enable|--start] [--include-rollout]" >&2
}

environment_source=""
action="install-only"
action_count=0
include_rollout=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --env)
      environment_source="${2:-}"
      shift 2
      ;;
    --install-only|--enable|--start)
      action="${1#--}"
      action_count=$((action_count + 1))
      shift
      ;;
    --include-rollout)
      include_rollout=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      usage
      exit 2
      ;;
  esac
done

if [[ "$action_count" -gt 1 ]]; then
  echo "choose exactly one service action" >&2
  exit 2
fi

if [[ "$environment_source" != /* || ! -f "$environment_source" \
  || -L "$environment_source" ]]; then
  usage
  exit 2
fi
if [[ "$(id -u)" -ne 0 ]]; then
  echo "mapping-host service installation must run as root" >&2
  exit 77
fi
if [[ "$(uname -s)" != "Linux" || "$(uname -m)" != "x86_64" ]]; then
  echo "complete mapping host requires Linux x86_64" >&2
  exit 78
fi
# shellcheck disable=SC1091
source /etc/os-release
if [[ "${ID:-}" != "ubuntu" || "${VERSION_ID:-}" != "22.04" ]]; then
  echo "complete mapping host requires Ubuntu 22.04" >&2
  exit 78
fi

readonly DEPLOYMENT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly REPOSITORY_ROOT="$(cd "${DEPLOYMENT_ROOT}/../.." && pwd)"
readonly CANONICAL_REPOSITORY="/opt/go2/gogoguard_dog_go2_real_code"
readonly VERIFIER="${REPOSITORY_ROOT}/tools/verify_mapping_host_configuration.py"
readonly CYCLONEDDS_TEMPLATE="${DEPLOYMENT_ROOT}/cyclonedds-mapping.xml.in"
readonly CYCLONEDDS_CONFIG="/etc/go2/cyclonedds-mapping.xml"
readonly INSTALLED_ENVIRONMENT="/etc/go2/mapping-worker.env"
readonly SERVICE_USER="go2mapping"
readonly SERVICE_GROUP="go2mapping"
readonly SERVICE_HOME="/var/lib/go2mapping"
readonly BASE_SERVICES=(
  go2-site-console.service
  go2-mount-calibration-worker.service
  go2-mapping-acquisition-worker.service
  go2-release-worker.service
)
readonly ROLLOUT_SERVICE="go2-rollout-worker.service"

if [[ "$(realpath "$REPOSITORY_ROOT")" != "$CANONICAL_REPOSITORY" ]]; then
  echo "repository must be installed at $CANONICAL_REPOSITORY before system services" >&2
  exit 78
fi
test -f "$VERIFIER"
/usr/bin/python3 "$VERIFIER" verify --env "$environment_source" --scope site

if ! getent group "$SERVICE_GROUP" >/dev/null; then
  groupadd --system "$SERVICE_GROUP"
fi
if ! getent passwd "$SERVICE_USER" >/dev/null; then
  useradd \
    --system \
    --gid "$SERVICE_GROUP" \
    --home-dir "$SERVICE_HOME" \
    --create-home \
    --shell /usr/sbin/nologin \
    "$SERVICE_USER"
fi
service_home="$(getent passwd "$SERVICE_USER" | cut -d: -f6)"
service_group="$(id -gn "$SERVICE_USER")"
if [[ "$service_home" != "$SERVICE_HOME" || "$service_group" != "$SERVICE_GROUP" ]]; then
  echo "existing go2mapping account has an incompatible home or primary group" >&2
  exit 78
fi

for protected_root in /data/go2 /etc/go2 "$SERVICE_HOME"; do
  if [[ -L "$protected_root" ]]; then
    echo "mapping-host protected root must not be a symlink: $protected_root" >&2
    exit 78
  fi
done

install -d -m 0755 -o "$SERVICE_USER" -g "$SERVICE_GROUP" \
  /data/go2 \
  /data/go2/site-console \
  /data/go2/mount-calibration \
  /data/go2/mapping-intake \
  /data/go2/captures \
  /data/go2/mapping-jobs \
  /data/go2/maps \
  /data/go2/release \
  /data/go2/validation-inputs \
  /data/go2/acceptance
install -d -m 0700 -o "$SERVICE_USER" -g "$SERVICE_GROUP" \
  "$SERVICE_HOME/.ssh"
install -d -m 0755 /etc/go2 /etc/go2/calibration
if [[ "$(realpath "$environment_source")" = "$INSTALLED_ENVIRONMENT" ]]; then
  chown root:"$SERVICE_GROUP" "$INSTALLED_ENVIRONMENT"
  chmod 0640 "$INSTALLED_ENVIRONMENT"
else
  install -m 0640 -o root -g "$SERVICE_GROUP" \
    "$environment_source" "$INSTALLED_ENVIRONMENT"
fi

mount_destination="$(
  /usr/bin/python3 "$VERIFIER" value \
    --env "$INSTALLED_ENVIRONMENT" \
    --key GO2_MOUNT_CALIBRATION
)"
mount_source="${REPOSITORY_ROOT}/src/go2_site_ops/config/go2-u2-mid360.json"
if [[ "$mount_destination" != "/etc/go2/calibration/go2-u2-mid360.json" \
  || ! -f "$mount_source" || -L "$mount_source" ]]; then
  echo "fixed Go2 U2 MID-360 calibration installation is inconsistent" >&2
  exit 78
fi
install -m 0644 -o root -g root "$mount_source" "$mount_destination"

field_bind="$(
  /usr/bin/python3 "$VERIFIER" value \
    --env "$INSTALLED_ENVIRONMENT" \
    --key GO2_SITE_CONSOLE_BIND
)"
/usr/bin/python3 "$VERIFIER" render-cyclonedds \
  --template "$CYCLONEDDS_TEMPLATE" \
  --output "$CYCLONEDDS_CONFIG" \
  --address "$field_bind"

token_file="$(
  /usr/bin/python3 "$VERIFIER" value \
    --env "$INSTALLED_ENVIRONMENT" \
    --key GO2_SITE_CONSOLE_TOKEN_FILE
)"
install -d -m 0755 "$(dirname "$token_file")"
if [[ ! -e "$token_file" && ! -L "$token_file" ]]; then
  /usr/bin/python3 - "$token_file" <<'PY'
import os
import secrets
import sys

path = sys.argv[1]
descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
with os.fdopen(descriptor, "w", encoding="ascii") as handle:
    handle.write(secrets.token_hex(32) + "\n")
    handle.flush()
    os.fsync(handle.fileno())
PY
fi
if [[ -L "$token_file" || ! -f "$token_file" ]]; then
  echo "Site Console token is not a regular file: $token_file" >&2
  exit 78
fi
chown "$SERVICE_USER:$SERVICE_GROUP" "$token_file"
chmod 0600 "$token_file"

install -m 0644 "$DEPLOYMENT_ROOT"/*.service /etc/systemd/system/
systemd-analyze verify \
  /etc/systemd/system/go2-site-console.service \
  /etc/systemd/system/go2-mount-calibration-worker.service \
  /etc/systemd/system/go2-mapping-acquisition-worker.service \
  /etc/systemd/system/go2-release-worker.service \
  /etc/systemd/system/go2-rollout-worker.service
systemctl daemon-reload

if [[ "$action" = "install-only" ]]; then
  echo "mapping-host services installed but not enabled or started"
  echo "copy $token_file to the robot through the controlled credential channel"
  exit 0
fi

# Refuse to enable a service that would fail only after systemd starts it.
/usr/bin/python3 "$VERIFIER" verify \
  --env "$INSTALLED_ENVIRONMENT" \
  --scope site \
  --service-home "$SERVICE_HOME" \
  --runtime
/usr/bin/python3 "$VERIFIER" verify \
  --env "$INSTALLED_ENVIRONMENT" \
  --scope mount \
  --service-home "$SERVICE_HOME" \
  --runtime
/usr/bin/python3 "$VERIFIER" verify \
  --env "$INSTALLED_ENVIRONMENT" \
  --scope acquisition \
  --service-home "$SERVICE_HOME" \
  --runtime
/usr/bin/python3 "$VERIFIER" verify \
  --env "$INSTALLED_ENVIRONMENT" \
  --scope release \
  --service-home "$SERVICE_HOME" \
  --runtime
if [[ "$include_rollout" -eq 1 ]]; then
  /usr/bin/python3 "$VERIFIER" verify \
    --env "$INSTALLED_ENVIRONMENT" \
    --scope rollout \
    --service-home "$SERVICE_HOME" \
    --runtime
fi

systemctl enable "${BASE_SERVICES[@]}"
if [[ "$include_rollout" -eq 1 ]]; then
  systemctl enable "$ROLLOUT_SERVICE"
fi
if [[ "$action" = "start" ]]; then
  systemctl restart "${BASE_SERVICES[@]}"
  if [[ "$include_rollout" -eq 1 ]]; then
    systemctl restart "$ROLLOUT_SERVICE"
  fi
fi

echo "mapping-host service action complete: $action"
if [[ "$include_rollout" -ne 1 ]]; then
  echo "rollout remains disabled until validated mount calibration and identities are configured"
fi
