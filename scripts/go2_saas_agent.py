#!/usr/bin/env python3
"""Go2 SaaS adapter for GoGoGuard heartbeat, video upload, and commands.

Designed for the Orin ROS2 Foxy environment. The script intentionally uses only
Python standard-library modules so it can run on the robot without extra pip
packages. Secrets are read from the process environment, normally sourced from
`~/.config/go2_saas.env` on the Orin; do not store tokens in this repository.
"""
from __future__ import print_function

import argparse
import copy
import csv
import datetime
import fcntl
import hashlib
import json
import math
import multiprocessing
import os
import queue
import re
import shlex
import ssl
import subprocess
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from pathlib import Path


WS = os.environ.get("GO2_WS", "/home/unitree/go2_fastlio_ws")
ROUTES_DIR = Path(os.environ.get("GO2_ROUTES_DIR", str(Path(WS) / "src/go2_fastlio_patrol/routes")))
PCD_DIR = Path(os.environ.get("GO2_PCD_DIR", str(Path(WS) / "maps/console")))
VIDEO_DIR = Path(os.environ.get("GO2_VIDEO_DIR", str(Path(WS) / "patrol_logs/videos")))
OUTBOX_DIR = Path(os.environ.get("GO2_OUTBOX_DIR", str(Path(WS) / "patrol_logs/outbox")))
PATROL_RUNS_DIR = Path(os.environ.get("GO2_PATROL_RUNS_DIR", str(Path(WS) / "patrol_logs/runs")))
VIDEO_RUN_DIR = Path(os.environ.get("GO2_VIDEO_RUN_DIR", str(Path(WS) / "patrol_logs/run")))
SERVICE_VIDEO_RUN_FILE = VIDEO_RUN_DIR / "video.run"
PATROL_VIDEO_ACTIVE_FILE = VIDEO_RUN_DIR / "patrol_video.active"
CURRENT_PATROL_RUN_FILE = VIDEO_RUN_DIR / "current_patrol_run"
DEFAULT_BACKEND_BASE = "https://39.96.37.187/api/v1"
DEFAULT_ROBOT_ID = "go2-tju-01"
DEFAULT_ASSET_ENDPOINT = "/robot/asset/upload"
DEFAULT_VIDEO_ENDPOINT = "/robot/video/upload"
DEFAULT_PLAN_ENDPOINT = "/devices/plan"
OUTBOX_MAX_BACKOFF = int(os.environ.get("GO2_OUTBOX_MAX_BACKOFF", "300"))
MIN_VALID_EPOCH = int(os.environ.get("GO2_MIN_VALID_EPOCH", "1704067200"))
MIN_VALID_YEAR = int(os.environ.get("GO2_MIN_VALID_YEAR", "2024"))
MEDIA_TIMESTAMP_RE = re.compile(r"(?:^|[_-])(?P<date>\d{8})[_-]\d{6}")

GOTO_COMMANDS = set(["move", "walk", "go", "goto", "navigate"])
START_PATROL_COMMANDS = set(["start_patrol", "patrol_start", "follow_route", "start_route", "auto_patrol", "auto_inspection"])
STOP_PATROL_COMMANDS = set(["stop_patrol", "patrol_stop", "stop_route"])
# camera_start_loop / camera_stop_loop 已移除:二者操作 /tmp/z1pro_video_loop.sh,
# 而该文件全仓无任何脚本生成;真正的视频门控是 patrol_logs/run/patrol_video.active。
# 保留会误导运维:云端点击后返回 CAMERA_LOOP_STOPPED,实际什么也没发生。
SAFE_COMMANDS = set(["ping", "noop", "status", "start_base", "stop_base"])
STATE_CHANGING_COMMANDS = (
    START_PATROL_COMMANDS
    | STOP_PATROL_COMMANDS
    | GOTO_COMMANDS
    | set(["start_base", "stop_base"])
)
COMMAND_LEDGER_SCHEMA = "go2.command_execution_ledger.v1"
COMMAND_LEDGER_MAX_ENTRIES = int(
    os.environ.get("GO2_COMMAND_LEDGER_MAX_ENTRIES", "2048")
)

ROUTE_NAME_RE = re.compile(r"^[A-Za-z0-9_\-]{1,80}(\.csv)?$")
PATROL_ROSBAG_TOPICS = (
    "/Odometry",
    "/livox/imu",
    "/lf/sportmodestate",
    "/patrol_cmd",
    "/cmd_vel",
    "/api/sport/request",
    "/tf",
    "/tf_static",
)
PATROL_ROSBAG_READY_ATTEMPTS = 50
PATROL_ROSBAG_READY_POLL_SECONDS = 0.2
PATROL_GUARD_READY_ATTEMPTS = 50
PATROL_GUARD_READY_POLL_SECONDS = 0.2
_WARM_RUNTIME_CLIENT = None


def now_local_text():
    return time.strftime("%Y-%m-%d %H:%M:%S")


def now_text():
    return time.strftime("%Y-%m-%dT%H:%M:%S%z")


def wall_time_is_valid(epoch=None):
    return float(time.time() if epoch is None else epoch) >= MIN_VALID_EPOCH


def wait_for_valid_wall_time(timeout=180, sleep_sec=2):
    started = time.monotonic()
    while not wall_time_is_valid():
        elapsed = time.monotonic() - started
        print("WAIT_VALID_TIME wall clock not synced yet: %s" % now_local_text(), flush=True)
        if timeout > 0 and elapsed >= timeout:
            print("WAIT_VALID_TIME_TIMEOUT elapsed=%.1fs" % elapsed, file=sys.stderr, flush=True)
            return False
        time.sleep(sleep_sec)
    return True


def loop_wall_time_ready(label, sleep_sec=5):
    if wall_time_is_valid():
        return True
    print("%s_WAIT_VALID_TIME wall clock invalid: %s" % (label, now_local_text()), flush=True)
    time.sleep(sleep_sec)
    return False


def invalid_media_time_reason(path, stat=None):
    name = Path(path).name
    match = MEDIA_TIMESTAMP_RE.search(name)
    if match:
        try:
            year = int(match.group("date")[:4])
            if year < MIN_VALID_YEAR:
                return "filename_year_%s" % year
        except ValueError:
            pass
    try:
        stat = stat or Path(path).stat()
        if stat.st_mtime < MIN_VALID_EPOCH:
            return "mtime_%s" % int(stat.st_mtime)
    except OSError as exc:
        return "stat_error_%s" % exc
    return ""


def backend_base():
    return os.environ.get("GO2_BACKEND_BASE", DEFAULT_BACKEND_BASE).rstrip("/")


def build_url(path):
    if not path.startswith("/"):
        path = "/" + path
    return backend_base() + path


def robot_id_arg(value=None):
    return value or os.environ.get("GO2_ROBOT_ID", DEFAULT_ROBOT_ID)


def auth_headers():
    token = os.environ.get("GO2_AUTH_TOKEN") or os.environ.get("GOGOGUARD_TOKEN")
    if not token:
        return {}
    header = os.environ.get("GO2_AUTH_HEADER", "Authorization")
    if header.lower() == "authorization" and not token.lower().startswith(("bearer ", "basic ")):
        token = "Bearer " + token
    return {header: token}


def device_token_headers():
    token = os.environ.get("GO2_DEVICE_TOKEN") or os.environ.get("GO2_PLAN_TOKEN")
    return {"X-Device-Token": token} if token else {}


def tls_context(url):
    verify = os.environ.get("GO2_BACKEND_VERIFY_TLS", "0").lower() in ("1", "true", "yes")
    if url.startswith("https://") and not verify:
        return ssl._create_unverified_context()
    return None


def parse_json_text(text):
    try:
        return json.loads(text)
    except Exception:  # noqa: BLE001
        return None


def outbox_dirs():
    return {
        "pending": OUTBOX_DIR / "pending",
        "inflight": OUTBOX_DIR / "inflight",
        "failed": OUTBOX_DIR / "failed",
    }


def ensure_outbox_dirs():
    for path in outbox_dirs().values():
        path.mkdir(parents=True, exist_ok=True)


def safe_job_part(value, limit=80):
    value = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(value or "job"))
    value = value.strip("._-") or "job"
    return value[:limit]


def read_json_file(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except Exception:
        return None


def outbox_has_dedupe(dedupe_key):
    if not dedupe_key:
        return False
    ensure_outbox_dirs()
    dirs = outbox_dirs()
    for base in (dirs["pending"], dirs["inflight"]):
        for path in base.glob("*.json"):
            data = read_json_file(path)
            if isinstance(data, dict) and data.get("dedupeKey") == dedupe_key:
                return True
    return False


def enqueue_outbox_job(kind, endpoint, payload=None, file_path=None, fields=None, timeout=12, dedupe_key="", reason=""):
    ensure_outbox_dirs()
    dedupe_key = dedupe_key or "%s:%s:%s" % (kind, endpoint, uuid.uuid4().hex)
    if outbox_has_dedupe(dedupe_key):
        print("OUTBOX_DUPLICATE", dedupe_key)
        return 0

    job_id = "%s_%s_%s" % (int(time.time()), safe_job_part(kind), uuid.uuid4().hex[:10])
    job = {
        "schema": 1,
        "id": job_id,
        "kind": kind,
        "endpoint": endpoint,
        "payload": payload,
        "file": str(file_path) if file_path else "",
        "fields": fields or {},
        "timeout": timeout,
        "dedupeKey": dedupe_key,
        "reason": reason,
        "attempts": 0,
        "createdAt": now_text(),
        "createdAtEpoch": time.time(),
        "nextAttemptEpoch": 0,
    }
    pending = outbox_dirs()["pending"]
    tmp = pending / (job_id + ".tmp")
    final = pending / (job_id + ".json")
    tmp.write_text(json.dumps(job, ensure_ascii=False, sort_keys=True, indent=2), encoding="utf-8")
    tmp.replace(final)
    print("OUTBOX_ENQUEUED", kind, dedupe_key, "reason=%s" % reason)
    return 0


def requeue_outbox_job(path, job, error):
    dirs = outbox_dirs()
    attempts = int(job.get("attempts") or 0) + 1
    delay = min(OUTBOX_MAX_BACKOFF, max(5, 5 * (2 ** min(attempts - 1, 6))))
    job["attempts"] = attempts
    job["lastError"] = str(error)[-500:]
    job["lastAttemptAt"] = now_text()
    job["nextAttemptEpoch"] = time.time() + delay
    target = dirs["pending"] / Path(path).name
    Path(path).write_text(json.dumps(job, ensure_ascii=False, sort_keys=True, indent=2), encoding="utf-8")
    Path(path).replace(target)
    print("OUTBOX_RETRY", job.get("id"), "attempts=%s" % attempts, "delay=%ss" % delay, "error=%s" % job["lastError"])


def fail_outbox_job(path, job, error):
    dirs = outbox_dirs()
    job["failedAt"] = now_text()
    job["lastError"] = str(error)[-500:]
    target = dirs["failed"] / Path(path).name
    Path(path).write_text(json.dumps(job, ensure_ascii=False, sort_keys=True, indent=2), encoding="utf-8")
    Path(path).replace(target)
    print("OUTBOX_FAILED", job.get("id"), error)


def recover_stale_inflight(max_age=600):
    ensure_outbox_dirs()
    dirs = outbox_dirs()
    now = time.time()
    for path in dirs["inflight"].glob("*.json"):
        try:
            if now - path.stat().st_mtime >= max_age:
                path.replace(dirs["pending"] / path.name)
        except Exception as exc:  # noqa: BLE001
            print("OUTBOX_RECOVER_ERROR", repr(exc), file=sys.stderr)


def send_outbox_job(job):
    kind = job.get("kind")
    endpoint = job.get("endpoint")
    timeout = float(job.get("timeout") or 12)
    if kind == "json":
        return post_json(endpoint, job.get("payload") or {}, dry_run=False, timeout=timeout)
    if kind == "file":
        file_path = Path(job.get("file") or "")
        if not file_path.exists() or file_path.stat().st_size <= 0:
            return 2
        fields = job.get("fields") or {}
        asset_kind = str(fields.get("kind") or fields.get("assetType") or "").lower()
        if asset_kind in ("video", "image"):
            reason = invalid_media_time_reason(file_path)
            if reason:
                print("OUTBOX_DROP_INVALID_MEDIA_TIME file=%s reason=%s" % (file_path, reason), file=sys.stderr)
                return 2
        return post_multipart(file_path, job.get("fields") or {}, endpoint, dry_run=False, timeout=timeout)
    print("OUTBOX_UNKNOWN_KIND", kind, file=sys.stderr)
    return 2


def drain_outbox_once(max_jobs=20):
    ensure_outbox_dirs()
    recover_stale_inflight()
    dirs = outbox_dirs()
    now = time.time()
    sent = 0
    attempted = 0
    for path in sorted(dirs["pending"].glob("*.json")):
        if attempted >= max_jobs:
            break
        inflight = dirs["inflight"] / path.name
        try:
            path.replace(inflight)
        except Exception:
            continue
        job = read_json_file(inflight)
        if not isinstance(job, dict):
            fail_outbox_job(inflight, {"id": inflight.stem}, "invalid json job")
            continue
        if float(job.get("nextAttemptEpoch") or 0) > now:
            try:
                inflight.replace(path)
            except OSError as exc:
                print("OUTBOX_REQUEUE_NOT_DUE_ERROR", repr(exc), file=sys.stderr)
            continue
        attempted += 1
        rc = send_outbox_job(job)
        if rc == 0:
            print("OUTBOX_SENT", job.get("id"), job.get("kind"), job.get("dedupeKey"))
            try:
                inflight.unlink()
            except OSError:
                pass
            sent += 1
        elif rc == 2:
            fail_outbox_job(inflight, job, "permanent send error")
        else:
            requeue_outbox_job(inflight, job, "send failed rc=%s" % rc)
    print("OUTBOX_DRAIN attempted=%s sent=%s" % (attempted, sent))
    return 0 if attempted == sent else 1


def post_json_capture(path, payload, dry_run=False, timeout=12):
    url = build_url(path)
    body = json.dumps(payload, ensure_ascii=False, sort_keys=True, indent=2)
    if dry_run:
        print("DRY_RUN_POST", url)
        print(body)
        return 0, None, body, payload

    headers = {"Content-Type": "application/json", "Accept": "application/json"}
    headers.update(auth_headers())
    request = urllib.request.Request(url, data=body.encode("utf-8"), headers=headers, method="POST")
    try:
        response = urllib.request.urlopen(request, timeout=timeout, context=tls_context(url))
        text = response.read().decode("utf-8", errors="replace")
        print("POST", url, "status=%s" % response.getcode())
        print(text)
        return (0 if 200 <= response.getcode() < 300 else 1), response.getcode(), text, parse_json_text(text)
    except urllib.error.HTTPError as exc:
        text = exc.read().decode("utf-8", errors="replace")
        print("POST", url, "status=%s" % exc.code)
        print(text)
        return (0 if 200 <= exc.code < 300 else 1), exc.code, text, parse_json_text(text)
    except Exception as exc:  # noqa: BLE001
        print("POST_ERROR", url, repr(exc), file=sys.stderr)
        return 1, None, repr(exc), None


def post_json(path, payload, dry_run=False, timeout=12):
    rc, _, _, _ = post_json_capture(path, payload, dry_run=dry_run, timeout=timeout)
    return rc


def get_json_capture(path, dry_run=False, timeout=12, include_auth=True, include_device_token=True):
    url = build_url(path)
    if dry_run:
        print("DRY_RUN_GET", url)
        return 0, None, "", None

    headers = {"Accept": "application/json"}
    if include_auth:
        headers.update(auth_headers())
    if include_device_token:
        headers.update(device_token_headers())
    request = urllib.request.Request(url, headers=headers, method="GET")
    try:
        response = urllib.request.urlopen(request, timeout=timeout, context=tls_context(url))
        text = response.read().decode("utf-8", errors="replace")
        print("GET", url, "status=%s" % response.getcode())
        print(text)
        return (0 if 200 <= response.getcode() < 300 else 1), response.getcode(), text, parse_json_text(text)
    except urllib.error.HTTPError as exc:
        text = exc.read().decode("utf-8", errors="replace")
        print("GET", url, "status=%s" % exc.code)
        print(text)
        return (0 if 200 <= exc.code < 300 else 1), exc.code, text, parse_json_text(text)
    except Exception as exc:  # noqa: BLE001
        print("GET_ERROR", url, repr(exc), file=sys.stderr)
        return 1, None, repr(exc), None


def endpoint_for(kind):
    env_key = {
        "route": "GO2_ROUTE_UPLOAD_ENDPOINT",
        "pcd": "GO2_PCD_UPLOAD_ENDPOINT",
        "video": "GO2_VIDEO_UPLOAD_ENDPOINT",
        "image": "GO2_VIDEO_UPLOAD_ENDPOINT",
    }.get(kind, "GO2_ASSET_UPLOAD_ENDPOINT")
    default = DEFAULT_VIDEO_ENDPOINT if kind in ("video", "image") else DEFAULT_ASSET_ENDPOINT
    return os.environ.get(env_key) or os.environ.get("GO2_ASSET_UPLOAD_ENDPOINT") or default


def guess_mime(path):
    suffix = path.suffix.lower()
    if suffix == ".csv":
        return "text/csv"
    if suffix == ".pcd":
        return "application/octet-stream"
    if suffix == ".mp4":
        return "video/mp4"
    if suffix in (".jpg", ".jpeg"):
        return "image/jpeg"
    return "application/octet-stream"


def post_multipart(path, fields, endpoint, dry_run=False, timeout=180):
    url = build_url(endpoint)
    if dry_run:
        print("DRY_RUN_UPLOAD", url)
        print(json.dumps({"file": str(path), "fields": fields}, ensure_ascii=False, sort_keys=True, indent=2))
        return 0

    boundary = "----go2saas" + uuid.uuid4().hex
    chunks = []
    for key, value in fields.items():
        chunks.append((
            "--%s\r\n"
            "Content-Disposition: form-data; name=\"%s\"\r\n\r\n%s\r\n"
        ) % (boundary, key, value))
    chunks.append((
        "--%s\r\n"
        "Content-Disposition: form-data; name=\"file\"; filename=\"%s\"\r\n"
        "Content-Type: %s\r\n\r\n"
    ) % (boundary, path.name, guess_mime(path)))

    try:
        body = b"".join(item.encode("utf-8") for item in chunks)
        body += path.read_bytes()
        body += ("\r\n--%s--\r\n" % boundary).encode("utf-8")
        headers = {"Content-Type": "multipart/form-data; boundary=" + boundary, "Accept": "application/json"}
        headers.update(auth_headers())
        request = urllib.request.Request(url, data=body, headers=headers, method="POST")
        response = urllib.request.urlopen(request, timeout=timeout, context=tls_context(url))
        text = response.read().decode("utf-8", errors="replace")
        print("HTTP status=%s" % response.getcode())
        print(text)
        return 0 if 200 <= response.getcode() < 300 else 1
    except urllib.error.HTTPError as exc:
        text = exc.read().decode("utf-8", errors="replace")
        print("HTTP status=%s" % exc.code)
        print(text)
        return 0 if 200 <= exc.code < 300 else 1
    except Exception as exc:  # noqa: BLE001
        print("UPLOAD_ERROR", url, repr(exc), file=sys.stderr)
        return 1


def shell_out(cmd, timeout=3):
    try:
        run = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    except Exception as exc:  # noqa: BLE001
        return "", str(exc), 255
    return run.stdout.strip(), run.stderr.strip(), run.returncode


def process_status():
    out, _, _ = shell_out(["ps", "-eo", "comm=,args="], timeout=4)
    checks = {
        "livox": r"livox_ros_driver2_node|livox_ros_drive",
        "fastlio": r"fastlio_mapping",
        "recorder": r"route_recorder",
        "safe": r"unitree_safe_cmd_node",
        "follower": r"waypoint_follower",
        "pcd": r"go2map_capture",
        # 原为 r"z1pro_video_loop\.sh" —— 该进程全仓无人生成,此项恒为 False,
        # 实际靠下面的 PATROL_VIDEO_ACTIVE_FILE 兜底。改为探测真实取流进程。
        "camera_loop": r"go2_builtin_camera_capture|z1pro_capture\.sh|gst-launch-1\.0",
    }
    status = {key: bool(re.search(pattern, out)) for key, pattern in checks.items()}
    # The systemd video worker remains alive while idle.  Report recording only
    # when a console loop exists or a patrol has explicitly enabled video.
    status["camera_loop"] = status["camera_loop"] or PATROL_VIDEO_ACTIVE_FILE.exists()
    return status


def patrol_control_running():
    out, _, _ = shell_out(["ps", "-eo", "comm=,args="], timeout=4)
    # The follower defines the patrol lifetime.  Safety/UDP bridge processes can
    # intentionally remain alive after a once-only route has completed.
    return bool(re.search(r"waypoint_follower", out))


def count_csv_points(path):
    try:
        with path.open("r") as handle:
            return max(0, sum(1 for _ in handle) - 1)
    except Exception:  # noqa: BLE001
        return None


def pcd_points(path):
    try:
        with path.open("r") as handle:
            for line in handle:
                if line.startswith("POINTS "):
                    return int(line.split()[1])
    except Exception:  # noqa: BLE001
        return None
    return None


def describe_file(path, kind):
    stat = path.stat()
    item = {
        "kind": kind,
        "path": str(path),
        "name": path.name,
        "size": stat.st_size,
        "mtime": int(stat.st_mtime),
        "mtimeText": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(stat.st_mtime)),
    }
    if kind == "route":
        item["points"] = count_csv_points(path)
    elif kind == "pcd":
        item["points"] = pcd_points(path)
    return item


def latest_paths(patterns, limit):
    paths = []
    for pattern in patterns:
        paths.extend(pattern)
    existing = [path for path in paths if path.is_file()]
    existing.sort(key=lambda path: path.stat().st_mtime, reverse=True)
    return existing[:limit]


def asset_manifest(robot_id, limit=8):
    routes = latest_paths([ROUTES_DIR.glob("*.csv"), ROUTES_DIR.glob("records/*/route.csv")], limit)
    pcds = latest_paths([PCD_DIR.glob("*.pcd")], limit)
    videos = valid_media_files(limit=limit * 4)[:limit]
    return {
        "robotId": robot_id,
        "generatedAt": now_text(),
        "routes": [describe_file(path, "route") for path in routes],
        "pcds": [describe_file(path, "pcd") for path in pcds],
        "media": [describe_file(path, "video" if path.suffix.lower() == ".mp4" else "image") for path in videos],
    }


def resolve_named_path(value, base_dir, suffix):
    if not value:
        return None
    path = Path(value)
    if path.is_absolute():
        return path
    name = value if value.endswith(suffix) else value + suffix
    return base_dir / name


def resolve_route(value):
    return resolve_named_path(value, ROUTES_DIR, ".csv")


def resolve_pcd(value):
    return resolve_named_path(value, PCD_DIR, ".pcd")


def env_bool(name, default=False):
    value = os.environ.get(name)
    if value in (None, ""):
        return default
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def bool_param(params, keys, default=False):
    for key in keys:
        value = params.get(key)
        if value in (None, ""):
            continue
        if isinstance(value, bool):
            return value
        return str(value).strip().lower() in ("1", "true", "yes", "on")
    return default


def strict_bool(value, name):
    if isinstance(value, bool):
        return value
    normalized = str(value).strip().lower()
    if normalized in ("1", "true", "yes", "on"):
        return True
    if normalized in ("0", "false", "no", "off"):
        return False
    raise ValueError("invalid boolean for %s: %r" % (name, value))


def localization_mode_from_params(params):
    """Choose the versioned-map runtime, with old CSV modes opt-in only."""
    mode_keys = ("localizationMode", "localization_mode")
    requested_modes = []
    for key in mode_keys:
        value = params.get(key)
        if value in (None, ""):
            continue
        normalized = str(value).strip().lower().replace("-", "_")
        aliases = {
            "map": "map",
            "active_map": "map",
            "versioned_map": "map",
            "continuous": "map",
            "manual": "manual_anchor",
            "manual_anchor": "manual_anchor",
            "start_anchor": "manual_anchor",
            "origin": "manual_anchor",
            "direct": "manual_anchor",
            "origin_direct": "manual_anchor",
            "none": "manual_anchor",
            "pcd": "pcd",
            "relocalize": "pcd",
            "relocalization": "pcd",
        }
        if normalized not in aliases:
            raise ValueError(
                "invalid localization mode %r; use map (legacy: manual_anchor or pcd)"
                % value
            )
        requested_modes.append(aliases[normalized])

    if requested_modes:
        if len(set(requested_modes)) != 1:
            raise ValueError("conflicting localization mode parameters")
        mode = requested_modes[0]
    else:
        legacy_keys = (
            "relocalize",
            "useRelocalization",
            "use_relocalization",
            "mapRelocalize",
            "map_relocalize",
        )
        legacy_values = []
        for key in legacy_keys:
            value = params.get(key)
            if value in (None, ""):
                continue
            legacy_values.append(strict_bool(value, key))
        if legacy_values:
            if len(set(legacy_values)) != 1:
                raise ValueError("conflicting relocalize parameters")
            mode = "pcd" if legacy_values[0] else "manual_anchor"
        else:
            configured = os.environ.get(
                "GO2_PATROL_LOCALIZATION_MODE", "map"
            )
            mode = (
                str(configured).strip().lower().replace("-", "_")
                or "map"
            )
            if mode in (
                "manual",
                "start_anchor",
                "origin",
                "direct",
                "origin_direct",
                "none",
            ):
                mode = "manual_anchor"
            elif mode in ("relocalize", "relocalization", "map"):
                mode = "map" if mode == "map" else "pcd"
            elif mode in ("active_map", "versioned_map", "continuous"):
                mode = "map"
            if mode not in ("map", "manual_anchor", "pcd"):
                raise ValueError(
                    "invalid GO2_PATROL_LOCALIZATION_MODE=%r; "
                    "use map (legacy: manual_anchor or pcd)"
                    % configured
                )

    require_keys = (
        "requireRelocalize",
        "require_relocalize",
        "requireRelocalization",
        "require_relocalization",
    )
    required = False
    for key in require_keys:
        value = params.get(key)
        if value in (None, ""):
            continue
        required = strict_bool(value, key)
        break
    if required and mode not in ("map", "pcd"):
        raise ValueError(
            "requireRelocalize=true requires localizationMode=map or legacy pcd"
        )
    return mode


def legacy_patrol_enabled():
    return os.environ.get("GO2_ALLOW_LEGACY_PATROL", "0").strip().lower() in (
        "1",
        "true",
        "yes",
        "on",
    )


def route_map_candidates(route_path):
    stem = Path(route_path).stem
    stems = []

    def add(value):
        value = str(value or "").strip("._-")
        if value and value not in stems:
            stems.append(value)

    add(stem)
    lower = stem.lower()
    for suffix in ("-lx", "_lx", "-route", "_route", "-csv", "_csv", "csv"):
        if lower.endswith(suffix) and len(stem) > len(suffix):
            add(stem[: -len(suffix)])
    add(stem.replace("-lx", "").replace("_lx", ""))
    return stems


def resolve_route_map(route_path, params):
    expected_names = {stem + ".pcd" for stem in route_map_candidates(route_path)}
    explicit = param_first(params, [
        "pcd", "pcdFile", "pcd_file", "map", "mapFile", "map_file", "mapName", "map_name",
    ])
    if explicit:
        path = Path(explicit)
        if path.is_absolute():
            candidate = path
        else:
            name = path.name if path.name.endswith(".pcd") else path.name + ".pcd"
            candidate = PCD_DIR / name
        if not candidate.is_file():
            raise RuntimeError("explicit map pcd not found: %s" % candidate)
        if candidate.name not in expected_names:
            raise RuntimeError(
                "explicit map pcd must match route name (expected one of %s, got %s)"
                % (", ".join(sorted(expected_names)), candidate.name)
            )
        return candidate, "explicit"

    for stem in route_map_candidates(route_path):
        candidate = PCD_DIR / (stem + ".pcd")
        if candidate.is_file():
            return candidate, "stem:%s" % stem
    return None, ""


def route_relocalization_plan(route_path, params):
    mode = localization_mode_from_params(params)
    plan = {
        "mode": mode,
        "enabled": True,
        "manualAnchor": mode == "manual_anchor",
        "pcdRelocalization": mode == "pcd",
        "required": True,
        "usesPcd": mode == "pcd",
        "mapPath": "",
        "mapSource": "",
        "runtimeRoutePath": "",
        "reason": "",
    }
    if mode == "manual_anchor":
        plan["reason"] = (
            "manual_start_anchor: current stationary pose is treated as "
            "route waypoint 0"
        )
        return plan

    map_path, source = resolve_route_map(route_path, params)
    if map_path is None:
        raise RuntimeError(
            "route relocalization requires a same-name pcd map for: %s; "
            "to run without any transform, explicitly send relocalize=false only after verifying both use the same odometry frame"
            % Path(route_path).name
        )

    runtime_name = "%s_%d.csv" % (safe_job_part(Path(route_path).stem, limit=70), int(time.time()))
    runtime_path = Path("/tmp/go2_route_runtime") / runtime_name
    plan.update({
        "enabled": True,
        "mapPath": str(map_path),
        "mapSource": source,
        "runtimeRoutePath": str(runtime_path),
        "reason": "map relocalization before patrol",
    })
    return plan


def valid_media_files(limit=40):
    paths = latest_paths(
        [
            VIDEO_DIR.glob("z1pro*.mp4"),
            VIDEO_DIR.glob("z1pro*.jpg"),
            VIDEO_DIR.glob("z1pro*.jpeg"),
            VIDEO_DIR.glob("unitree_builtin*.mp4"),
            VIDEO_DIR.glob("unitree_builtin*.jpg"),
            VIDEO_DIR.glob("unitree_builtin*.jpeg"),
        ],
        limit,
    )
    valid = []
    for path in paths:
        try:
            stat = path.stat()
        except OSError:
            continue
        if stat.st_size <= 0:
            continue
        reason = invalid_media_time_reason(path, stat=stat)
        if reason:
            print("SKIP_MEDIA_INVALID_TIME file=%s reason=%s" % (path, reason), file=sys.stderr)
            continue
        valid.append(path)
    return valid


def resolve_media(value, cycle_index=0):
    if not value or value == "latest":
        files = valid_media_files(limit=40)
        return files[0] if files else None
    if value == "cycle":
        files = valid_media_files(limit=40)
        if not files:
            return None
        return files[cycle_index % len(files)]
    path = Path(value)
    if path.is_absolute():
        return path
    return VIDEO_DIR / value


def yaw_from_quat(q):
    import math

    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def collect_ros(timeout_sec=1.5):
    data = {"ok": False, "errors": []}
    try:
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
    except Exception as exc:  # noqa: BLE001
        data["errors"].append("ros_import: " + repr(exc))
        return data

    try:
        from unitree_go.msg import LowState, SportModeState
    except Exception as exc:  # noqa: BLE001
        LowState = None
        SportModeState = None
        data["errors"].append("unitree_go_import: " + repr(exc))

    class Collector(Node):
        def __init__(self):
            super().__init__("go2_saas_agent")
            self.odom = None
            self.localization_pose = None
            self.runtime = None
            self.low = None
            self.sport = None
            self.create_subscription(Odometry, "/Odometry", self.on_odom, 5)
            self.create_subscription(
                PoseWithCovarianceStamped,
                "/localization/pose",
                self.on_localization_pose,
                5,
            )
            runtime_qos = QoSProfile(depth=1)
            runtime_qos.reliability = ReliabilityPolicy.RELIABLE
            runtime_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
            self.create_subscription(
                String,
                "/go2/runtime/status",
                self.on_runtime,
                runtime_qos,
            )
            if LowState is not None:
                self.create_subscription(LowState, "/lf/lowstate", self.on_low, 5)
            if SportModeState is not None:
                self.create_subscription(SportModeState, "/lf/sportmodestate", self.on_sport, 5)

        def on_odom(self, msg):
            self.odom = msg

        def on_localization_pose(self, msg):
            self.localization_pose = msg

        def on_runtime(self, msg):
            value = parse_json_text(msg.data)
            self.runtime = value if isinstance(value, dict) else None

        def on_low(self, msg):
            self.low = msg

        def on_sport(self, msg):
            self.sport = msg

    try:
        rclpy.init(args=None)
        node = Collector()
        deadline = time.time() + timeout_sec
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.odom is not None and (LowState is None or node.low is not None) and (SportModeState is None or node.sport is not None):
                break
        if node.localization_pose is not None:
            pose = node.localization_pose.pose.pose
            data["pose"] = {
                "frame": "map",
                "source": "/localization/pose",
                "x": round(float(pose.position.x), 3),
                "y": round(float(pose.position.y), 3),
                "z": round(float(pose.position.z), 3),
                "yaw": round(float(yaw_from_quat(pose.orientation)), 3),
            }
        elif node.odom is not None:
            pose = node.odom.pose.pose
            data["pose"] = {
                "frame": node.odom.header.frame_id or "odom",
                "source": "/Odometry",
                "x": round(float(pose.position.x), 3),
                "y": round(float(pose.position.y), 3),
                "z": round(float(pose.position.z), 3),
                "yaw": round(float(yaw_from_quat(pose.orientation)), 3),
            }
        if node.runtime is not None:
            data["runtime"] = node.runtime
        if node.low is not None:
            low = node.low
            temps = [int(item.temperature) for item in low.motor_state[:12]]
            data["battery"] = {
                "soc": int(low.bms_state.soc),
                "powerV": round(float(low.power_v), 2),
                "powerA": round(float(low.power_a), 2),
                "motorMaxTemp": max(temps) if temps else None,
                "bodyTemp": [int(low.temperature_ntc1), int(low.temperature_ntc2)],
            }
        if node.sport is not None:
            sport = node.sport
            data["sport"] = {
                "errorCode": int(sport.error_code),
                "mode": int(sport.mode),
                "gait": int(sport.gait_type),
                "vx": round(float(sport.velocity[0]), 3),
                "vyaw": round(float(sport.yaw_speed), 3),
            }
        data["ok"] = bool(
            data.get("pose")
            or data.get("battery")
            or data.get("sport")
            or data.get("runtime")
        )
        node.destroy_node()
        rclpy.shutdown()
    except Exception as exc:  # noqa: BLE001
        data["errors"].append("ros_collect: " + repr(exc))
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
    return data


def current_pose(timeout_sec=0.8):
    return collect_ros(timeout_sec).get("pose")


def network_summary():
    hostname, _, _ = shell_out(["hostname"], timeout=2)
    addrs, _, _ = shell_out(["hostname", "-I"], timeout=2)
    route, _, _ = shell_out(["sh", "-c", "ip route show default 2>/dev/null | head -1"], timeout=2)
    return {"hostname": hostname, "addresses": addrs.split(), "defaultRoute": route}


def infer_status(processes):
    # The final safety node is deliberately always warm in the new runtime;
    # its presence no longer means the dog is moving.
    if processes.get("follower"):
        return "patrolling"
    if processes.get("pcd"):
        return "scan"
    if processes.get("camera_loop"):
        return "video_recording"
    if processes.get("fastlio") or processes.get("livox"):
        return "ready"
    return "idle"


def infer_runtime_status(runtime, processes):
    if not isinstance(runtime, dict) or runtime.get("schema") != "go2.runtime_status.v1":
        return infer_status(processes)
    state = runtime.get("state")
    if state in ("PATROLLING", "STARTING", "STOPPING"):
        return "patrolling"
    if state in ("READY", "COMPLETED"):
        return "ready"
    if state in ("FAULT", "DEGRADED"):
        return "error"
    if state in ("LOCALIZING", "POSITIONING", "BOOTING"):
        return "initializing"
    return "idle"


def current_route_file():
    out, _, _ = shell_out(["ps", "-eo", "args="], timeout=3)
    match = re.search(r"route_file:=([^\s]+\.csv)", out)
    return match.group(1) if match else ""


def heartbeat_payload(args):
    rid = robot_id_arg(args.robot_id)
    ros = collect_ros(args.ros_timeout)
    pose = ros.get("pose")
    sport = ros.get("sport") or {}
    processes = process_status()
    runtime = ros.get("runtime") or {}
    route_file = current_route_file()
    payload = {
        "robotId": rid,
        "time": now_local_text(),
        "timestamp": int(time.time()),
        "sentAt": now_text(),
        "agent": "go2_saas_agent",
        "status": infer_runtime_status(runtime, processes),
        "pose": pose,
        "position": pose,
        "motion": {
            "position": pose,
            "yaw_rad": pose.get("yaw") if pose else None,
            "velocity": {"vx": sport.get("vx"), "vyaw": sport.get("vyaw")},
        },
        "patrol": {
            "running": runtime.get("state") in ("PATROLLING", "STARTING"),
            "mapVersion": runtime.get("mapVersion"),
            "routeId": runtime.get("routeId"),
            "routeHash": runtime.get("routeHash"),
            "state": runtime.get("state"),
            "reason": runtime.get("reason"),
            "route_file": Path(route_file).name if route_file else "",
        },
        "battery": ros.get("battery"),
        "diagnostics": {
            "processes": processes,
            "network": network_summary(),
            "runtime": runtime or None,
        },
        "telemetry": {
            "battery": ros.get("battery"),
            "sport": ros.get("sport"),
            "rosOk": ros.get("ok"),
            "rosErrors": ros.get("errors", []),
        },
        "assets": asset_manifest(rid, limit=3),
    }
    command_response_path = Path(os.environ.get("GO2_COMMAND_RESPONSE_FILE", "/tmp/go2_command_response.json"))
    if command_response_path.is_file():
        try:
            payload["commandResponse"] = json.loads(command_response_path.read_text())
        except Exception as exc:  # noqa: BLE001
            payload["commandResponseError"] = repr(exc)
    return payload


def command_poll_payload(telemetry_payload, sequence, telemetry_age_sec):
    """Build a fresh command request without re-running heavy telemetry I/O."""
    payload = copy.deepcopy(telemetry_payload)
    payload["time"] = now_local_text()
    payload["timestamp"] = int(time.time())
    payload["sentAt"] = now_text()
    payload["commandPoll"] = {
        "schema": "go2.command_poll.v1",
        "sequence": int(sequence),
        "telemetryAgeMs": int(max(0.0, telemetry_age_sec) * 1000),
        "sentAt": payload["sentAt"],
    }
    return payload


def _command_telemetry_worker(args, refresh_interval, output_queue, stop_event):
    """Collect ROS telemetry in another process so rclpy contexts never race."""
    while not stop_event.wait(refresh_interval):
        try:
            payload = heartbeat_payload(args)
            try:
                output_queue.put_nowait((time.monotonic(), payload))
            except queue.Full:
                try:
                    output_queue.get_nowait()
                except queue.Empty:
                    pass
                output_queue.put_nowait((time.monotonic(), payload))
        except Exception as exc:  # noqa: BLE001
            print(
                "COMMAND_TELEMETRY_REFRESH_ERROR",
                repr(exc),
                file=sys.stderr,
                flush=True,
            )


class CommandTelemetryCache(object):
    """Refresh expensive heartbeat data outside the command/ROS process."""

    def __init__(self, args, refresh_interval):
        self.args = args
        self.refresh_interval = max(0.25, float(refresh_interval))
        # A fresh interpreter avoids inheriting any DDS/rclpy state left by
        # the initial synchronous snapshot on Linux's default fork context.
        self._context = multiprocessing.get_context("spawn")
        self._stop = self._context.Event()
        self._updates = self._context.Queue(maxsize=1)
        self._process = None
        self._payload = None
        self._collected_monotonic = 0.0

    def refresh(self):
        payload = heartbeat_payload(self.args)
        collected = time.monotonic()
        self._payload = payload
        self._collected_monotonic = collected
        return payload

    def start(self):
        # The service starts during boot, so one synchronous snapshot is fine.
        # Subsequent refreshes must not delay a command that has just arrived.
        self.refresh()
        worker_args = argparse.Namespace(
            robot_id=self.args.robot_id,
            ros_timeout=self.args.ros_timeout,
        )
        self._process = self._context.Process(
            target=_command_telemetry_worker,
            args=(
                worker_args,
                self.refresh_interval,
                self._updates,
                self._stop,
            ),
            name="go2-command-telemetry",
            daemon=True,
        )
        self._process.start()

    def _accept_latest_update(self):
        while True:
            try:
                collected, payload = self._updates.get_nowait()
            except queue.Empty:
                return
            self._payload = payload
            self._collected_monotonic = float(collected)

    def payload_for_poll(self, sequence):
        self._accept_latest_update()
        if self._payload is None:
            raise RuntimeError("command telemetry cache is not initialized")
        payload = self._payload
        age_sec = max(0.0, time.monotonic() - self._collected_monotonic)
        return command_poll_payload(payload, sequence, age_sec)

    def close(self):
        self._stop.set()
        if self._process is not None:
            self._process.join(timeout=2.0)
        self._updates.close()


def command_poll_delay(interval, consecutive_failures, max_backoff):
    """Return the healthy cadence or bounded exponential network backoff."""
    base = max(0.1, float(interval))
    maximum = max(base, float(max_backoff))
    if consecutive_failures <= 0:
        return base
    exponent = min(int(consecutive_failures), 8)
    return min(maximum, base * (2 ** exponent))


def upload_asset(path, kind, robot_id, dry_run=False, endpoint=None, timeout=180, patrol_id=""):
    if path is None:
        print("SKIP_%s missing path" % kind.upper())
        return 0
    if not path.is_file() or path.stat().st_size <= 0:
        print("SKIP_%s unavailable_or_empty %s" % (kind.upper(), path))
        return 1
    if kind in ("video", "image"):
        reason = invalid_media_time_reason(path)
        if reason:
            print("SKIP_%s invalid_media_time %s reason=%s" % (kind.upper(), path, reason), file=sys.stderr)
            return 0
    info = describe_file(path, kind)
    recorded_at = info["mtimeText"]
    pose = current_pose() if kind in ("video", "image") else None
    meta = {
        "kind": kind,
        "source": "go2_saas_agent",
        "path": str(path),
        "mtime": info["mtime"],
        "points": info.get("points"),
        "recordedAt": recorded_at,
    }
    if pose:
        meta["pose"] = pose
        meta["position"] = pose
    fields = {
        "robotId": robot_id,
        "fileName": path.name,
        "fileSize": str(info["size"]),
        "kind": kind,
        "assetType": kind,
        "time": recorded_at,
        "meta": json.dumps(meta, ensure_ascii=False, sort_keys=True),
    }
    if pose:
        fields.update({
            "x": str(pose.get("x")),
            "y": str(pose.get("y")),
            "z": str(pose.get("z")),
            "yaw": str(pose.get("yaw")),
            "position": json.dumps(pose, ensure_ascii=False, sort_keys=True),
            "pose": json.dumps(pose, ensure_ascii=False, sort_keys=True),
        })
    if patrol_id:
        fields["patrolId"] = patrol_id
    print("UPLOAD_ASSET kind=%s file=%s size=%s" % (kind, path, info["size"]))
    target_endpoint = endpoint or endpoint_for(kind)
    rc = post_multipart(path, fields, target_endpoint, dry_run=dry_run, timeout=timeout)
    if rc != 0 and not dry_run:
        dedupe = "file:%s:%s:%s:%s" % (target_endpoint, path, info["size"], info.get("mtime"))
        return enqueue_outbox_job(
            "file",
            target_endpoint,
            file_path=path,
            fields=fields,
            timeout=timeout,
            dedupe_key=dedupe,
            reason="upload failed rc=%s" % rc,
        )
    return rc


def explicit_command_id(command):
    for key in ("commandId", "id", "cmdId", "command_id"):
        value = command.get(key)
        if value is not None and str(value).strip():
            return str(value).strip()
    return None


def command_fingerprint(command):
    canonical = json.dumps(
        command,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


def command_id(command, index=0):
    del index
    explicit = explicit_command_id(command)
    if explicit is not None:
        return explicit
    # A wall-clock/index fallback changes on every poll and can execute the
    # same malformed motion command repeatedly.  The content digest is stable
    # enough to report and deduplicate the fail-closed rejection.
    return "missing-" + command_fingerprint(command)


def command_action(command):
    for key in ("action", "type", "name", "command", "cmd"):
        value = command.get(key)
        if value:
            raw = str(value).strip()
            # SaaS history contains snake_case, kebab-case, camelCase and a
            # few separator-free action names.  Normalize once at the cloud
            # boundary; every internal branch then sees one canonical action.
            normalized = re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "_", raw)
            normalized = re.sub(r"[\s-]+", "_", normalized).strip("_").lower()
            normalized = re.sub(r"_+", "_", normalized)
            separator_free_aliases = {
                "startpatrol": "start_patrol",
                "patrolstart": "patrol_start",
                "followroute": "follow_route",
                "startroute": "start_route",
                "autopatrol": "auto_patrol",
                "autoinspection": "auto_inspection",
                "stoppatrol": "stop_patrol",
                "patrolstop": "patrol_stop",
                "stoproute": "stop_route",
                "startbase": "start_base",
                "stopbase": "stop_base",
            }
            return separator_free_aliases.get(normalized, normalized)
    return ""


def command_params(command):
    params = command.get("params") or command.get("payload") or command.get("data") or {}
    return params if isinstance(params, dict) else {"value": params}


def command_issued_at_epoch(command):
    """Best-effort SaaS wall-clock correlation without inventing local time."""
    if not isinstance(command, dict):
        return None
    for key in (
        "createdAtEpoch",
        "issuedAtEpoch",
        "sentAtEpoch",
        "timestamp",
    ):
        value = command.get(key)
        try:
            parsed = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(parsed) and parsed > 0.0:
            # Accept milliseconds from common Java/JavaScript APIs.
            return parsed / 1000.0 if parsed > 100000000000.0 else parsed
    for key in ("createdAt", "issuedAt", "sentAt"):
        value = command.get(key)
        if not isinstance(value, str) or not value.strip():
            continue
        text = value.strip()
        if text.endswith("Z"):
            text = text[:-1] + "+00:00"
        try:
            parsed = datetime.datetime.fromisoformat(text)
        except ValueError:
            continue
        if parsed.tzinfo is None:
            continue
        return parsed.timestamp()
    return None


def param_first(params, keys):
    for key in keys:
        value = params.get(key)
        if value not in (None, ""):
            return str(value).strip()
    return ""


def is_url(value):
    return value.startswith("http://") or value.startswith("https://")


def route_url_from_params(params):
    value = param_first(params, ["routeUrl", "route_url", "downloadUrl", "download_url", "fileUrl", "file_url", "url"])
    route_value = param_first(params, ["route", "routeFile", "route_file", "fileName", "file_name", "filename", "csv"])
    if is_url(route_value):
        return route_value
    return value


def route_name_from_params(params):
    value = param_first(params, ["fileName", "file_name", "filename", "routeFile", "route_file", "route", "routeName", "route_name", "name", "csv"])
    if not value:
        value = route_url_from_params(params)
    if is_url(value):
        value = Path(urllib.parse.urlparse(value).path).name
    else:
        value = Path(value).name
    if value and not value.endswith(".csv"):
        value += ".csv"
    if not value or not ROUTE_NAME_RE.match(value):
        raise ValueError("invalid route file name: %s" % value)
    return value


def build_download_url(value):
    if is_url(value):
        parsed = urllib.parse.urlparse(value)
        if parsed.hostname == "gogoguard.cn":
            backend = urllib.parse.urlparse(backend_base())
            if backend.scheme and backend.netloc:
                return urllib.parse.urlunparse((
                    backend.scheme,
                    backend.netloc,
                    parsed.path,
                    parsed.params,
                    parsed.query,
                    parsed.fragment,
                ))
        return value
    return build_url(value)


def download_route_csv(route_url, route_path, timeout=45, attempts=3):
    url = build_download_url(route_url)
    headers = {"Accept": "text/csv,*/*"}
    headers.update(auth_headers())
    headers.update(device_token_headers())
    request = urllib.request.Request(url, headers=headers, method="GET")
    last_error = None
    for attempt in range(1, attempts + 1):
        try:
            response = urllib.request.urlopen(request, timeout=timeout, context=tls_context(url))
            data = response.read()
            if response.getcode() < 200 or response.getcode() >= 300:
                raise RuntimeError("route download status=%s" % response.getcode())
            if not data.strip():
                raise RuntimeError("route download returned empty file")
            if data.lstrip().startswith(b"<"):
                raise RuntimeError("route download returned non-csv content")
            route_path.parent.mkdir(parents=True, exist_ok=True)
            tmp_path = route_path.with_suffix(route_path.suffix + ".tmp")
            tmp_path.write_bytes(data)
            tmp_path.replace(route_path)
            return {"downloaded": True, "bytes": len(data), "url": url, "downloadAttempts": attempt}
        except Exception as exc:  # noqa: BLE001
            last_error = exc
            print("ROUTE_DOWNLOAD_RETRY", attempt, repr(exc), file=sys.stderr)
            if attempt < attempts:
                time.sleep(min(8, 2 * attempt))
    raise RuntimeError("route download failed after %s attempts: %s" % (attempts, last_error))


def validate_route_csv(route_path):
    if not route_path.is_file() or route_path.stat().st_size <= 0:
        raise RuntimeError("route csv missing or empty: %s" % route_path)
    with route_path.open("r", newline="") as handle:
        reader = csv.DictReader(handle)
        fieldnames = reader.fieldnames or []
        required_columns = ("x", "y", "yaw", "v")
        missing = [name for name in required_columns if name not in fieldnames]
        if missing:
            raise RuntimeError(
                "route csv missing required columns %s: %s"
                % (", ".join(missing), route_path)
            )
        point_count = 0
        for line_number, row in enumerate(reader, start=2):
            if not row or not any(value not in (None, "") for value in row.values()):
                continue
            try:
                values = [float(row[name]) for name in required_columns]
            except (TypeError, ValueError) as exc:
                raise RuntimeError(
                    "route csv invalid numeric value at line %s: %s" % (line_number, exc)
                )
            if not all(math.isfinite(value) for value in values):
                raise RuntimeError(
                    "route csv non-finite value at line %s" % line_number
                )
            point_count += 1
    if point_count < 2:
        raise RuntimeError(
            "route csv too short: %s valid_points=%s" % (route_path, point_count)
        )
    return point_count + 1


def sha256_file(path):
    digest = hashlib.sha256()
    try:
        with Path(path).open("rb") as handle:
            while True:
                chunk = handle.read(1024 * 1024)
                if not chunk:
                    break
                digest.update(chunk)
    except OSError:
        return ""
    return digest.hexdigest()


def route_recording_evidence(route_path):
    """Resolve a recorder sidecar only when it still matches the exact CSV."""
    route_path = Path(route_path)
    sidecar_path = Path(str(route_path) + ".recording.json")
    actual_sha256 = sha256_file(route_path)
    evidence = {
        "available": False,
        "routeSha256": actual_sha256,
        "sidecarPath": str(sidecar_path),
    }
    if not actual_sha256:
        evidence["reason"] = (
            "route file is unavailable while constructing command"
        )
        return evidence

    sidecar = None
    expected_sha256 = ""
    exact_sidecar_exists = sidecar_path.is_file()
    if exact_sidecar_exists:
        try:
            sidecar = json.loads(sidecar_path.read_text())
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(
                "route recording sidecar is unreadable: %s: %s"
                % (sidecar_path, exc)
            )
        expected_sha256 = str(sidecar.get("route_sha256", ""))

    used_content_alias = False
    if sidecar is None or expected_sha256 != actual_sha256:
        # The SaaS platform may download the exact recorded CSV under a
        # stable plan filename (for example xbf2.csv).  Reuse recording
        # evidence only when the candidate source CSV is still present and
        # byte-identical; never trust a filename or a sidecar hash alone.
        alias_sidecar = None
        alias_metadata = None
        for candidate_sidecar in sorted(
            route_path.parent.glob("*.csv.recording.json")
        ):
            if candidate_sidecar == sidecar_path:
                continue
            candidate_route = Path(
                str(candidate_sidecar)[: -len(".recording.json")]
            )
            if (
                not candidate_route.is_file()
                or sha256_file(candidate_route) != actual_sha256
            ):
                continue
            try:
                candidate = json.loads(candidate_sidecar.read_text())
            except Exception:  # noqa: BLE001
                continue
            if (
                candidate.get("schema") == "go2.route_recording_link.v1"
                and str(candidate.get("route_sha256", ""))
                == actual_sha256
            ):
                alias_sidecar = candidate_sidecar
                alias_metadata = candidate
                break
        if alias_sidecar is not None:
            sidecar_path = alias_sidecar
            sidecar = alias_metadata
            expected_sha256 = actual_sha256
            used_content_alias = True
        elif exact_sidecar_exists:
            raise RuntimeError(
                "ROUTE_RECORDING_LINK_MISMATCH route=%s "
                "expected=%s actual=%s"
                % (
                    route_path,
                    expected_sha256 or "missing",
                    actual_sha256,
                )
            )
        else:
            evidence["reason"] = "recording sidecar not found"
            return evidence

    recording_status = str(sidecar.get("status", ""))
    if recording_status != "complete":
        raise RuntimeError(
            "ROUTE_RECORDING_EVIDENCE_INCOMPLETE route=%s status=%s "
            "errors=%s"
            % (
                route_path,
                recording_status or "missing",
                json.dumps(
                    sidecar.get("errors", []),
                    ensure_ascii=False,
                ),
            )
        )
    if sidecar.get(
        "same_fastlio_session_at_start_and_stop"
    ) is False:
        raise RuntimeError(
            "ROUTE_RECORDING_SESSION_CHANGED route=%s" % route_path
        )
    evidence.update(
        {
            "available": True,
            "reason": (
                "route hash matches recording blackbox by content alias"
                if used_content_alias
                else "route hash matches recording blackbox"
            ),
            "sidecarPath": str(sidecar_path),
            "contentAlias": used_content_alias,
            "recordingRunDir": sidecar.get("recording_run_dir", ""),
            "recordingStatus": recording_status,
            "sameFastlioSessionDuringRecording": sidecar.get(
                "same_fastlio_session_at_start_and_stop"
            ),
            "sidecar": sidecar,
        }
    )
    return evidence


def horizontal_route_evidence(route_path):
    """Resolve a hash-locked gravity-level route beside the source CSV."""
    route_path = Path(route_path)
    horizontal_route_path = Path(str(route_path) + ".horizontal.csv")
    metadata_path = Path(str(route_path) + ".horizontal.json")
    source_sha256 = sha256_file(route_path)
    metadata = None
    exact_files_exist = (
        horizontal_route_path.is_file() and metadata_path.is_file()
    )
    if exact_files_exist:
        try:
            metadata = json.loads(metadata_path.read_text())
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(
                "horizontal route metadata is unreadable: %s: %s"
                % (metadata_path, exc)
            )
        if metadata.get("schema") != "go2.horizontal_route.v1":
            raise RuntimeError(
                "HORIZONTAL_ROUTE_SCHEMA_INVALID metadata=%s"
                % metadata_path
            )

    used_content_alias = False
    if (
        metadata is None
        or str(metadata.get("source_route_sha256", ""))
        != source_sha256
    ):
        # The SaaS platform may download the exact same route under a stable
        # plan filename while old companion files remain beside it.  Reuse a
        # calibration only by matching its source CSV hash, never by filename
        # or route title.
        alias_metadata_path = None
        alias_route_path = None
        alias_metadata = None
        for candidate_metadata in sorted(
            route_path.parent.glob("*.csv.horizontal.json")
        ):
            if candidate_metadata == metadata_path:
                continue
            candidate_route = candidate_metadata.with_suffix(".csv")
            if not candidate_route.is_file():
                continue
            try:
                candidate = json.loads(candidate_metadata.read_text())
            except Exception:  # noqa: BLE001
                continue
            if (
                candidate.get("schema") == "go2.horizontal_route.v1"
                and str(candidate.get("source_route_sha256", ""))
                == source_sha256
            ):
                alias_metadata_path = candidate_metadata
                alias_route_path = candidate_route
                alias_metadata = candidate
                break
        if alias_metadata_path is not None:
            metadata_path = alias_metadata_path
            horizontal_route_path = alias_route_path
            metadata = alias_metadata
            used_content_alias = True
    evidence = {
        "available": False,
        "sourceRouteSha256": source_sha256,
        "horizontalRoutePath": str(horizontal_route_path),
        "metadataPath": str(metadata_path),
    }
    if not horizontal_route_path.is_file() or not metadata_path.is_file():
        evidence["reason"] = "horizontal route or metadata not found"
        return evidence
    if metadata is None:
        try:
            metadata = json.loads(metadata_path.read_text())
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(
                "horizontal route metadata is unreadable: %s: %s"
                % (metadata_path, exc)
            )
    if metadata.get("schema") != "go2.horizontal_route.v1":
        raise RuntimeError(
            "HORIZONTAL_ROUTE_SCHEMA_INVALID metadata=%s"
            % metadata_path
        )
    expected_source_sha256 = str(
        metadata.get("source_route_sha256", "")
    )
    if (
        not source_sha256
        or expected_source_sha256 != source_sha256
    ):
        raise RuntimeError(
            "HORIZONTAL_ROUTE_SOURCE_MISMATCH route=%s expected=%s actual=%s"
            % (
                route_path,
                expected_source_sha256 or "missing",
                source_sha256 or "missing",
            )
        )
    actual_horizontal_sha256 = sha256_file(horizontal_route_path)
    expected_horizontal_sha256 = str(
        metadata.get("horizontal_route_sha256", "")
    )
    if (
        not actual_horizontal_sha256
        or expected_horizontal_sha256 != actual_horizontal_sha256
    ):
        raise RuntimeError(
            "HORIZONTAL_ROUTE_CONTROL_MISMATCH route=%s expected=%s actual=%s"
            % (
                horizontal_route_path,
                expected_horizontal_sha256 or "missing",
                actual_horizontal_sha256 or "missing",
            )
        )
    line_count = validate_route_csv(horizontal_route_path)
    expected_points = int(metadata.get("route_points", 0))
    if expected_points <= 1 or line_count != expected_points + 1:
        raise RuntimeError(
            "HORIZONTAL_ROUTE_POINT_COUNT_MISMATCH expected=%d lines=%d"
            % (expected_points, line_count)
        )
    evidence.update(
        {
            "available": True,
            "reason": (
                "source and horizontal route hashes match calibrated metadata"
                + (
                    " by content alias"
                    if used_content_alias
                    else ""
                )
            ),
            "contentAlias": used_content_alias,
            "horizontalRouteSha256": actual_horizontal_sha256,
            "routePoints": expected_points,
            "metadata": metadata,
        }
    )
    return evidence


def prepare_route_csv(params, dry_run=False):
    route_name = route_name_from_params(params)
    route_path = ROUTES_DIR / route_name
    route_url = route_url_from_params(params)
    info = {"routeName": route_name, "routePath": str(route_path), "downloaded": False}
    if route_url:
        info["routeUrl"] = route_url
        if not dry_run:
            info.update(download_route_csv(route_url, route_path))
    elif not route_path.is_file():
        raise RuntimeError("route csv not found locally and no routeUrl provided: %s" % route_name)
    if not dry_run:
        info["lines"] = validate_route_csv(route_path)
        info["recordingEvidence"] = route_recording_evidence(
            route_path
        )
        info["horizontalRouteEvidence"] = horizontal_route_evidence(
            route_path
        )
    info["relocalization"] = route_relocalization_plan(route_path, params)
    info["localizationMode"] = info["relocalization"]["mode"]
    return route_path, info


def bounded_float(value, default, low, high):
    try:
        number = float(value)
    except Exception:  # noqa: BLE001
        number = default
    return max(low, min(high, number))


def next_patrol_run_dir(root=None, date_text=None):
    """Return the next date-scoped xunjian run directory."""
    root = Path(root) if root is not None else PATROL_RUNS_DIR
    date_text = str(date_text or time.strftime("%Y%m%d"))
    day_dir = root / date_text
    name_re = re.compile(
        r"^xunjian-%s-(\d+)$" % re.escape(date_text)
    )
    highest = 0
    if day_dir.is_dir():
        for child in day_dir.iterdir():
            match = name_re.match(child.name)
            if match:
                highest = max(highest, int(match.group(1)))
    return day_dir / (
        "xunjian-%s-%02d" % (date_text, highest + 1)
    )


def ros_env_prefix():
    env = Path(WS) / "scripts/env_common.sh"
    return "cd %s; source %s >/dev/null 2>&1 || true; " % (shlex.quote(WS), shlex.quote(str(env)))


def detached_command(inner, log_path, pgid_path=None):
    command = "setsid nohup bash -c %s </dev/null >%s 2>&1 &" % (
        shlex.quote(ros_env_prefix() + inner),
        shlex.quote(log_path),
    )
    if pgid_path is not None:
        command += " printf '%%s\\n' \"$!\" >%s;" % shlex.quote(
            str(pgid_path)
        )
    return command


def non_shell_process_probe(pattern):
    """Return a shell predicate that cannot match its own bash wrapper."""
    return (
        "ps -eo comm=,args= | "
        "awk '$1 != \"bash\" && $1 != \"sh\" {print}' | "
        "grep -Eq -- %s"
    ) % shlex.quote(pattern)


def non_shell_process_ids(pattern):
    """Return a pipeline that prints matching non-shell process IDs."""
    return (
        "ps -eo pid=,comm=,args= | "
        "awk '$2 != \"bash\" && $2 != \"sh\" {print}' | "
        "grep -E -- %s | awk '{print $1}'"
    ) % shlex.quote(pattern)


def detached_group_probe(pgid_path):
    """Return a shell predicate that checks the saved detached process group."""
    return (
        "pgid=$(cat %s 2>/dev/null || true); "
        "[ -n \"$pgid\" ] && [ \"$pgid\" -gt 1 ] 2>/dev/null && "
        "ps -eo pgid= | awk -v target=\"$pgid\" "
        "'$1 == target {found=1} END {exit !found}'"
    ) % shlex.quote(str(pgid_path))


def wait_for_detached_ready(
    process_probe,
    pgid_path,
    extra_probe="true",
    attempts=50,
    poll_seconds=0.2,
    ready_var="detached_ready",
):
    """Return a bounded shell loop for a detached process to become usable."""
    if not re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", ready_var):
        raise ValueError("invalid shell variable name: %s" % ready_var)
    attempts = max(1, int(attempts))
    poll_seconds = max(0.01, float(poll_seconds))
    return (
        "%s=0; for startup_attempt in $(seq 1 %d); do "
        "if { %s; } && { %s; }; then "
        "%s=1; break; fi; "
        "if ! { %s; }; then break; fi; "
        "sleep %.3f; done;"
    ) % (
        ready_var,
        attempts,
        process_probe,
        extra_probe,
        ready_var,
        detached_group_probe(pgid_path),
        poll_seconds,
    )


def terminate_detached_group_command(
    pgid_path,
    graceful_signal="TERM",
    graceful_wait_attempts=10,
):
    """Return targeted cleanup for a detached launcher and all its children."""
    graceful_signal = str(graceful_signal).upper()
    if graceful_signal not in ("INT", "TERM"):
        raise ValueError("unsupported graceful signal: %s" % graceful_signal)
    graceful_wait_attempts = max(1, int(graceful_wait_attempts))
    pgid_arg = shlex.quote(str(pgid_path))
    group_alive = (
        "ps -eo pgid= | awk -v target=\"$pgid\" "
        "'$1 == target {found=1} END {exit !found}'"
    )
    return (
        "pgid=$(cat %s 2>/dev/null || true); "
        "if [ -n \"$pgid\" ] && [ \"$pgid\" -gt 1 ] 2>/dev/null "
        "&& %s; then "
        "kill -%s -- \"-$pgid\" 2>/dev/null || true; "
        "for cleanup_attempt in $(seq 1 %d); do "
        "if ! %s; then break; fi; sleep 0.2; done; "
        "if %s; then kill -TERM -- \"-$pgid\" 2>/dev/null || true; "
        "sleep 0.5; fi; "
        "if %s; then kill -KILL -- \"-$pgid\" 2>/dev/null || true; fi; "
        "fi; rm -f %s;"
    ) % (
        pgid_arg,
        group_alive,
        graceful_signal,
        graceful_wait_attempts,
        group_alive,
        group_alive,
        group_alive,
        pgid_arg,
    )


def start_patrol_command(route_path, params, route_info=None):
    speed = bounded_float(
        params.get("speed", params.get("vBase", params.get("v_base", os.environ.get("GO2_PATROL_EXEC_SPEED", "0.50")))),
        0.50,
        0.05,
        0.8,
    )
    # Go2_2's production start_patrol bounded v_base/max_vx to 0.50 m/s.
    speed = min(speed, 0.50)
    start_max_distance = bounded_float(
        params.get("startMaxDistance", params.get("start_max_distance", 0.35)),
        0.35,
        0.2,
        0.5,
    )
    start_max_yaw_error = bounded_float(
        params.get("startMaxYawError", params.get("start_max_yaw_error", 0.35)),
        0.35,
        0.2,
        0.6,
    )
    max_yaw_rate = bounded_float(
        params.get("maxYawRate", params.get("max_yaw_rate", 0.60)),
        0.60,
        0.15,
        0.8,
    )
    loop_mode = str(params.get("loop_mode", params.get("loopMode", "once")))
    if loop_mode not in ("once", "pingpong"):
        loop_mode = "once"
    use_body_yaw_alignment = bool_param(
        params,
        ("useBodyYawAlignment", "use_body_yaw_alignment"),
        env_bool("GO2_PATROL_BODY_YAW_ALIGNMENT", True),
    )
    body_yaw_topic_value = params.get(
        "bodyYawTopic",
        params.get(
            "body_yaw_topic",
            os.environ.get("GO2_BODY_YAW_TOPIC", "/lf/sportmodestate"),
        ),
    )
    body_yaw_topic = str(
        body_yaw_topic_value
        if body_yaw_topic_value not in (None, "")
        else "/lf/sportmodestate"
    ).strip()
    if (
        not re.match(r"^/[A-Za-z0-9_/]+$", body_yaw_topic)
        or "//" in body_yaw_topic
    ):
        raise RuntimeError(
            "invalid body yaw topic: %s" % body_yaw_topic
        )
    body_yaw_alignment_samples = int(
        round(
            bounded_float(
                params.get(
                    "bodyYawAlignmentSamples",
                    params.get("body_yaw_alignment_samples", 10),
                ),
                10,
                5,
                50,
            )
        )
    )
    body_yaw_alignment_max_spread_deg = bounded_float(
        params.get(
            "bodyYawAlignmentMaxSpreadDeg",
            params.get("body_yaw_alignment_max_spread_deg", 2.0),
        ),
        2.0,
        0.25,
        5.0,
    )
    body_yaw_max_age = bounded_float(
        params.get(
            "bodyYawMaxAge",
            params.get("body_yaw_max_age", 0.25),
        ),
        0.25,
        0.10,
        0.75,
    )

    relocalization = route_relocalization_plan(route_path, params)
    recording_evidence = (
        route_info.get("recordingEvidence")
        if route_info is not None
        else None
    )
    if not isinstance(recording_evidence, dict):
        recording_evidence = route_recording_evidence(route_path)
    horizontal_evidence = (
        route_info.get("horizontalRouteEvidence")
        if route_info is not None
        else None
    )
    if not isinstance(horizontal_evidence, dict):
        horizontal_evidence = horizontal_route_evidence(route_path)
    use_horizontal_frame = bool_param(
        params,
        ("useHorizontalFrame", "use_horizontal_frame"),
        env_bool(
            "GO2_PATROL_HORIZONTAL_FRAME",
            bool(horizontal_evidence.get("available")),
        ),
    )
    if use_horizontal_frame and not horizontal_evidence.get("available"):
        raise RuntimeError(
            "HORIZONTAL_ROUTE_CALIBRATION_REQUIRED route=%s reason=%s"
            % (
                route_path,
                horizontal_evidence.get("reason", "unavailable"),
            )
        )
    if use_horizontal_frame:
        # A scalar body-yaw replacement would recreate the frame mismatch that
        # this mode removes.  Body IMU remains a startup gravity cross-check.
        use_body_yaw_alignment = False
    if route_info is not None:
        route_info["relocalization"] = relocalization
        route_info["localizationMode"] = relocalization["mode"]
        route_info["recordingEvidence"] = recording_evidence
        route_info["horizontalRouteEvidence"] = horizontal_evidence
        route_info["horizontalFrameEnabled"] = use_horizontal_frame

    patrol_run_dir = next_patrol_run_dir()
    effective_route_path = patrol_run_dir / "route_runtime.csv"
    relocalization["runtimeRoutePath"] = str(effective_route_path)
    if route_info is not None:
        route_info["patrolRunDir"] = str(patrol_run_dir)

    route_arg = shlex.quote(str(effective_route_path))
    source_route_arg = shlex.quote(str(route_path))
    # Go2_2 does not consume a route-transform JSON.  In PCD localization
    # mode, give it the already transformed runtime CSV instead.
    horizontal_route_copy_path = (
        patrol_run_dir / "route_horizontal.csv"
    )
    horizontal_metadata_copy_path = (
        patrol_run_dir / "route_horizontal.json"
    )
    follower_route_path = (
        horizontal_route_copy_path
        if use_horizontal_frame
        else effective_route_path
    )
    follower_route_arg = shlex.quote(str(follower_route_path))
    horizontal_metadata_arg = shlex.quote(
        str(horizontal_metadata_copy_path)
        if use_horizontal_frame
        else ""
    )
    if route_info is not None:
        route_info["alignmentRoutePath"] = str(effective_route_path)
        route_info["followerRoutePath"] = str(follower_route_path)
        route_info["routeTransformEnabled"] = False
        route_info["routePretransformed"] = bool(relocalization.get("enabled"))
    speed_arg = shlex.quote("%.3f" % speed)
    start_max_distance_arg = shlex.quote("%.3f" % start_max_distance)
    start_max_yaw_error_arg = shlex.quote("%.3f" % start_max_yaw_error)
    max_yaw_rate_arg = shlex.quote("%.3f" % max_yaw_rate)
    use_body_yaw_alignment_arg = (
        "true" if use_body_yaw_alignment else "false"
    )
    body_yaw_topic_arg = shlex.quote(body_yaw_topic)
    body_yaw_alignment_samples_arg = shlex.quote(
        str(body_yaw_alignment_samples)
    )
    body_yaw_alignment_max_spread_deg_arg = shlex.quote(
        "%.3f" % body_yaw_alignment_max_spread_deg
    )
    body_yaw_max_age_arg = shlex.quote("%.3f" % body_yaw_max_age)
    loop_arg = shlex.quote(loop_mode)
    sdk_if = str(params.get("sdkInterface", params.get("sdk_interface", params.get("sdkIface", params.get("sdk_if", os.environ.get("GO2_SDK_IF", "eth0")))))).strip() or "eth0"
    if not re.match(r"^[A-Za-z0-9_.:-]+$", sdk_if):
        raise RuntimeError("invalid SDK interface: %s" % sdk_if)
    sdk_if_arg = shlex.quote(sdk_if)
    ensure_base_script = shlex.quote(str(Path(WS) / "scripts/ensure_base_ready.sh"))
    alignment_script = shlex.quote(str(Path(WS) / "scripts/check_route_start_alignment.py"))
    manual_anchor_script = shlex.quote(
        str(Path(WS) / "scripts/manual_route_anchor.py")
    )
    session_guard_script = shlex.quote(
        str(Path(WS) / "scripts/localization_session_guard.py")
    )
    agent_script = shlex.quote(str(Path(WS) / "scripts/go2_saas_agent.py"))
    health_watchdog_script = shlex.quote(str(Path(WS) / "scripts/go2_base_health_watchdog.py"))
    health_watchdog_log = shlex.quote(str(Path(WS) / "patrol_logs/service/go2-base-health-watchdog.log"))
    performance_monitor_script = shlex.quote(
        str(Path(WS) / "scripts/patrol_performance_monitor.py")
    )
    experiment_telemetry_script = shlex.quote(
        str(Path(WS) / "scripts/go2_experiment_telemetry.py")
    )
    experiment_snapshot_script = shlex.quote(
        str(Path(WS) / "scripts/go2_experiment_snapshot.py")
    )
    follower_trace_script_path = (
        Path(WS) / "scripts/waypoint_follower_go2_2_trace.py"
    )
    follower_trace_script = shlex.quote(
        str(follower_trace_script_path)
    )
    controller_source_path = (
        Path(WS)
        / "src/go2_fastlio_patrol/go2_fastlio_patrol/"
        "waypoint_follower_go2_2.py"
    )
    patrol_day_dir_arg = shlex.quote(str(patrol_run_dir.parent))
    patrol_run_dir_arg = shlex.quote(str(patrol_run_dir))
    motion_enable_file = str(patrol_run_dir / ".motion_enabled")
    motion_enable_file_arg = shlex.quote(motion_enable_file)
    patrol_active_file = str(patrol_run_dir / ".patrol_active")
    patrol_active_file_arg = shlex.quote(patrol_active_file)
    anchor_metadata = str(patrol_run_dir / "manual_anchor.json")
    anchor_metadata_arg = shlex.quote(anchor_metadata)
    patrol_manifest_arg = shlex.quote(str(patrol_run_dir / "manifest.txt"))
    route_copy_arg = shlex.quote(str(patrol_run_dir / "route_original.csv"))
    sdk_receiver_log = str(patrol_run_dir / "go2_sdk2_udp_receiver.log")
    cmd_vel_sender_log = str(patrol_run_dir / "cmd_vel_udp_sender.log")
    safe_log = str(patrol_run_dir / "unitree_safe_cmd_node.log")
    follower_log = str(patrol_run_dir / "waypoint_follower.log")
    follower_trace = str(
        patrol_run_dir / "follower_control_trace.jsonl"
    )
    performance_log = str(patrol_run_dir / "performance_monitor.log")
    experiment_telemetry_log = str(
        patrol_run_dir / "experiment_telemetry.log"
    )
    experiment_telemetry_jsonl = str(
        patrol_run_dir / "experiment_telemetry.jsonl"
    )
    session_guard_log = str(patrol_run_dir / "localization_session_guard.log")
    rosbag_log = str(patrol_run_dir / "rosbag_record.log")
    rosbag_dir = str(patrol_run_dir / "rosbag")
    performance_pgid_file = str(patrol_run_dir / "performance_monitor.pgid")
    experiment_telemetry_pgid_file = str(
        patrol_run_dir / "experiment_telemetry.pgid"
    )
    session_guard_pgid_file = str(patrol_run_dir / "localization_session_guard.pgid")
    rosbag_pgid_file = str(patrol_run_dir / "rosbag.pgid")
    rosbag_topics_text = " ".join(PATROL_ROSBAG_TOPICS)
    rosbag_cmd = "nice -n 10 ros2 bag record -o %s %s" % (
        shlex.quote(rosbag_dir),
        " ".join(shlex.quote(topic) for topic in PATROL_ROSBAG_TOPICS),
    )
    rosbag_process_pattern = (
        r"[r]os2 bag record.*" + re.escape(patrol_run_dir.name)
    )
    current_patrol_run_arg = shlex.quote(
        str(CURRENT_PATROL_RUN_FILE)
    )
    route_sha256 = (
        recording_evidence.get("routeSha256")
        or sha256_file(route_path)
        or "unavailable_at_command_construction"
    )
    route_recording_state = (
        "linked_hash_verified"
        if recording_evidence.get("available")
        else "not_available"
    )
    controller_source_sha256 = (
        sha256_file(controller_source_path) or "unavailable"
    )
    follower_trace_sha256 = (
        sha256_file(follower_trace_script_path) or "unavailable"
    )
    controller_manifest_name = (
        (
            "deployed_go2_2_nearest_lookahead_unified_horizontal_frame"
            if use_horizontal_frame
            else "deployed_go2_2_nearest_lookahead_with_body_yaw_adapter"
        )
        if (use_horizontal_frame or use_body_yaw_alignment)
        else "deployed_go2_2_nearest_lookahead_unchanged"
    )
    heading_feedback_policy = (
        (
            "full_fast_lio_quaternion_in_frozen_gravity_level_frame"
            if use_horizontal_frame
            else "unitree_body_yaw_plus_startup_lio_yaw_offset"
        )
        if (use_horizontal_frame or use_body_yaw_alignment)
        else "raw_fast_lio_euler_yaw"
    )
    horizontal_route_sha256 = (
        horizontal_evidence.get("horizontalRouteSha256", "not_enabled")
        if use_horizontal_frame
        else "not_enabled"
    )
    horizontal_metadata_sha256 = (
        sha256_file(horizontal_evidence.get("metadataPath", ""))
        if use_horizontal_frame
        else "not_enabled"
    )
    manifest_text = (
        "started_at=%s\n"
        "run_name=%s\n"
        "route=%s\n"
        "route_copy=route_original.csv\n"
        "route_sha256=%s\n"
        "route_recording_evidence=%s\n"
        "follower_route=%s\n"
        "speed=%s\n"
        "loop=%s\n"
        "sdk_if=%s\n"
        "localization_mode=%s\n"
        "manual_anchor_metadata=manual_anchor.json\n"
        "runtime_route=route_runtime.csv\n"
        "localization_session_guard=required\n"
        "localization_restart_policy=abort_current_patrol\n"
        "controller=%s\n"
        "controller_executable=waypoint_follower_go2_2_trace.py\n"
        "controller_source_sha256=%s\n"
        "controller_trace_wrapper_sha256=%s\n"
        "controller_trace_wrapper_policy=subclass_calls_base_control_with_selected_heading_feedback_after_interlock_release\n"
        "controller_heading_feedback=%s\n"
        "horizontal_frame_enabled=%s\n"
        "horizontal_route_copy=%s\n"
        "horizontal_route_sha256=%s\n"
        "horizontal_metadata_copy=%s\n"
        "horizontal_metadata_sha256=%s\n"
        "horizontal_mapping=full_position_and_quaternion_one_frozen_rigid_rotation\n"
        "horizontal_startup_sources=fastlio_full_quaternion_plus_livox_gravity_plus_unitree_gravity\n"
        "horizontal_runtime_body_yaw_replacement=false\n"
        "body_yaw_alignment_enabled=%s\n"
        "body_yaw_topic=%s\n"
        "body_yaw_qos=keep_last_1_best_effort\n"
        "body_yaw_alignment_samples=%s\n"
        "body_yaw_alignment_max_spread_deg=%s\n"
        "body_yaw_max_age_s=%s\n"
        "body_yaw_stale_policy=zero_velocity_hold_until_fresh\n"
        "start_alignment=runtime_anchor_point0_0.35m_0.35rad\n"
        "command_vy=0.000\n"
        "go2_2_k_yaw=0.900\n"
        "go2_2_max_yaw_rate=0.450\n"
        "go2_2_lookahead_distance=0.600\n"
        "go2_2_reach_distance=0.400\n"
        "go2_2_goal_distance=0.250\n"
        "go2_2_search_window=6\n"
        "go2_2_turn_in_place_angle=1.000\n"
        "go2_2_slow_down_angle=0.500\n"
        "go2_2_stuck_time=3.000\n"
        "go2_2_relocalize_distance=1.500\n"
        "udp_sdk_vx_limit=0.500\n"
        "fast_lio_input_qos=lidar_2_best_effort_imu_400_reliable\n"
        "cloud_freshness_source=local_receive_time\n"
        "fast_lio_freshness_gate=local_output_heartbeat_min_5_samples_per_second\n"
        "startup_motion_interlock=trace_wrapper_zero_until_post_follower_gate\n"
        "follower_odom_gate=5_fresh_callbacks_before_motion\n"
        "startup_cpu_max_pct=85.0\n"
        "startup_stable_samples=3\n"
        "runtime_safe_node=deployed_source_unchanged\n"
        "runtime_fastlio=recover_positive_gap_without_permanent_latch\n"
        "base_watchdog_auto_restart=false\n"
        "timing_diagnostics=follower,safe,ros_sender,udp_sdk,fast_lio_input_output\n"
        "follower_control_trace=follower_control_trace.jsonl\n"
        "performance_monitor_interval=1.0\n"
        "observer_process_nice=10\n"
        "observer_warmup_gate=cpu_and_consecutive_fastlio_frames\n"
        "performance_log=performance_monitor.log\n"
        "experiment_telemetry=experiment_telemetry.jsonl\n"
        "experiment_telemetry_profile=patrol_20hz_no_pointcloud\n"
        "system_snapshot_start=system_start.json\n"
        "system_snapshot_end=system_end.json\n"
        "raw_pointcloud_observer=false\n"
        "raw_pointcloud_evidence=livox_and_fastlio_in_process_timing_logs\n"
        "rosbag_profile=control_light\n"
        "rosbag_topics=%s\n"
    ) % (
        now_text(),
        patrol_run_dir.name,
        str(route_path),
        route_sha256,
        route_recording_state,
        str(follower_route_path),
        speed,
        loop_mode,
        sdk_if,
        relocalization["mode"],
        controller_manifest_name,
        controller_source_sha256,
        follower_trace_sha256,
        heading_feedback_policy,
        str(use_horizontal_frame).lower(),
        (
            horizontal_route_copy_path.name
            if use_horizontal_frame
            else "not_enabled"
        ),
        horizontal_route_sha256,
        (
            horizontal_metadata_copy_path.name
            if use_horizontal_frame
            else "not_enabled"
        ),
        horizontal_metadata_sha256 or "unavailable",
        str(use_body_yaw_alignment).lower(),
        body_yaw_topic,
        body_yaw_alignment_samples,
        "%.3f" % body_yaw_alignment_max_spread_deg,
        "%.3f" % body_yaw_max_age,
        rosbag_topics_text,
    )
    manifest_text_arg = shlex.quote(manifest_text)
    route_recording_copy_cmd = ""
    if recording_evidence.get("available"):
        route_recording_copy_cmd = "cp -- %s %s;" % (
            shlex.quote(recording_evidence["sidecarPath"]),
            shlex.quote(
                str(patrol_run_dir / "route_recording.json")
            ),
        )
    horizontal_route_copy_cmd = ""
    if use_horizontal_frame:
        horizontal_route_copy_cmd = (
            "cp -- %s %s || exit 5; cp -- %s %s || exit 5;"
            % (
                shlex.quote(
                    horizontal_evidence["horizontalRoutePath"]
                ),
                shlex.quote(str(horizontal_route_copy_path)),
                shlex.quote(horizontal_evidence["metadataPath"]),
                shlex.quote(str(horizontal_metadata_copy_path)),
            )
        )
    base_log_offsets_file = str(
        patrol_run_dir / "base_log_offsets.txt"
    )
    base_log_sources = (
        str(Path(WS) / "patrol_logs/livox.log"),
        str(Path(WS) / "patrol_logs/fast_lio.log"),
        str(
            Path(WS)
            / "patrol_logs/service/go2-base-health-watchdog.log"
        ),
        "/tmp/console_base.log",
        "/tmp/go2_saas_base.log",
    )
    base_log_offset_cmd = (
        ": >%s; for src in %s; do "
        "size=$(stat -c %%s \"$src\" 2>/dev/null || echo 0); "
        "printf '%%s|%%s\\n' \"$src\" \"$size\" >>%s; done;"
    ) % (
        shlex.quote(base_log_offsets_file),
        " ".join(shlex.quote(path) for path in base_log_sources),
        shlex.quote(base_log_offsets_file),
    )
    video_run_dir_arg = shlex.quote(str(VIDEO_RUN_DIR))
    service_video_run_arg = shlex.quote(str(SERVICE_VIDEO_RUN_FILE))
    patrol_video_active_arg = shlex.quote(str(PATROL_VIDEO_ACTIVE_FILE))
    route_prepare_cmd = ""
    if relocalization.get("manualAnchor"):
        route_prepare_cmd = (
            "rm -f %s %s; "
            "python3 -u %s --route-file %s --output-route %s "
            "--metadata %s --timeout 12.0 --stable-seconds 1.0 "
            "--min-updates 8 --max-local-gap 0.35 "
            "--max-translation 0.08 --max-yaw 0.08; "
        ) % (
            route_arg,
            anchor_metadata_arg,
            manual_anchor_script,
            source_route_arg,
            route_arg,
            anchor_metadata_arg,
        )
    elif relocalization.get("pcdRelocalization"):
        collect_seconds = bounded_float(
            params.get("relocalizeCollectSeconds", params.get("relocalize_collect_seconds", os.environ.get("GO2_RELOCALIZE_COLLECT_SECONDS", 3.0))),
            3.0,
            1.0,
            10.0,
        )
        xy_search_radius = bounded_float(
            params.get("relocalizeSearchRadius", params.get("relocalize_search_radius", 0.75)),
            0.75,
            0.3,
            1.0,
        )
        xy_search_step = bounded_float(
            params.get("relocalizeSearchStep", params.get("relocalize_search_step", os.environ.get("GO2_RELOCALIZE_SEARCH_STEP", 0.5))),
            0.5,
            0.2,
            1.0,
        )
        yaw_step = bounded_float(
            params.get("relocalizeYawStepDeg", params.get("relocalize_yaw_step_deg", os.environ.get("GO2_RELOCALIZE_YAW_STEP_DEG", 10.0))),
            10.0,
            5.0,
            20.0,
        )
        fitness_threshold = bounded_float(
            params.get("relocalizeFitnessThreshold", params.get("relocalize_fitness_threshold", os.environ.get("GO2_RELOCALIZE_FITNESS_THRESHOLD", 0.23))),
            0.23,
            0.02,
            0.30,
        )
        start_anchor_enabled = bool_param(
            params,
            ("anchorRouteStart", "anchor_route_start"),
            True,
        )
        start_anchor_max_residual = bounded_float(
            params.get(
                "startAnchorMaxResidual",
                params.get("start_anchor_max_residual", 0.75),
            ),
            0.75,
            0.10,
            0.80,
        )
        start_anchor_max_yaw_deg = bounded_float(
            params.get(
                "startAnchorMaxYawDeg",
                params.get("start_anchor_max_yaw_deg", 20.0),
            ),
            20.0,
            5.0,
            30.0,
        )
        route_prepare_cmd = (
            "mkdir -p %s; rm -f %s %s.relocalize.json; "
            "ros2 run go2_map_manager route_relocalizer --ros-args "
            "-p route_file:=%s -p map_file:=%s -p out_route_file:=%s "
            "-p cloud_topic:=/cloud_registered_body -p cloud_in_body_frame:=true -p odom_topic:=/Odometry "
            "-p collect_seconds:=%s -p min_points:=800 -p min_cloud_frames:=8 "
            "-p max_capture_translation:=0.10 -p max_capture_yaw_deg:=5.0 "
            "-p xy_search_radius:=%s -p xy_search_step:=%s "
            "-p yaw_search_deg:=30.0 -p yaw_step_deg:=%s -p fitness_threshold:=%s "
            "-p ambiguity_fitness_ratio:=1.20 -p ambiguity_min_translation:=1.00 "
            "-p ambiguity_min_yaw_deg:=20.0 -p anchor_route_start:=%s "
            "-p max_start_anchor_residual:=%s -p max_start_anchor_yaw_deg:=%s "
            "&& "
            "python3 -u %s --capture-only --metadata %s "
            "--timeout 12.0 --stable-seconds 1.0 --min-updates 8 "
            "--max-local-gap 0.35 --max-translation 0.08 "
            "--max-yaw 0.08; "
        ) % (
            shlex.quote(str(effective_route_path.parent)),
            route_arg,
            route_arg,
            source_route_arg,
            shlex.quote(relocalization["mapPath"]),
            route_arg,
            shlex.quote("%.3f" % collect_seconds),
            shlex.quote("%.3f" % xy_search_radius),
            shlex.quote("%.3f" % xy_search_step),
            shlex.quote("%.3f" % yaw_step),
            shlex.quote("%.3f" % fitness_threshold),
            "true" if start_anchor_enabled else "false",
            shlex.quote("%.3f" % start_anchor_max_residual),
            shlex.quote("%.3f" % start_anchor_max_yaw_deg),
            manual_anchor_script,
            anchor_metadata_arg,
        )
    sdk_receiver_cmd = (
        "GO2_SDK_MAX_VY=0.020 "
        "%s/build/go2_cmd_vel_bridge/go2_sdk2_udp_receiver %s 5005 prepare-posture"
    ) % (shlex.quote(WS), sdk_if_arg)
    performance_monitor_cmd = (
        "nice -n 10 python3 -u %s --interval 1.0 "
        "--filesystem-path %s"
    ) % (performance_monitor_script, patrol_run_dir_arg)
    experiment_telemetry_cmd = (
        "nice -n 10 python3 -u %s --profile patrol --output %s"
    ) % (
        experiment_telemetry_script,
        shlex.quote(experiment_telemetry_jsonl),
    )
    experiment_snapshot_start_cmd = (
        "python3 -u %s --output %s --phase start "
        "--workspace %s --route-file %s --label %s"
    ) % (
        experiment_snapshot_script,
        shlex.quote(str(patrol_run_dir / "system_start.json")),
        shlex.quote(WS),
        route_copy_arg,
        shlex.quote(patrol_run_dir.name),
    )
    cmd_vel_sender_cmd = (
        "ros2 run go2_cmd_vel_bridge cmd_vel_udp_sender --ros-args "
        "-p target_ip:=127.0.0.1 -p target_port:=5005 "
        "-p max_vx:=%s -p max_vy:=0.000 -p max_vyaw:=%s"
    ) % (speed_arg, max_yaw_rate_arg)
    safe_cmd = (
        "ros2 run go2_fastlio_patrol unitree_safe_cmd_node --ros-args "
        "-p max_vx:=%s -p max_vy:=0.000 "
        "-p max_yaw_rate:=%s -p publish_rate:=20.0 "
        "-p cloud_timeout:=1.0 -p cmd_timeout:=0.5 "
        "-p pointcloud_topic:=/cloud_registered_body -p sport_request_topic:=/api/sport/request "
        "-p output_cmd_topic:=/cmd_vel "
        "-p stop_distance:=0.80 -p resume_distance:=1.00 -p min_stop_points:=15 "
        "-p roi_x_min:=0.35 -p roi_x_max:=1.50 -p roi_y_min:=-0.30 -p roi_y_max:=0.30 "
        "-p roi_z_min:=0.30 -p roi_z_max:=0.90"
    ) % (speed_arg, max_yaw_rate_arg)
    horizontal_frame_params = (
        (
            "-p use_horizontal_frame:=true "
            "-p horizontal_frame_metadata:=%s "
            "-p horizontal_imu_topic:=/livox/imu "
            "-p horizontal_frame_samples:=15 "
            "-p horizontal_frame_max_spread_deg:=1.500 "
            "-p horizontal_frame_max_source_disagreement_deg:=3.000 "
            "-p horizontal_frame_max_gyro:=0.080 "
            "-p horizontal_imu_max_age:=0.250"
        )
        % horizontal_metadata_arg
        if use_horizontal_frame
        else "-p use_horizontal_frame:=false"
    )
    follower_cmd = (
        "python3 -u %s --ros-args "
        "-p route_file:=%s -p v_base:=%s -p max_vx:=%s "
        "-p k_yaw:=0.900 -p max_yaw_rate:=0.450 "
        "-p lookahead_distance:=0.600 "
        "-p reach_distance:=0.400 -p goal_distance:=0.250 "
        "-p loop_mode:=%s -p search_window:=6 "
        "-p turn_in_place_angle:=1.000 "
        "-p slow_down_angle:=0.500 "
        "-p stuck_time:=3.000 -p relocalize_distance:=1.500 "
        "-p trace_file:=%s -p motion_enable_file:=%s "
        "-p use_body_yaw_alignment:=%s "
        "-p body_yaw_topic:=%s "
        "-p body_yaw_alignment_samples:=%s "
        "-p body_yaw_alignment_max_spread_deg:=%s "
        "-p body_yaw_max_age:=%s %s"
    ) % (
        follower_trace_script,
        follower_route_arg,
        speed_arg,
        speed_arg,
        loop_arg,
        shlex.quote(follower_trace),
        motion_enable_file_arg,
        use_body_yaw_alignment_arg,
        body_yaw_topic_arg,
        body_yaw_alignment_samples_arg,
        body_yaw_alignment_max_spread_deg_arg,
        body_yaw_max_age_arg,
        horizontal_frame_params,
    )
    follower_frame_ready_probe = (
        (
            "grep -q 'FOLLOWER_HORIZONTAL_FRAME_READY' %s"
            % shlex.quote(follower_log)
        )
        if use_horizontal_frame
        else (
            "grep -q 'FOLLOWER_BODY_YAW_READY' %s"
            % shlex.quote(follower_log)
            if use_body_yaw_alignment
            else "true"
        )
    )
    session_guard_cmd = (
        "python3 -u %s --metadata %s --active-file %s --mode patrol "
        "--enable-file %s --manifest %s --event-log %s"
    ) % (
        session_guard_script,
        anchor_metadata_arg,
        patrol_active_file_arg,
        motion_enable_file_arg,
        patrol_manifest_arg,
        shlex.quote(session_guard_log),
    )
    guard_pattern = (
        r"[l]ocalization_session_guard.py.*"
        + re.escape(patrol_run_dir.name)
    )
    telemetry_pattern = (
        r"[g]o2_experiment_telemetry.py.*"
        + re.escape(patrol_run_dir.name)
    )
    performance_pattern = (
        r"[p]atrol_performance_monitor.py.*"
        + re.escape(patrol_run_dir.name)
    )
    control_cleanup_ids = non_shell_process_ids(
        r"[g]o2_saas_agent.py video-loop|[w]aypoint_follower|"
        r"[u]nitree_safe_cmd_node|[c]md_vel_udp_sender|"
        r"[g]o2_sdk2_udp_receiver|[p]atrol_performance_monitor.py|"
        r"[g]o2_experiment_telemetry.py"
    )
    rosbag_cleanup_ids = non_shell_process_ids(rosbag_process_pattern)
    performance_group_cleanup = terminate_detached_group_command(
        performance_pgid_file,
        graceful_signal="TERM",
        graceful_wait_attempts=5,
    )
    telemetry_group_cleanup = terminate_detached_group_command(
        experiment_telemetry_pgid_file,
        graceful_signal="TERM",
        graceful_wait_attempts=10,
    )
    rosbag_group_cleanup = terminate_detached_group_command(
        rosbag_pgid_file,
        graceful_signal="INT",
        graceful_wait_attempts=10,
    )
    guard_group_cleanup = terminate_detached_group_command(
        session_guard_pgid_file,
        graceful_signal="TERM",
        graceful_wait_attempts=5,
    )
    startup_cleanup = (
        "rm -f %s %s %s %s; "
        "control_pids=$(%s || true); "
        "[ -n \"$control_pids\" ] && "
        "kill -TERM $control_pids 2>/dev/null || true; "
        "%s %s %s %s "
        "rosbag_pids=$(%s || true); "
        "[ -n \"$rosbag_pids\" ] && "
        "kill -INT $rosbag_pids 2>/dev/null || true"
    ) % (
        patrol_active_file_arg,
        motion_enable_file_arg,
        patrol_video_active_arg,
        service_video_run_arg,
        control_cleanup_ids,
        performance_group_cleanup,
        telemetry_group_cleanup,
        rosbag_group_cleanup,
        guard_group_cleanup,
        rosbag_cleanup_ids,
    )

    commands = [
        (
            "conflict=$(ps -eo pid=,comm=,args= | "
            "awk '$2 != \"bash\" && $2 != \"sh\" && "
            "$0 ~ /[r]oute_recorder|[g]o2map_capture|"
            "\\/tmp\\/[z]1pro_video_loop\\.sh/ {print $1}' | "
            "grep -vx \"$$\" || true); "
            "[ -n \"$conflict\" ] && { "
            "echo PATROL_MODE_CONFLICT recorder_or_pcd_or_manual_video; "
            "echo \"$conflict\"; exit 4; };"
        ),
        (
            "p=$(ps -eo pid=,comm=,args= | "
            "awk '$2 != \"bash\" && $2 != \"sh\" && "
            "$0 ~ /[w]aypoint_follower|[u]nitree_safe_cmd_node|"
            "[c]md_vel_udp_sender|[g]o2_sdk2_udp_receiver|"
            "[p]atrol_performance_monitor.py|"
            "[g]o2_experiment_telemetry.py|[r]os2 bag record/ "
            "{print $1}' | grep -vx \"$$\" || true); "
            "[ -n \"$p\" ] && { echo PATROL_ALREADY_RUNNING; "
            "echo \"$p\"; exit 4; };"
        ),
        "mkdir -p %s;" % patrol_day_dir_arg,
        (
            "if ! mkdir %s; then echo PATROL_LOG_DIR_EXISTS %s >&2; "
            "exit 5; fi;"
        ) % (patrol_run_dir_arg, patrol_run_dir_arg),
        "rm -f %s %s;" % (motion_enable_file_arg, patrol_active_file_arg),
        "cp -- %s %s || exit 5;" % (source_route_arg, route_copy_arg),
        route_recording_copy_cmd,
        horizontal_route_copy_cmd,
        "printf '%%s' %s >%s;" % (manifest_text_arg, patrol_manifest_arg),
        base_log_offset_cmd,
        (
            "mkdir -p %s; printf '%%s\\n' %s >%s;"
            % (video_run_dir_arg, patrol_run_dir_arg, current_patrol_run_arg)
        ),
        "ln -sfn %s /tmp/go2_saas_sdk_receiver.log;"
        % shlex.quote(sdk_receiver_log),
        "ln -sfn %s /tmp/go2_saas_cmd_vel_sender.log;"
        % shlex.quote(cmd_vel_sender_log),
        "ln -sfn %s /tmp/go2_saas_safe.log;" % shlex.quote(safe_log),
        "ln -sfn %s /tmp/go2_saas_follower.log;"
        % shlex.quote(follower_log),
        "ln -sfn %s /tmp/go2_saas_rosbag.log;"
        % shlex.quote(rosbag_log),
        "ln -sfn %s /tmp/go2_saas_performance.log;"
        % shlex.quote(performance_log),
        "ln -sfn %s /tmp/go2_saas_experiment_telemetry.log;"
        % shlex.quote(experiment_telemetry_log),
        "echo PATROL_LOG_DIR=%s;" % patrol_run_dir_arg,
        (
            "bash %s || { rc=$?; rm -f %s; exit $rc; };"
            % (ensure_base_script, current_patrol_run_arg)
        ),
        (
            "if ! %s >%s 2>&1; then "
            "echo EXPERIMENT_START_SNAPSHOT_FAILED >&2; "
            "tail -n 80 %s >&2; %s; exit 48; fi; "
            "echo EXPERIMENT_START_SNAPSHOT_READY;"
            % (
                experiment_snapshot_start_cmd,
                shlex.quote(
                    str(patrol_run_dir / "system_start.log")
                ),
                shlex.quote(
                    str(patrol_run_dir / "system_start.log")
                ),
                startup_cleanup,
            )
        ),
        "%s echo EXPERIMENT_TELEMETRY_LAUNCHED log=%s;"
        % (
            detached_command(
                experiment_telemetry_cmd,
                experiment_telemetry_log,
                experiment_telemetry_pgid_file,
            ),
            shlex.quote(experiment_telemetry_log),
        ),
        wait_for_detached_ready(
            non_shell_process_probe(telemetry_pattern),
            experiment_telemetry_pgid_file,
            extra_probe=(
                "grep -q %s %s"
                % (
                    shlex.quote('"kind":"recorder_ready"'),
                    shlex.quote(experiment_telemetry_jsonl),
                )
            ),
            attempts=50,
            poll_seconds=0.2,
            ready_var="telemetry_ready",
        ),
        (
            "if [ \"$telemetry_ready\" != 1 ]; then "
            "echo EXPERIMENT_TELEMETRY_NOT_READY >&2; "
            "tail -n 80 %s >&2; %s; exit 49; fi; "
            "echo EXPERIMENT_TELEMETRY_READY "
            "attempt=$startup_attempt;"
            % (
                shlex.quote(experiment_telemetry_log),
                startup_cleanup,
            )
        ),
        "%s echo PERFORMANCE_MONITOR_LAUNCHED log=%s;"
        % (
            detached_command(
                performance_monitor_cmd,
                performance_log,
                performance_pgid_file,
            ),
            shlex.quote(performance_log),
        ),
        wait_for_detached_ready(
            non_shell_process_probe(performance_pattern),
            performance_pgid_file,
            extra_probe=(
                "grep -q %s %s"
                % (
                    shlex.quote("PERF_MONITOR_START"),
                    shlex.quote(performance_log),
                )
            ),
            attempts=40,
            poll_seconds=0.2,
            ready_var="performance_ready",
        ),
        (
            "if [ \"$performance_ready\" != 1 ]; then "
            "echo PERFORMANCE_MONITOR_NOT_READY >&2; "
            "tail -n 80 %s >&2; %s; exit 50; fi; "
            "echo PERFORMANCE_MONITOR_READY "
            "attempt=$startup_attempt;"
            % (
                shlex.quote(performance_log),
                startup_cleanup,
            )
        ),
        "%s echo SDK_RECEIVER_STARTED iface=%s log=%s; sleep 4;"
        % (
            detached_command(sdk_receiver_cmd, sdk_receiver_log),
            sdk_if_arg,
            shlex.quote(sdk_receiver_log),
        ),
        (
            "if grep -Eq "
            "'StandUp ret=[1-9][0-9]*|BalanceStand ret=[1-9][0-9]*' %s; "
            "then echo MOTION_SDK_NOT_READY: "
            "StandUp/BalanceStand returned nonzero. >&2; %s; exit 42; fi;"
            % (shlex.quote(sdk_receiver_log), startup_cleanup)
        ),
        (
            "if ! %s; "
            "then echo MOTION_SDK_NOT_READY: "
            "SDK receiver exited before patrol start. >&2; %s; exit 42; fi;"
            % (
                non_shell_process_probe(r"[g]o2_sdk2_udp_receiver"),
                startup_cleanup,
            )
        ),
        "%s echo CMD_VEL_SENDER_STARTED log=%s; sleep 1;"
        % (
            detached_command(cmd_vel_sender_cmd, cmd_vel_sender_log),
            shlex.quote(cmd_vel_sender_log),
        ),
        "%s echo SAFE_STARTED log=%s; sleep 1;"
        % (
            detached_command(safe_cmd, safe_log),
            shlex.quote(safe_log),
        ),
        (
            "if ! bash %s --fresh-only; then "
            "echo FASTLIO_NOT_FRESH_AFTER_STARTUP >&2; %s; exit 44; fi;"
            % (ensure_base_script, startup_cleanup)
        ),
        (
            "if ! { %s }; then echo ROUTE_FRAME_PREPARATION_FAILED >&2; "
            "%s; exit 47; fi;"
            % (route_prepare_cmd, startup_cleanup)
        ),
        (
            "python3 %s --route-file %s --max-distance %s "
            "--max-yaw-error %s || { rc=$?; %s; exit $rc; };"
            % (
                alignment_script,
                route_arg,
                start_max_distance_arg,
                start_max_yaw_error_arg,
                startup_cleanup,
            )
        ),
        (
            "if ! %s; then setsid nohup python3 -u %s "
            "</dev/null >>%s 2>&1 & echo BASE_HEALTH_WATCHDOG_STARTED; fi;"
            % (
                non_shell_process_probe(r"[g]o2_base_health_watchdog.py"),
                health_watchdog_script,
                health_watchdog_log,
            )
        ),
        "%s echo ROSBAG_LAUNCHED log=%s;"
        % (
            detached_command(rosbag_cmd, rosbag_log, rosbag_pgid_file),
            shlex.quote(rosbag_log),
        ),
        wait_for_detached_ready(
            non_shell_process_probe(rosbag_process_pattern),
            rosbag_pgid_file,
            extra_probe=(
                "find %s -maxdepth 1 -type f -name '*.db3' "
                "-print -quit 2>/dev/null | grep -q ."
                % shlex.quote(rosbag_dir)
            ),
            attempts=PATROL_ROSBAG_READY_ATTEMPTS,
            poll_seconds=PATROL_ROSBAG_READY_POLL_SECONDS,
            ready_var="rosbag_ready",
        ),
        (
            "if [ \"$rosbag_ready\" != 1 ]; then "
            "echo ROSBAG_NOT_READY: recorder did not become ready within "
            "10 seconds. >&2; "
            "tail -n 40 %s >&2; %s; exit 41; fi;"
            % (
                shlex.quote(rosbag_log),
                startup_cleanup,
            )
        ),
        "echo ROSBAG_READY attempt=$startup_attempt log=%s;"
        % shlex.quote(rosbag_log),
        "mkdir -p %s; touch %s;" % (
            video_run_dir_arg,
            patrol_video_active_arg,
        ),
        (
            "if ! %s; then touch %s; "
            "setsid nohup python3 -u %s video-loop --seconds 20 --upload "
            "--run-file %s </dev/null >/tmp/go2_saas_video_loop.log "
            "2>&1 & echo VIDEO_LOOP_STARTED; fi;"
            % (
                non_shell_process_probe(
                    r"[g]o2_saas_agent.py video-loop"
                ),
                service_video_run_arg,
                agent_script,
                service_video_run_arg,
            )
        ),
        "touch %s;" % patrol_active_file_arg,
        "%s echo LOCALIZATION_SESSION_GUARD_LAUNCHED log=%s;"
        % (
            detached_command(
                session_guard_cmd,
                session_guard_log,
                session_guard_pgid_file,
            ),
            shlex.quote(session_guard_log),
        ),
        wait_for_detached_ready(
            non_shell_process_probe(guard_pattern),
            session_guard_pgid_file,
            extra_probe=(
                "grep -q %s %s"
                % (
                    shlex.quote("SESSION_GUARD_STARTED"),
                    shlex.quote(session_guard_log),
                )
            ),
            attempts=PATROL_GUARD_READY_ATTEMPTS,
            poll_seconds=PATROL_GUARD_READY_POLL_SECONDS,
            ready_var="guard_ready",
        ),
        (
            "if [ \"$guard_ready\" != 1 ]; then "
            "echo LOCALIZATION_SESSION_GUARD_NOT_READY: guard did not "
            "become ready within 10 seconds. >&2; "
            "%s; exit 46; fi;"
            % startup_cleanup
        ),
        "echo LOCALIZATION_SESSION_GUARD_READY "
        "attempt=$startup_attempt log=%s;"
        % shlex.quote(session_guard_log),
        detached_command(follower_cmd, follower_log),
        (
            "follower_ready=0; for i in $(seq 1 30); do "
            "if grep -q 'FOLLOWER_EXACT_TRACE_READY' %s && "
            "grep -q 'FOLLOWER_ODOM_READY' %s && %s; "
            "then follower_ready=1; break; fi; sleep 0.5; done;"
            % (
                shlex.quote(follower_log),
                shlex.quote(follower_log),
                follower_frame_ready_probe,
            )
        ),
        (
            "if [ \"$follower_ready\" != 1 ]; then "
                "echo FOLLOWER_NOT_READY: waypoint_follower exited during "
                "startup, did not receive five fresh odometry callbacks, "
                "or did not lock its selected heading frame. "
                ">&2; tail -n 40 %s >&2; %s; exit 43; fi;"
            % (shlex.quote(follower_log), startup_cleanup)
        ),
        "echo FOLLOWER_WARM_READY log=%s;"
        % shlex.quote(follower_log),
        (
            "if ! bash %s --patrol-start-gate; then "
            "echo PATROL_START_GATE_FAILED: CPU, FAST-LIO or follower "
            "startup did not become stable. >&2; %s; exit 45; fi;"
            % (ensure_base_script, startup_cleanup)
        ),
        "touch %s;" % motion_enable_file_arg,
        (
            "motion_released=0; for i in $(seq 1 20); do "
            "if grep -q 'FOLLOWER_MOTION_INTERLOCK_RELEASED' %s; "
            "then motion_released=1; break; fi; sleep 0.1; done;"
            % shlex.quote(follower_log)
        ),
        (
            "if [ \"$motion_released\" != 1 ]; then "
            "echo FOLLOWER_MOTION_RELEASE_FAILED >&2; "
            "tail -n 40 %s >&2; %s; exit 51; fi;"
            % (shlex.quote(follower_log), startup_cleanup)
        ),
        "echo FOLLOWER_STARTED motion_interlock=released log=%s;"
        % shlex.quote(follower_log),
        (
            "echo PATROL_STARTED route=%s speed=%s loop=%s log_dir=%s"
            % (
                shlex.quote(route_path.name),
                speed_arg,
                loop_arg,
                patrol_run_dir_arg,
            )
        ),
    ]
    return ros_env_prefix() + " ".join(command for command in commands if command)


def stop_patrol_command():
    rosbag_pattern_arg = shlex.quote(
        r"[r]os2 bag record.*" + re.escape(str(PATROL_RUNS_DIR))
    )
    current_patrol_run_arg = shlex.quote(
        str(CURRENT_PATROL_RUN_FILE)
    )
    return ros_env_prefix() + (
        "rm -f %s /tmp/go2_saas_video.run; "
        "run_dir=$(cat %s 2>/dev/null || true); "
        "if [ -n \"$run_dir\" ] && [ -d \"$run_dir\" ] && "
        "[ -f \"$run_dir/base_log_offsets.txt\" ]; then "
        ": >\"$run_dir/base_log_stop_offsets.txt\"; "
        "while IFS='|' read -r stop_src ignored_start; do "
        "stop_size=$(stat -c %%s \"$stop_src\" 2>/dev/null || echo 0); "
        "printf '%%s|%%s\\n' \"$stop_src\" \"$stop_size\" "
        ">>\"$run_dir/base_log_stop_offsets.txt\"; "
        "done <\"$run_dir/base_log_offsets.txt\"; fi; "
        "[ -n \"$run_dir\" ] && rm -f \"$run_dir/.patrol_active\" "
        "\"$run_dir/.motion_enabled\" || true; "
        "pkill -TERM -f '[l]ocalization_session_guard.py.*--mode patrol' "
        "2>/dev/null || true; "
        "p=$(ps -eo pid=,comm=,args= | awk '$2 != \"bash\" && $2 != \"sh\" && $0 ~ /[w]aypoint_follower|[u]nitree_safe_cmd_node|[c]md_vel_udp_sender|[g]o2_sdk2_udp_receiver|[p]atrol_performance_monitor.py|[g]o2_experiment_telemetry.py/ {print $1}' | grep -vx \"$$\" | tr \"\\n\" \" \" || true); "
        "[ -n \"$p\" ] && kill -TERM $p 2>/dev/null || true; sleep 1; "
        "p2=$(ps -eo pid=,comm=,args= | awk '$2 != \"bash\" && $2 != \"sh\" && $0 ~ /[w]aypoint_follower|[u]nitree_safe_cmd_node|[c]md_vel_udp_sender|[g]o2_sdk2_udp_receiver|[p]atrol_performance_monitor.py|[g]o2_experiment_telemetry.py/ {print $1}' | grep -vx \"$$\" | tr \"\\n\" \" \" || true); "
        "[ -n \"$p2\" ] && kill -KILL $p2 2>/dev/null || true; "
        "ros2 topic pub -1 /api/sport/request unitree_api/msg/Request \"{header: {identity: {id: 9999, api_id: 1003}, lease: {id: 0}, policy: {priority: 0, noreply: false}}, parameter: '{}', binary: []}\" >/dev/null 2>&1 || true; "
        "sdk_if=${GO2_SDK_IF:-eth0}; %s/build/go2_cmd_vel_bridge/go2_sdk2_motion_probe --iface \"$sdk_if\" stop >/dev/null 2>&1 || true; "
        "bp=$(pgrep -f %s | tr \"\\n\" \" \" || true); "
        "[ -n \"$bp\" ] && kill -INT $bp 2>/dev/null || true; sleep 2; "
        "bp2=$(pgrep -f %s | tr \"\\n\" \" \" || true); "
        "[ -n \"$bp2\" ] && kill -TERM $bp2 2>/dev/null || true; sleep 1; "
        "if [ -n \"$run_dir\" ] && [ -d \"$run_dir\" ]; then "
        "printf 'stopped_at=%%s\\n' \"$(date '+%%Y-%%m-%%dT%%H:%%M:%%S%%z')\" >>\"$run_dir/manifest.txt\"; "
        "if [ -d \"$run_dir/rosbag\" ]; then "
        "ros2 bag info \"$run_dir/rosbag\" >\"$run_dir/rosbag_info.txt\" 2>&1 || true; fi; "
        "python3 -u %s/scripts/manual_route_anchor.py --capture-only "
        "--metadata \"$run_dir/localization_session_end.json\" "
        "--timeout 12.0 --stable-seconds 1.0 --min-updates 8 "
        "--max-local-gap 0.35 --max-translation 0.08 --max-yaw 0.08 "
        ">\"$run_dir/localization_session_end.log\" 2>&1 || "
        "printf 'localization_session_end_warning=true\\n' >>\"$run_dir/manifest.txt\"; "
        "python3 -u %s/scripts/go2_experiment_snapshot.py "
        "--output \"$run_dir/system_end.json\" --phase stop "
        "--workspace %s --route-file \"$run_dir/route_original.csv\" "
        "--label \"$(basename \"$run_dir\")\" "
        ">\"$run_dir/system_end.log\" 2>&1 || "
        "printf 'system_end_snapshot_warning=true\\n' >>\"$run_dir/manifest.txt\"; "
        "mkdir -p \"$run_dir/base_logs\"; "
        ": >\"$run_dir/base_log_slices.txt\"; "
        "while IFS='|' read -r src start; do "
        "[ -f \"$src\" ] || continue; "
        "case \"$start\" in ''|*[!0-9]*) start=0;; esac; "
        "size=$(stat -c %%s \"$src\" 2>/dev/null || echo 0); "
        "end=$(awk -F'|' -v target=\"$src\" "
        "'$1 == target {print $2; exit}' "
        "\"$run_dir/base_log_stop_offsets.txt\" 2>/dev/null || true); "
        "case \"$end\" in ''|*[!0-9]*) end=\"$size\";; esac; "
        "[ \"$end\" -gt \"$size\" ] && end=\"$size\"; "
        "truncated=false; if [ \"$end\" -lt \"$start\" ]; then "
        "start=0; truncated=true; fi; "
        "count=$((end - start)); "
        "if [ \"$count\" -gt 0 ]; then "
        "tail -c \"+$((start + 1))\" \"$src\" 2>/dev/null | "
        "head -c \"$count\" "
        ">\"$run_dir/base_logs/$(basename \"$src\")\" || true; "
        "else : >\"$run_dir/base_logs/$(basename \"$src\")\"; fi; "
        "printf '%%s|%%s|%%s|%%s\\n' \"$src\" \"$start\" "
        "\"$end\" \"$truncated\" >>\"$run_dir/base_log_slices.txt\"; "
        "done <\"$run_dir/base_log_offsets.txt\"; "
        "python3 -u %s/scripts/go2_experiment_audit.py "
        "--run-dir \"$run_dir\" >\"$run_dir/experiment_audit.log\" "
        "2>&1 || printf 'experiment_audit_warning=true\\n' "
        ">>\"$run_dir/manifest.txt\"; "
        "sha256sum \"$run_dir\"/route_original.csv "
        "\"$run_dir\"/route_runtime.csv "
        "\"$run_dir\"/manual_anchor.json "
        "\"$run_dir\"/experiment_telemetry.jsonl "
        "\"$run_dir\"/follower_control_trace.jsonl "
        "2>/dev/null >\"$run_dir/evidence_sha256.txt\" || true; "
        "run_kib=$(du -sk \"$run_dir\" 2>/dev/null | awk '{print $1}'); "
        "printf 'disk_usage_kib=%%s\\n' \"${run_kib:-0}\" >>\"$run_dir/manifest.txt\"; fi; "
        "rm -f %s; "
        "echo PATROL_STOPPED"
    ) % (
        shlex.quote(str(PATROL_VIDEO_ACTIVE_FILE)),
        current_patrol_run_arg,
        shlex.quote(WS),
        rosbag_pattern_arg,
        rosbag_pattern_arg,
        shlex.quote(WS),
        shlex.quote(WS),
        shlex.quote(WS),
        shlex.quote(WS),
        current_patrol_run_arg,
    )


def start_base_command():
    return (
        "p=$(ps -eo pid=,comm=,args= | "
        "awk '$2 != \"bash\" && $2 != \"sh\" && "
        "$0 ~ /[r]oute_recorder|[g]o2map_capture|[w]aypoint_follower|"
        "[u]nitree_safe_cmd_node|[c]md_vel_udp_sender|"
        "[g]o2_sdk2_udp_receiver|[l]ocalization_session_guard.py/ "
        "{print $1}' | "
        "grep -vx \"$$\" || true); "
        "[ -n \"$p\" ] && { "
        "echo BASE_RESTART_BLOCKED_ACTIVE_MODE; "
        "[ -n \"$p\" ] && echo pids=$p; exit 4; }; "
        "setsid nohup bash %s/scripts/base_bringup.sh </dev/null "
        ">/tmp/console_base.log 2>&1 & echo STARTED"
    ) % WS


class WarmRuntimeClient(object):
    """One DDS participant for the lifetime of the SaaS command loop.

    Creating and destroying an rclpy context for every command makes local
    service discovery part of the operator-visible start delay.  This client
    is created only after the telemetry worker has been spawned, remains
    single-threaded with command dispatch, and never starts navigation itself.
    """

    def __init__(self, retry_interval=None):
        self._rclpy = None
        self._node = None
        self._start_client = None
        self._stop_client = None
        self._StartPatrol = None
        self._Trigger = None
        self._owns_context = False
        self._start_attempted = False
        self._error = "RUNTIME_CLIENT_NOT_STARTED"
        self._ready_at_epoch = None
        self._attempt_count = 0
        self._retry_interval = max(
            0.25,
            float(
                retry_interval
                if retry_interval is not None
                else os.environ.get("GO2_RUNTIME_CLIENT_RETRY_INTERVAL", "5")
            ),
        )
        self._next_start_attempt_monotonic = 0.0

    def _initialize(self):
        import rclpy
        from go2_nav2_interfaces.srv import StartPatrol
        from std_srvs.srv import Trigger

        self._rclpy = rclpy
        self._StartPatrol = StartPatrol
        self._Trigger = Trigger
        if not rclpy.ok():
            rclpy.init(args=None)
            self._owns_context = True
        self._node = rclpy.create_node(
            "go2_saas_warm_runtime_client_%s" % os.getpid()
        )
        self._start_client = self._node.create_client(
            StartPatrol,
            "/go2/patrol/start",
        )
        self._stop_client = self._node.create_client(
            Trigger,
            "/go2/patrol/stop",
        )

    def start(self, force_retry=False):
        if self._node is not None:
            return True
        now = time.monotonic()
        if (
            self._start_attempted
            and not force_retry
            and now < self._next_start_attempt_monotonic
        ):
            return False
        self._start_attempted = True
        self._attempt_count += 1
        try:
            self._initialize()
            self._ready_at_epoch = time.time()
            self._next_start_attempt_monotonic = 0.0
            self._error = ""
            print(
                "WARM_RUNTIME_CLIENT_READY attempt=%s" % self._attempt_count,
                flush=True,
            )
            return True
        except Exception as exc:  # noqa: BLE001
            self._error = "RUNTIME_CLIENT_INIT_ERROR: %s" % exc
            self._next_start_attempt_monotonic = now + self._retry_interval
            print(self._error, file=sys.stderr, flush=True)
            self.close()
            return False

    def maintain(self):
        """Retry boot-time DDS setup between command polls, never in dispatch."""
        if self._node is not None:
            return True
        return self.start()

    def _mark_transport_broken(self, reason):
        self._error = str(reason)
        self._next_start_attempt_monotonic = (
            time.monotonic() + self._retry_interval
        )
        self.close()

    def diagnostics(self):
        return {
            "mode": "warm",
            "ready": self._node is not None,
            "readyAtEpoch": self._ready_at_epoch,
            "error": self._error or None,
            "attemptCount": self._attempt_count,
            "retryIntervalSeconds": self._retry_interval,
        }

    def _base_result(self, service_name):
        return {
            "service": service_name,
            "clientMode": "warm",
            "warmClientReadyAtEpoch": self._ready_at_epoch,
            "transportOk": False,
            "success": False,
            "message": "",
            "payload": None,
        }

    def _call(self, service_name, client, request, timeout):
        started = time.monotonic()
        result = self._base_result(service_name)
        try:
            if self._node is None or self._rclpy is None:
                result["message"] = self._error or "RUNTIME_CLIENT_NOT_READY"
                return result
            if not self._rclpy.ok():
                result["message"] = "RUNTIME_CONTEXT_NOT_OK"
                self._mark_transport_broken(result["message"])
                return result
            deadline = started + max(0.05, float(timeout))
            if not client.service_is_ready():
                remaining = max(0.0, deadline - time.monotonic())
                if remaining <= 0.0 or not client.wait_for_service(
                    timeout_sec=min(0.05, remaining)
                ):
                    result["message"] = "RUNTIME_SERVICE_UNAVAILABLE"
                    return result
            future = client.call_async(request)
            remaining = max(0.0, deadline - time.monotonic())
            if remaining > 0.0:
                self._rclpy.spin_until_future_complete(
                    self._node,
                    future,
                    timeout_sec=remaining,
                )
            if not future.done() or future.result() is None:
                try:
                    future.cancel()
                except Exception:  # noqa: BLE001
                    pass
                result["message"] = "RUNTIME_SERVICE_TIMEOUT"
                return result
            response = future.result()
            result["transportOk"] = True
            result["success"] = bool(response.success)
            result["message"] = str(response.message)
            result["payload"] = parse_json_text(response.message)
            return result
        except Exception as exc:  # noqa: BLE001
            result["message"] = "RUNTIME_SERVICE_ERROR: %s" % exc
            self._mark_transport_broken(result["message"])
            return result
        finally:
            result["elapsedMs"] = round(
                (time.monotonic() - started) * 1000.0,
                1,
            )

    def call_start(self, params, timeout=0.45):
        request = self._StartPatrol.Request() if self._StartPatrol else None
        if request is None:
            result = self._base_result("/go2/patrol/start")
            result["message"] = self._error or "RUNTIME_CLIENT_NOT_READY"
            result["elapsedMs"] = 0.0
            return result
        request.expected_map_version = param_first(
            params,
            ("mapVersion", "map_version"),
        )
        request.expected_route_id = param_first(
            params,
            ("routeId", "route_id"),
        )
        return self._call(
            "/go2/patrol/start",
            self._start_client,
            request,
            timeout,
        )

    def call_trigger(self, service_name, timeout=1.0):
        if service_name != "/go2/patrol/stop":
            result = self._base_result(service_name)
            result["message"] = "RUNTIME_SERVICE_NOT_PREWARMED"
            result["elapsedMs"] = 0.0
            return result
        request = self._Trigger.Request() if self._Trigger else None
        if request is None:
            result = self._base_result(service_name)
            result["message"] = self._error or "RUNTIME_CLIENT_NOT_READY"
            result["elapsedMs"] = 0.0
            return result
        return self._call(
            service_name,
            self._stop_client,
            request,
            timeout,
        )

    def close(self):
        node = self._node
        self._node = None
        self._start_client = None
        self._stop_client = None
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        if self._owns_context and self._rclpy is not None:
            try:
                if self._rclpy.ok():
                    self._rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass
        self._owns_context = False
        self._rclpy = None
        self._StartPatrol = None
        self._Trigger = None
        self._ready_at_epoch = None


def _set_warm_runtime_client(client):
    global _WARM_RUNTIME_CLIENT
    _WARM_RUNTIME_CLIENT = client


def call_runtime_trigger(service_name, timeout=1.5):
    """Call the already-warm runtime; never launch navigation from a command."""
    if _WARM_RUNTIME_CLIENT is not None:
        return _WARM_RUNTIME_CLIENT.call_trigger(service_name, timeout=timeout)
    started = time.monotonic()
    result = {
        "service": service_name,
        "clientMode": "one-shot-fallback",
        "transportOk": False,
        "success": False,
        "message": "",
        "payload": None,
    }
    node = None
    initialized = False
    try:
        import rclpy
        from std_srvs.srv import Trigger

        rclpy.init(args=None)
        initialized = True
        node = rclpy.create_node("go2_saas_runtime_client")
        client = node.create_client(Trigger, service_name)
        wait_seconds = min(0.5, max(0.05, float(timeout) * 0.4))
        if not client.wait_for_service(timeout_sec=wait_seconds):
            result["message"] = "RUNTIME_SERVICE_UNAVAILABLE"
            return result
        future = client.call_async(Trigger.Request())
        remaining = max(0.05, float(timeout) - (time.monotonic() - started))
        rclpy.spin_until_future_complete(node, future, timeout_sec=remaining)
        if not future.done() or future.result() is None:
            result["message"] = "RUNTIME_SERVICE_TIMEOUT"
            return result
        response = future.result()
        result["transportOk"] = True
        result["success"] = bool(response.success)
        result["message"] = str(response.message)
        result["payload"] = parse_json_text(response.message)
        return result
    except Exception as exc:  # noqa: BLE001
        result["message"] = "RUNTIME_SERVICE_ERROR: %s" % exc
        return result
    finally:
        result["elapsedMs"] = round((time.monotonic() - started) * 1000.0, 1)
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        if initialized:
            try:
                rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass


def call_runtime_start(params, timeout=0.75):
    """Atomically bind a start request to the selected map and route."""
    if _WARM_RUNTIME_CLIENT is not None:
        return _WARM_RUNTIME_CLIENT.call_start(params, timeout=timeout)
    started = time.monotonic()
    result = {
        "service": "/go2/patrol/start",
        "clientMode": "one-shot-fallback",
        "transportOk": False,
        "success": False,
        "message": "",
        "payload": None,
    }
    node = None
    initialized = False
    try:
        import rclpy
        from go2_nav2_interfaces.srv import StartPatrol

        rclpy.init(args=None)
        initialized = True
        node = rclpy.create_node("go2_saas_runtime_start_client")
        client = node.create_client(StartPatrol, "/go2/patrol/start")
        wait_seconds = min(0.20, max(0.05, float(timeout) * 0.3))
        if not client.wait_for_service(timeout_sec=wait_seconds):
            result["message"] = "RUNTIME_SERVICE_UNAVAILABLE"
            return result
        request = StartPatrol.Request()
        request.expected_map_version = param_first(
            params, ("mapVersion", "map_version")
        )
        request.expected_route_id = param_first(
            params, ("routeId", "route_id")
        )
        future = client.call_async(request)
        remaining = max(0.05, float(timeout) - (time.monotonic() - started))
        rclpy.spin_until_future_complete(node, future, timeout_sec=remaining)
        if not future.done() or future.result() is None:
            result["message"] = "RUNTIME_SERVICE_TIMEOUT"
            return result
        response = future.result()
        result["transportOk"] = True
        result["success"] = bool(response.success)
        result["message"] = str(response.message)
        result["payload"] = parse_json_text(response.message)
        return result
    except Exception as exc:  # noqa: BLE001
        result["message"] = "RUNTIME_SERVICE_ERROR: %s" % exc
        return result
    finally:
        result["elapsedMs"] = round(
            (time.monotonic() - started) * 1000.0,
            1,
        )
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        if initialized:
            try:
                rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass


def versioned_runtime_request_detail(params, service_result=None, dry_run=False):
    requested_map = param_first(params, ("mapVersion", "map_version"))
    requested_route = param_first(params, ("routeId", "route_id"))
    legacy_selector = param_first(
        params,
        ("fileName", "file_name", "routeFile", "route_file", "route", "csv"),
    )
    return {
        "mode": "active_versioned_map",
        "contract": "go2.patrol_response.v1",
        "requestedMapVersion": requested_map,
        "requestedRouteId": requested_route,
        "legacyRouteSelectorIgnored": legacy_selector,
        "policy": (
            "the activated immutable map owns the route, speed, localization, "
            "controller and collision profiles"
        ),
        "dryRun": bool(dry_run),
        "serviceResult": service_result,
    }


def _runtime_response_matches_request(params, service_result):
    payload = service_result.get("payload") or {}
    expected_map = param_first(params, ("mapVersion", "map_version"))
    expected_route = param_first(params, ("routeId", "route_id"))
    if expected_map and payload.get("mapVersion") != expected_map:
        return False, "REQUESTED_MAP_VERSION_IS_NOT_ACTIVE"
    if expected_route and payload.get("routeId") != expected_route:
        return False, "REQUESTED_ROUTE_IS_NOT_ACTIVE"
    return True, "OK"


def run_start_patrol(params, execute_safe=False):
    try:
        mode = localization_mode_from_params(params)
    except Exception as exc:  # noqa: BLE001
        return "rejected", str(exc), {"action": "start_patrol", "params": params}
    if mode == "map":
        detail = {
            "action": "start_patrol",
            "params": params,
            "runtime": versioned_runtime_request_detail(
                params, dry_run=not execute_safe
            ),
        }
        if not execute_safe:
            return "success", "versioned-map start_patrol dry-run accepted", detail
        # Leave headroom inside the 500 ms robot-side acknowledgement gate.
        service_result = call_runtime_start(params, timeout=0.45)
        detail["runtime"] = versioned_runtime_request_detail(
            params, service_result=service_result
        )
        if not service_result.get("transportOk"):
            return "failed", service_result.get("message") or "runtime unavailable", detail
        matches, mismatch = _runtime_response_matches_request(params, service_result)
        if not matches:
            # The typed runtime service rejects identity mismatches before it
            # creates a goal. Do not let a stale cloud command stop a valid
            # patrol. A success response with the wrong identity is instead
            # a service-contract violation and is stopped defensively.
            if service_result.get("success"):
                detail["runtime"]["identityMismatchEmergencyStop"] = (
                    call_runtime_trigger("/go2/patrol/stop", timeout=1.0)
                )
            return "rejected", mismatch, detail
        status = "success" if service_result.get("success") else "rejected"
        payload = service_result.get("payload") or {}
        message = (
            payload.get("operatorMessage")
            or payload.get("reason")
            or service_result.get("message")
            or "runtime response"
        )
        return status, message, detail

    if not legacy_patrol_enabled():
        return (
            "rejected",
            "LEGACY_PATROL_DISABLED: activate a release map and use localizationMode=map",
            {
                "action": "start_patrol",
                "params": params,
                "legacyMode": mode,
            },
        )
    try:
        route_path, route_info = prepare_route_csv(params, dry_run=not execute_safe)
    except Exception as exc:  # noqa: BLE001
        return "rejected", str(exc), {"action": "start_patrol", "params": params}
    if not execute_safe:
        route_info["dryRun"] = True
        return "success", "start_patrol dry-run accepted", {"action": "start_patrol", "params": params, "route": route_info}
    try:
        cmd = start_patrol_command(route_path, params, route_info=route_info)
    except Exception as exc:  # noqa: BLE001
        return "rejected", str(exc), {"action": "start_patrol", "params": params, "route": route_info}
    out, err, rc = shell_out(["bash", "-lc", cmd], timeout=240)
    status = "success" if rc == 0 else "failed"
    failure_finalization = None
    if rc != 0:
        expected_run = str(route_info.get("patrolRunDir", ""))
        try:
            current_run = CURRENT_PATROL_RUN_FILE.read_text().strip()
        except OSError:
            current_run = ""
        # Only finalize the directory allocated by this exact attempt.  A
        # duplicate-start rejection must never stop an already running patrol.
        if expected_run and current_run == expected_run:
            final_out, final_err, final_rc = shell_out(
                ["bash", "-lc", stop_patrol_command()],
                timeout=120,
            )
            failure_finalization = {
                "attempted": True,
                "rc": final_rc,
                "out": final_out,
                "err": final_err,
                "runDir": expected_run,
            }
            final_text = "\n".join(
                part
                for part in (final_err, final_out)
                if part
            )
            if final_text:
                err = "\n".join(
                    part
                    for part in (
                        err,
                        "START_FAILURE_EVIDENCE_FINALIZATION\n"
                        + final_text,
                    )
                    if part
                )
    if rc == 0:
        message = out or err or "rc=%s" % rc
    else:
        message = "\n".join(part for part in (err, out) if part) or "rc=%s" % rc
    return status, message, {
        "action": "start_patrol",
        "params": params,
        "route": route_info,
        "rc": rc,
        "out": out,
        "err": err,
        "failureFinalization": failure_finalization,
    }


def run_stop_patrol(params, execute_safe=False):
    if not execute_safe:
        return "success", "versioned-map stop_patrol dry-run accepted", {"action": "stop_patrol", "params": params, "dryRun": True}
    if localization_mode_from_params(params) == "map":
        service_result = call_runtime_trigger("/go2/patrol/stop", timeout=1.5)
        detail = {
            "action": "stop_patrol",
            "params": params,
            "runtime": service_result,
        }
        if not service_result.get("transportOk"):
            return "failed", service_result.get("message") or "runtime unavailable", detail
        status = "success" if service_result.get("success") else "failed"
        payload = service_result.get("payload") or {}
        return status, (
            payload.get("operatorMessage")
            or payload.get("reason")
            or service_result.get("message")
        ), detail
    if not legacy_patrol_enabled():
        return "rejected", "LEGACY_PATROL_DISABLED", {"action": "stop_patrol", "params": params}
    out, err, rc = shell_out(
        ["bash", "-lc", stop_patrol_command()],
        timeout=120,
    )
    status = "success" if rc == 0 else "failed"
    return status, out or err or "rc=%s" % rc, {"action": "stop_patrol", "params": params, "rc": rc, "out": out, "err": err}


def cmd_patrol_start_cli(args):
    params = {
        "fileName": args.route_name,
        "speed": args.speed,
        "loopMode": args.loop_mode,
        "localizationMode": args.localization_mode,
    }
    status, message, detail = run_start_patrol(
        params,
        execute_safe=True,
    )
    print(
        "PATROL_CLI_%s %s"
        % (
            "STARTED" if status == "success" else "START_FAILED",
            message,
        ),
        flush=True,
    )
    print(
        "PATROL_CLI_DETAIL "
        + json.dumps(detail, ensure_ascii=False, sort_keys=True),
        flush=True,
    )
    return 0 if status == "success" else 1


def cmd_patrol_stop_cli(args):
    del args
    status, message, detail = run_stop_patrol(
        {},
        execute_safe=True,
    )
    print(
        "PATROL_CLI_%s %s"
        % (
            "STOPPED" if status == "success" else "STOP_FAILED",
            message,
        ),
        flush=True,
    )
    print(
        "PATROL_CLI_DETAIL "
        + json.dumps(detail, ensure_ascii=False, sort_keys=True),
        flush=True,
    )
    return 0 if status == "success" else 1


def run_safe_command(action, params, execute_safe=False):
    if action in ("ping", "noop", "status"):
        return "success", "command accepted", {"action": action, "dryRun": not execute_safe}
    if action in START_PATROL_COMMANDS:
        return run_start_patrol(params, execute_safe=execute_safe)
    if action in STOP_PATROL_COMMANDS:
        return run_stop_patrol(params, execute_safe=execute_safe)
    if action in GOTO_COMMANDS:
        return "rejected", "goto/free navigation is not implemented in v1.5", {"action": action, "params": params}
    if action not in SAFE_COMMANDS:
        return "rejected", "unknown command action: %s" % action, {"action": action, "params": params}
    if not execute_safe:
        return "success", "safe command dry-run accepted: %s" % action, {"action": action, "params": params, "dryRun": True}

    mapping = {
        "start_base": start_base_command(),
        "stop_base": "bash %s/scripts/base_stop.sh >/dev/null 2>&1 || true; echo STOPPED" % WS,
    }
    cmd = mapping.get(action)
    if not cmd:
        return "rejected", "no local mapping for %s" % action, {"action": action, "params": params}
    out, err, rc = shell_out(["bash", "-lc", cmd], timeout=20)
    status = "success" if rc == 0 else "failed"
    return status, out or err or "rc=%s" % rc, {"action": action, "params": params, "rc": rc, "out": out, "err": err}


def post_command_result(args, cmd_id, status, message, detail=None):
    action = detail.get("action") if isinstance(detail, dict) else None
    payload = {
        "robotId": robot_id_arg(args.robot_id),
        "commandId": cmd_id,
        "status": status,
        "message": message,
        "time": now_local_text(),
        "reportedAt": now_text(),
        "result": {
            "command_id": cmd_id,
            "ok": status in ("success", "running"),
            "msg": message,
            "action": action,
            "status": status,
        },
    }
    if detail is not None:
        payload["detail"] = detail
    rc = post_json(args.result_endpoint, payload, dry_run=args.dry_run_results, timeout=args.post_timeout)
    if rc != 0 and not args.dry_run_results:
        dedupe = "command-result:%s:%s:%s" % (args.result_endpoint, cmd_id, status)
        return enqueue_outbox_job(
            "json",
            args.result_endpoint,
            payload=payload,
            timeout=args.post_timeout,
            dedupe_key=dedupe,
            reason="command result post failed rc=%s" % rc,
        )
    return rc


def load_seen_commands(path):
    if not path:
        return set()
    try:
        data = json.loads(Path(path).read_text())
        if isinstance(data, list):
            return set(str(item) for item in data)
        if (
            isinstance(data, dict)
            and data.get("schema") == COMMAND_LEDGER_SCHEMA
            and isinstance(data.get("entries"), list)
        ):
            return set(
                str(entry.get("commandId"))
                for entry in data["entries"]
                if isinstance(entry, dict) and entry.get("commandId") is not None
            )
        return set()
    except Exception:  # noqa: BLE001
        return set()


def atomic_write_json(path, payload):
    """Durably replace one JSON file without following a target symlink."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.is_symlink():
        raise RuntimeError("refusing symlink JSON target: %s" % target)
    temporary = target.parent / (
        ".%s.tmp.%s.%s" % (target.name, os.getpid(), uuid.uuid4().hex)
    )
    flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL
    if hasattr(os, "O_NOFOLLOW"):
        flags |= os.O_NOFOLLOW
    fd = os.open(str(temporary), flags, 0o600)
    stream = None
    try:
        stream = os.fdopen(fd, "w")
        fd = -1
        json.dump(payload, stream, ensure_ascii=False, indent=2, sort_keys=True)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
        stream.close()
        stream = None
        os.replace(str(temporary), str(target))
        directory_flags = os.O_RDONLY
        if hasattr(os, "O_DIRECTORY"):
            directory_flags |= os.O_DIRECTORY
        directory_fd = os.open(str(target.parent), directory_flags)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    finally:
        if stream is not None:
            stream.close()
        elif fd >= 0:
            os.close(fd)
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass


def save_seen_commands(path, seen):
    if not path:
        return True
    try:
        atomic_write_json(path, sorted(seen))
        return True
    except Exception as exc:  # noqa: BLE001
        print("SEEN_SAVE_ERROR", repr(exc), file=sys.stderr)
        return False


class CommandExecutionLedger(object):
    """Crash-safe exactly-once guard for cloud commands.

    A command is durably claimed before local dispatch.  If power is lost
    while it is executing, the next process reports an unknown interrupted
    outcome and never executes it a second time.  Completed but unreported
    outcomes are re-posted without re-dispatching the robot action.
    """

    def __init__(self, path, max_entries=COMMAND_LEDGER_MAX_ENTRIES):
        self.path = Path(path) if path else None
        self.max_entries = max(32, int(max_entries))
        self.entries = {}
        self.load_error = ""
        self._lock_fd = None
        self._load()

    @property
    def healthy(self):
        return (
            self.path is not None
            and not self.load_error
            and self._lock_fd is not None
        )

    def _load(self):
        if self.path is None:
            self.load_error = "COMMAND_LEDGER_PATH_REQUIRED"
            return
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            lock_path = Path(str(self.path) + ".lock")
            if lock_path.is_symlink():
                raise RuntimeError("refusing symlink command ledger lock")
            flags = os.O_RDWR | os.O_CREAT
            if hasattr(os, "O_NOFOLLOW"):
                flags |= os.O_NOFOLLOW
            self._lock_fd = os.open(str(lock_path), flags, 0o600)
            fcntl.flock(
                self._lock_fd,
                fcntl.LOCK_EX | fcntl.LOCK_NB,
            )
        except Exception as exc:  # noqa: BLE001
            if self._lock_fd is not None:
                os.close(self._lock_fd)
                self._lock_fd = None
            self.load_error = "COMMAND_LEDGER_LOCK_ERROR: %s" % exc
            print(self.load_error, file=sys.stderr, flush=True)
            return
        if not self.path.exists():
            return
        try:
            data = json.loads(self.path.read_text())
            if isinstance(data, list):
                # Migrate the deployed list of reported command IDs without
                # reopening any historical action for execution.
                for item in data:
                    cmd_id = str(item)
                    self.entries[cmd_id] = {
                        "commandId": cmd_id,
                        "state": "reported",
                        "legacy": True,
                    }
                return
            if not isinstance(data, dict) or data.get("schema") != COMMAND_LEDGER_SCHEMA:
                raise ValueError("unsupported command ledger schema")
            raw_entries = data.get("entries")
            if not isinstance(raw_entries, list):
                raise ValueError("command ledger entries must be a list")
            for entry in raw_entries:
                if not isinstance(entry, dict):
                    raise ValueError("command ledger entry must be an object")
                cmd_id = str(entry.get("commandId") or "").strip()
                if not cmd_id or entry.get("state") not in (
                    "claimed",
                    "completed",
                    "reported",
                ):
                    raise ValueError("invalid command ledger entry")
                self.entries[cmd_id] = dict(entry)
        except Exception as exc:  # noqa: BLE001
            self.load_error = "COMMAND_LEDGER_LOAD_ERROR: %s" % exc
            print(self.load_error, file=sys.stderr, flush=True)

    def close(self):
        if self._lock_fd is None:
            return
        try:
            fcntl.flock(self._lock_fd, fcntl.LOCK_UN)
        finally:
            os.close(self._lock_fd)
            self._lock_fd = None

    def _payload(self):
        return {
            "schema": COMMAND_LEDGER_SCHEMA,
            "updatedAt": now_text(),
            "entries": list(self.entries.values()),
        }

    def _prune(self):
        overflow = len(self.entries) - self.max_entries
        if overflow <= 0:
            return
        removable = [
            cmd_id
            for cmd_id, entry in self.entries.items()
            if entry.get("state") == "reported"
        ]
        for cmd_id in removable[:overflow]:
            self.entries.pop(cmd_id, None)
        if len(self.entries) > self.max_entries:
            raise RuntimeError("COMMAND_LEDGER_HAS_TOO_MANY_PENDING_ENTRIES")

    def _persist(self):
        if not self.healthy:
            raise RuntimeError(self.load_error or "COMMAND_LEDGER_UNAVAILABLE")
        self._prune()
        atomic_write_json(self.path, self._payload())

    def lookup(self, cmd_id, fingerprint):
        entry = self.entries.get(str(cmd_id))
        if entry is None:
            return None, ""
        recorded = str(entry.get("fingerprint") or "")
        if recorded and recorded != str(fingerprint):
            return entry, "COMMAND_ID_PAYLOAD_MISMATCH"
        return entry, ""

    def claim(self, cmd_id, action, fingerprint):
        if not self.healthy:
            return False, self.load_error or "COMMAND_LEDGER_UNAVAILABLE"
        cmd_id = str(cmd_id)
        if cmd_id in self.entries:
            return False, "COMMAND_ALREADY_CLAIMED"
        entry = {
            "commandId": cmd_id,
            "fingerprint": str(fingerprint),
            "action": str(action or ""),
            "state": "claimed",
            "claimedAt": now_text(),
        }
        self.entries[cmd_id] = entry
        try:
            self._persist()
        except Exception as exc:  # noqa: BLE001
            self.entries.pop(cmd_id, None)
            return False, "COMMAND_LEDGER_CLAIM_ERROR: %s" % exc
        return True, ""

    def complete(self, cmd_id, status, message, detail):
        entry = self.entries.get(str(cmd_id))
        if entry is None:
            return False, "COMMAND_LEDGER_ENTRY_MISSING"
        entry.update(
            {
                "state": "completed",
                "completedAt": now_text(),
                "status": str(status),
                "message": str(message),
                "detail": detail,
            }
        )
        try:
            self._persist()
        except Exception as exc:  # noqa: BLE001
            return False, "COMMAND_LEDGER_COMPLETE_ERROR: %s" % exc
        return True, ""

    def mark_reported(self, cmd_id):
        entry = self.entries.get(str(cmd_id))
        if entry is None:
            return False
        entry["state"] = "reported"
        entry["reportedAt"] = now_text()
        try:
            self._persist()
            return True
        except Exception as exc:  # noqa: BLE001
            print(
                "COMMAND_LEDGER_REPORT_ERROR",
                repr(exc),
                file=sys.stderr,
                flush=True,
            )
            return False


def handle_commands(
    args,
    commands,
    seen=None,
    received_at_epoch=None,
    ledger=None,
):
    if not isinstance(commands, list):
        return 0
    seen = seen if seen is not None else set()
    received_at_epoch = (
        float(received_at_epoch)
        if received_at_epoch is not None
        else time.time()
    )
    rc = 0
    for index, command in enumerate(commands):
        if not isinstance(command, dict):
            rc |= post_command_result(args, "invalid-%d" % index, "rejected", "command is not an object", {"raw": command})
            continue
        action = command_action(command)
        params = command_params(command)
        explicit_id = explicit_command_id(command)
        fingerprint = command_fingerprint(command)
        cmd_id = command_id(command, index)

        if ledger is not None:
            entry, lookup_error = ledger.lookup(cmd_id, fingerprint)
            if lookup_error:
                rc |= post_command_result(
                    args,
                    cmd_id,
                    "rejected",
                    lookup_error,
                    {
                        "action": action,
                        "commandFingerprint": fingerprint,
                        "recordedFingerprint": entry.get("fingerprint"),
                    },
                )
                continue
            if entry is not None:
                state = entry.get("state")
                if state == "reported":
                    print("COMMAND_SKIP_REPORTED", cmd_id)
                    continue
                if state == "claimed":
                    interrupted_detail = {
                        "action": entry.get("action") or action,
                        "commandFingerprint": fingerprint,
                        "ledgerRecovery": True,
                        "operatorAction": (
                            "verify physical/runtime state before issuing a new command"
                        ),
                    }
                    ledger.complete(
                        cmd_id,
                        "failed",
                        "COMMAND_EXECUTION_INTERRUPTED_OUTCOME_UNKNOWN",
                        interrupted_detail,
                    )
                    entry = ledger.entries[cmd_id]
                result_rc = post_command_result(
                    args,
                    cmd_id,
                    entry.get("status") or "failed",
                    entry.get("message")
                    or "COMMAND_EXECUTION_INTERRUPTED_OUTCOME_UNKNOWN",
                    entry.get("detail") or {"action": entry.get("action")},
                )
                rc |= result_rc
                if result_rc == 0:
                    ledger.mark_reported(cmd_id)
                continue

            claimed, claim_error = ledger.claim(cmd_id, action, fingerprint)
            if not claimed:
                rc |= post_command_result(
                    args,
                    cmd_id,
                    "rejected",
                    claim_error,
                    {
                        "action": action,
                        "commandFingerprint": fingerprint,
                        "safetyPolicy": "no local dispatch without a durable claim",
                    },
                )
                continue

            if explicit_id is None and action in STATE_CHANGING_COMMANDS:
                status = "rejected"
                message = "COMMAND_ID_REQUIRED_FOR_STATE_CHANGE"
                detail = {
                    "action": action,
                    "params": params,
                    "commandFingerprint": fingerprint,
                    "safetyPolicy": "state-changing commands require a stable platform ID",
                }
                ledger.complete(cmd_id, status, message, detail)
                result_rc = post_command_result(
                    args,
                    cmd_id,
                    status,
                    message,
                    detail,
                )
                rc |= result_rc
                if result_rc == 0:
                    ledger.mark_reported(cmd_id)
                continue
        elif cmd_id in seen:
            print("COMMAND_SKIP_SEEN", cmd_id)
            continue

        dispatch_started = time.monotonic()
        dispatch_started_epoch = time.time()
        status, message, detail = run_safe_command(action, params, execute_safe=args.execute_safe)
        dispatch_completed_epoch = time.time()
        dispatch_elapsed_ms = int(
            max(0.0, time.monotonic() - dispatch_started) * 1000
        )
        issued_at_epoch = command_issued_at_epoch(command)
        if isinstance(detail, dict):
            detail = dict(detail)
        else:
            detail = {"commandDetail": detail}
        detail["timing"] = {
            "schema": "go2.command_timing.v1",
            "platformIssuedAtEpoch": issued_at_epoch,
            "receivedAtEpoch": received_at_epoch,
            "dispatchStartedAtEpoch": dispatch_started_epoch,
            "dispatchCompletedAtEpoch": dispatch_completed_epoch,
            "platformToRobotReceiveMs": (
                round((received_at_epoch - issued_at_epoch) * 1000.0, 1)
                if issued_at_epoch is not None
                else None
            ),
            "queueDelayMs": round(
                max(0.0, dispatch_started_epoch - received_at_epoch) * 1000.0,
                1,
            ),
            "dispatchElapsedMs": dispatch_elapsed_ms,
            "clockBasis": "wall_clock_requires_ntp_for_cross_host_durations",
        }
        print("COMMAND", cmd_id, action or "<missing>", status, message)
        if ledger is not None:
            persisted, persist_error = ledger.complete(
                cmd_id,
                status,
                message,
                detail,
            )
            if not persisted:
                detail["ledgerPersistError"] = persist_error
                print(persist_error, file=sys.stderr, flush=True)
        result_rc = post_command_result(
            args,
            cmd_id,
            status,
            message,
            detail,
        )
        rc |= result_rc
        if ledger is not None:
            if result_rc == 0:
                ledger.mark_reported(cmd_id)
            continue
        # Whether this command was reported successfully must not depend on
        # an earlier command in the same poll cycle.  Otherwise one failed
        # result post causes later successful commands to remain unseen and
        # they may be executed again during the next poll.
        if result_rc == 0:
            seen.add(cmd_id)
    return rc


def cmd_heartbeat_once(args):
    return post_json(args.endpoint, heartbeat_payload(args), dry_run=args.dry_run, timeout=args.post_timeout)


def cmd_heartbeat_loop(args):
    while True:
        if not loop_wall_time_ready("HEARTBEAT_LOOP", sleep_sec=args.interval):
            continue
        rc = cmd_heartbeat_once(args)
        if args.once_on_error and rc != 0:
            return rc
        time.sleep(args.interval)


def cmd_asset_manifest(args):
    payload = asset_manifest(robot_id_arg(args.robot_id), limit=args.limit)
    if args.endpoint:
        return post_json(args.endpoint, payload, dry_run=args.dry_run, timeout=args.post_timeout)
    print(json.dumps(payload, ensure_ascii=False, sort_keys=True, indent=2))
    return 0


def cmd_plan_fetch(args):
    rc, _, _, _ = get_json_capture(args.endpoint, dry_run=args.dry_run, timeout=args.post_timeout)
    return rc


def cmd_command_result(args):
    payload = {
        "robotId": robot_id_arg(args.robot_id),
        "commandId": args.command_id,
        "status": args.status,
        "message": args.message,
        "time": now_local_text(),
        "reportedAt": now_text(),
        "result": {
            "command_id": args.command_id,
            "ok": args.status in ("success", "running"),
            "msg": args.message,
            "action": "console-test",
            "status": args.status,
        },
    }
    if args.detail_json:
        payload["detail"] = json.loads(args.detail_json)
    rc = post_json(args.endpoint, payload, dry_run=args.dry_run, timeout=args.post_timeout)
    if rc != 0 and not args.dry_run:
        dedupe = "command-result:%s:%s:%s" % (args.endpoint, args.command_id, args.status)
        return enqueue_outbox_job(
            "json",
            args.endpoint,
            payload=payload,
            timeout=args.post_timeout,
            dedupe_key=dedupe,
            reason="manual command result post failed rc=%s" % rc,
        )
    return rc


def cmd_command_poll_once(
    args,
    seen=None,
    heartbeat=None,
    poll_state=None,
    ledger=None,
):
    request_payload = heartbeat if heartbeat is not None else heartbeat_payload(args)
    rc, _, _, data = post_json_capture(
        args.heartbeat_endpoint,
        request_payload,
        dry_run=False,
        timeout=args.post_timeout,
    )
    if poll_state is not None:
        poll_state["transportOk"] = rc == 0
        poll_state["receivedAtEpoch"] = time.time()
    if rc != 0:
        return rc
    commands = data.get("commands", []) if isinstance(data, dict) else []
    print("COMMANDS_COUNT", len(commands) if isinstance(commands, list) else 0)
    owned_ledger = None
    if ledger is None and bool(getattr(args, "execute_safe", False)):
        owned_ledger = CommandExecutionLedger(
            getattr(args, "seen_file", None)
        )
        ledger = owned_ledger
    try:
        return handle_commands(
            args,
            commands,
            seen=seen,
            received_at_epoch=(poll_state or {}).get("receivedAtEpoch"),
            ledger=ledger,
        )
    finally:
        if owned_ledger is not None:
            owned_ledger.close()


def cmd_command_loop(args):
    cycle = 0
    rc = 0
    ledger = CommandExecutionLedger(args.seen_file)
    seen = set() if ledger.healthy else load_seen_commands(args.seen_file)
    interval = max(0.1, float(args.interval))
    max_backoff = max(interval, float(args.max_backoff))
    telemetry_cache = CommandTelemetryCache(
        args,
        refresh_interval=args.telemetry_refresh_interval,
    )
    runtime_client = WarmRuntimeClient()
    consecutive_failures = 0
    try:
        # Spawn telemetry first.  The worker must never inherit the command
        # process's long-lived DDS participant, even on a platform whose
        # multiprocessing default is fork.
        telemetry_cache.start()
        runtime_client.start()
        _set_warm_runtime_client(runtime_client)
        while args.cycles <= 0 or cycle < args.cycles:
            if args.run_file and not Path(args.run_file).exists():
                print("COMMAND_LOOP_STOP_FILE_MISSING %s" % args.run_file, flush=True)
                break
            if not loop_wall_time_ready(
                "COMMAND_LOOP",
                sleep_sec=max(1.0, interval),
            ):
                continue
            poll_started = time.monotonic()
            poll_state = {}
            poll_rc = cmd_command_poll_once(
                args,
                seen=seen,
                heartbeat=telemetry_cache.payload_for_poll(cycle + 1),
                poll_state=poll_state,
                ledger=ledger,
            )
            rc |= poll_rc
            if poll_state.get("transportOk"):
                consecutive_failures = 0
            else:
                consecutive_failures += 1
            drain_jobs = int(getattr(args, "drain_outbox_jobs", 0) or 0)
            if drain_jobs > 0:
                drain_outbox_once(max_jobs=drain_jobs)
            runtime_client.maintain()
            cycle += 1
            if args.cycles > 0 and cycle >= args.cycles:
                break
            target_period = command_poll_delay(
                interval,
                consecutive_failures,
                max_backoff,
            )
            elapsed = time.monotonic() - poll_started
            sleep_sec = max(0.0, target_period - elapsed)
            print(
                "COMMAND_POLL_TIMING cycle=%s elapsed_ms=%s next_ms=%s failures=%s"
                % (
                    cycle,
                    int(elapsed * 1000),
                    int(sleep_sec * 1000),
                    consecutive_failures,
                ),
                flush=True,
            )
            if sleep_sec > 0:
                time.sleep(sleep_sec)
        return rc
    finally:
        _set_warm_runtime_client(None)
        runtime_client.close()
        telemetry_cache.close()
        ledger.close()


def cmd_video_segment(args):
    if not wait_for_valid_wall_time(timeout=float(os.environ.get("GO2_TIME_WAIT_TIMEOUT", "180"))):
        return 75
    script = Path(WS) / "scripts/z1pro_upload_segment.sh"
    if not script.exists():
        print("missing script: %s" % script, file=sys.stderr)
        return 1
    env = os.environ.copy()
    env["GO2_ROBOT_ID"] = robot_id_arg(args.robot_id)
    env["GO2_BACKEND_BASE"] = backend_base()
    env["Z1PRO_UPLOAD"] = "1" if args.upload else "0"
    cmd = [str(script), str(args.seconds)]
    timeout_sec = int(args.seconds) + int(os.environ.get("Z1PRO_SEGMENT_TIMEOUT_MARGIN", "60"))
    try:
        run = subprocess.run(cmd, env=env, timeout=timeout_sec)
        return run.returncode
    except subprocess.TimeoutExpired:
        print("VIDEO_SEGMENT_TIMEOUT seconds=%s timeout=%s" % (args.seconds, timeout_sec), file=sys.stderr, flush=True)
        subprocess.call(["pkill", "-TERM", "-f", "[g]st-launch-1.0.*rtsp://192.168.144.108"])
        time.sleep(2)
        subprocess.call(["pkill", "-KILL", "-f", "[g]st-launch-1.0.*rtsp://192.168.144.108"])
        return 124


def cmd_video_loop(args):
    cycle = 0
    final_rc = 0
    managed_service_loop = bool(args.run_file) and Path(args.run_file).absolute() == SERVICE_VIDEO_RUN_FILE.absolute()
    idle_sleep = max(0.5, float(os.environ.get("GO2_VIDEO_IDLE_SLEEP", "2.0")))
    patrol_grace = max(0.0, float(os.environ.get("GO2_VIDEO_PATROL_GRACE", "10.0")))
    idle_announced = False
    while args.cycles <= 0 or cycle < args.cycles:
        if args.run_file and not Path(args.run_file).exists():
            print("VIDEO_LOOP_STOP_FILE_MISSING %s" % args.run_file, flush=True)
            break
        if managed_service_loop and not PATROL_VIDEO_ACTIVE_FILE.exists():
            if not idle_announced:
                print("VIDEO_LOOP_IDLE waiting_for_patrol %s" % PATROL_VIDEO_ACTIVE_FILE, flush=True)
                idle_announced = True
            if args.cycles > 0:
                cycle += 1
            time.sleep(idle_sleep)
            continue
        idle_announced = False
        print("VIDEO_LOOP_CYCLE %d seconds=%s upload=%s" % (cycle + 1, args.seconds, args.upload), flush=True)
        rc = cmd_video_segment(args)
        if rc != 0:
            final_rc |= rc
            print("VIDEO_LOOP_SEGMENT_FAILED rc=%s" % rc, flush=True)
            time.sleep(args.error_sleep)
        else:
            if args.max_jobs > 0:
                drain_outbox_once(max_jobs=args.max_jobs)
            time.sleep(args.interval)
        if managed_service_loop and PATROL_VIDEO_ACTIVE_FILE.exists():
            try:
                active_age = time.time() - PATROL_VIDEO_ACTIVE_FILE.stat().st_mtime
                if active_age >= patrol_grace and not patrol_control_running():
                    PATROL_VIDEO_ACTIVE_FILE.unlink()
                    print("VIDEO_LOOP_PATROL_FINISHED idle_after_current_segment", flush=True)
            except OSError:
                pass
        cycle += 1
    return final_rc


def upload_patrol_assets(args, cycle_index=0):
    rid = robot_id_arg(args.robot_id)
    dry_run = not args.upload
    rc = 0
    if args.heartbeat:
        rc |= post_json(args.heartbeat_endpoint, heartbeat_payload(args), dry_run=dry_run, timeout=args.post_timeout)
    if args.route:
        rc |= upload_asset(resolve_route(args.route), "route", rid, dry_run=dry_run, endpoint=args.route_endpoint, timeout=args.file_timeout, patrol_id=args.patrol_id)
    if args.pcd:
        rc |= upload_asset(resolve_pcd(args.pcd), "pcd", rid, dry_run=dry_run, endpoint=args.pcd_endpoint, timeout=args.file_timeout, patrol_id=args.patrol_id)
    if args.video:
        media = resolve_media(args.video, cycle_index=cycle_index)
        kind = "image" if media and media.suffix.lower() in (".jpg", ".jpeg") else "video"
        rc |= upload_asset(media, kind, rid, dry_run=dry_run, endpoint=args.video_endpoint, timeout=args.file_timeout, patrol_id=args.patrol_id)
    return rc


def cmd_upload_once(args):
    return upload_patrol_assets(args, cycle_index=0)


def cmd_patrol_loop(args):
    cycle = 0
    final_rc = 0
    while args.cycles <= 0 or cycle < args.cycles:
        if args.run_file and not Path(args.run_file).exists():
            print("LOOP_STOP_FILE_MISSING %s" % args.run_file, flush=True)
            break
        if not loop_wall_time_ready("PATROL_LOOP", sleep_sec=args.interval):
            continue
        drain_outbox_once(max_jobs=5)
        print("LOOP_CYCLE %d upload=%s route=%s pcd=%s video=%s" % (cycle + 1, bool(args.upload), args.route or "-", args.pcd or "-", args.video or "-"), flush=True)
        final_rc |= upload_patrol_assets(args, cycle_index=cycle)
        cycle += 1
        if args.cycles > 0 and cycle >= args.cycles:
            break
        time.sleep(args.interval)
    return final_rc


def cmd_outbox_once(args):
    return drain_outbox_once(max_jobs=args.max_jobs)


def cmd_outbox_loop(args):
    while True:
        if args.run_file and not Path(args.run_file).exists():
            print("OUTBOX_LOOP_STOP_FILE_MISSING %s" % args.run_file, flush=True)
            break
        if not loop_wall_time_ready("OUTBOX_LOOP", sleep_sec=args.interval):
            continue
        drain_outbox_once(max_jobs=args.max_jobs)
        time.sleep(args.interval)
    return 0


def add_patrol_upload_args(parser):
    parser.add_argument("--route", default="", help="route name such as xiaoqu1, or an absolute CSV path")
    parser.add_argument("--pcd", default="", help="PCD name such as xiaoqu1, or an absolute PCD path")
    parser.add_argument("--video", default="", help="latest, cycle, file name, or absolute media path")
    parser.add_argument("--patrol-id", default="")
    parser.add_argument("--upload", action="store_true", help="actually POST files; default is dry-run")
    parser.add_argument("--heartbeat", action="store_true", default=True)
    parser.add_argument("--no-heartbeat", dest="heartbeat", action="store_false")
    parser.add_argument("--heartbeat-endpoint", default="/robot/heartbeat")
    parser.add_argument("--route-endpoint", default=os.environ.get("GO2_ROUTE_UPLOAD_ENDPOINT", DEFAULT_ASSET_ENDPOINT))
    parser.add_argument("--pcd-endpoint", default=os.environ.get("GO2_PCD_UPLOAD_ENDPOINT", DEFAULT_ASSET_ENDPOINT))
    parser.add_argument("--video-endpoint", default=os.environ.get("GO2_VIDEO_UPLOAD_ENDPOINT", DEFAULT_VIDEO_ENDPOINT))
    parser.add_argument("--ros-timeout", type=float, default=1.5)
    parser.add_argument("--post-timeout", type=float, default=12.0)
    parser.add_argument("--file-timeout", type=float, default=240.0)


def add_command_poll_args(parser):
    parser.add_argument("--heartbeat-endpoint", default="/robot/heartbeat")
    parser.add_argument("--result-endpoint", default="/robot/command/result")
    parser.add_argument("--ros-timeout", type=float, default=1.5)
    parser.add_argument("--post-timeout", type=float, default=12.0)
    parser.add_argument("--execute-safe", action="store_true")
    parser.add_argument("--dry-run-results", action="store_true")
    parser.add_argument("--seen-file", default="/tmp/go2_saas_seen_commands.json")


def build_parser():
    parser = argparse.ArgumentParser(description="Go2 SaaS adapter")
    parser.add_argument("--robot-id", default=None)
    sub = parser.add_subparsers(dest="cmd")
    sub.required = True

    heartbeat = sub.add_parser("heartbeat-once")
    heartbeat.add_argument("--endpoint", default="/robot/heartbeat")
    heartbeat.add_argument("--dry-run", action="store_true")
    heartbeat.add_argument("--ros-timeout", type=float, default=1.5)
    heartbeat.add_argument("--post-timeout", type=float, default=12.0)
    heartbeat.set_defaults(func=cmd_heartbeat_once)

    loop = sub.add_parser("heartbeat-loop")
    loop.add_argument("--endpoint", default="/robot/heartbeat")
    loop.add_argument("--dry-run", action="store_true")
    loop.add_argument("--interval", type=float, default=5.0)
    loop.add_argument("--ros-timeout", type=float, default=1.5)
    loop.add_argument("--post-timeout", type=float, default=12.0)
    loop.add_argument("--once-on-error", action="store_true")
    loop.set_defaults(func=cmd_heartbeat_loop)

    manifest = sub.add_parser("asset-manifest")
    manifest.add_argument("--limit", type=int, default=8)
    manifest.add_argument("--endpoint", default="")
    manifest.add_argument("--dry-run", action="store_true")
    manifest.add_argument("--post-timeout", type=float, default=20.0)
    manifest.set_defaults(func=cmd_asset_manifest)

    plan = sub.add_parser("plan-fetch")
    plan.add_argument("--endpoint", default=DEFAULT_PLAN_ENDPOINT)
    plan.add_argument("--dry-run", action="store_true")
    plan.add_argument("--post-timeout", type=float, default=20.0)
    plan.set_defaults(func=cmd_plan_fetch)

    result = sub.add_parser("command-result")
    result.add_argument("--endpoint", default="/robot/command/result")
    result.add_argument("--command-id", required=True)
    result.add_argument("--status", choices=("success", "failed", "running", "rejected"), required=True)
    result.add_argument("--message", default="")
    result.add_argument("--detail-json", default="")
    result.add_argument("--dry-run", action="store_true")
    result.add_argument("--post-timeout", type=float, default=12.0)
    result.set_defaults(func=cmd_command_result)

    command_once = sub.add_parser("command-poll-once")
    add_command_poll_args(command_once)
    command_once.set_defaults(func=cmd_command_poll_once)

    command_loop = sub.add_parser("command-loop")
    add_command_poll_args(command_loop)
    command_loop.add_argument("--interval", type=float, default=0.25)
    command_loop.add_argument(
        "--telemetry-refresh-interval",
        type=float,
        default=5.0,
        help="seconds between heavy ROS/process/network telemetry snapshots",
    )
    command_loop.add_argument(
        "--max-backoff",
        type=float,
        default=10.0,
        help="maximum command-poll interval after network failures",
    )
    command_loop.add_argument("--cycles", type=int, default=0, help="0 means run forever")
    command_loop.add_argument("--run-file", default="")
    command_loop.add_argument("--drain-outbox-jobs", type=int, default=0)
    command_loop.set_defaults(func=cmd_command_loop)

    patrol_start = sub.add_parser("patrol-start")
    patrol_start.add_argument("--route-name", required=True)
    patrol_start.add_argument("--speed", type=float, default=0.50)
    patrol_start.add_argument(
        "--loop-mode",
        choices=("once", "pingpong"),
        default="once",
    )
    patrol_start.add_argument(
        "--localization-mode",
        choices=("map", "manual_anchor", "pcd"),
        default="map",
    )
    patrol_start.set_defaults(func=cmd_patrol_start_cli)

    patrol_stop = sub.add_parser("patrol-stop")
    patrol_stop.set_defaults(func=cmd_patrol_stop_cli)

    outbox_once = sub.add_parser("outbox-once")
    outbox_once.add_argument("--max-jobs", type=int, default=20)
    outbox_once.set_defaults(func=cmd_outbox_once)

    outbox_loop = sub.add_parser("outbox-loop")
    outbox_loop.add_argument("--interval", type=float, default=5.0)
    outbox_loop.add_argument("--max-jobs", type=int, default=20)
    outbox_loop.add_argument("--run-file", default="")
    outbox_loop.set_defaults(func=cmd_outbox_loop)

    video = sub.add_parser("video-segment")
    video.add_argument("--seconds", type=int, default=20)
    video.add_argument("--upload", action="store_true")
    video.set_defaults(func=cmd_video_segment)

    video_loop = sub.add_parser("video-loop")
    video_loop.add_argument("--seconds", type=int, default=20)
    video_loop.add_argument("--upload", action="store_true")
    video_loop.add_argument("--interval", type=float, default=1.0)
    video_loop.add_argument("--error-sleep", type=float, default=5.0)
    video_loop.add_argument("--cycles", type=int, default=0, help="0 means run forever")
    video_loop.add_argument("--run-file", default="")
    video_loop.add_argument("--max-jobs", type=int, default=0)
    video_loop.set_defaults(func=cmd_video_loop)

    upload_once = sub.add_parser("upload-once")
    add_patrol_upload_args(upload_once)
    upload_once.set_defaults(func=cmd_upload_once)

    patrol_loop = sub.add_parser("patrol-loop")
    add_patrol_upload_args(patrol_loop)
    patrol_loop.add_argument("--interval", type=float, default=20.0)
    patrol_loop.add_argument("--cycles", type=int, default=0, help="0 means run forever")
    patrol_loop.add_argument("--run-file", default="", help="optional sentinel file; loop exits when it disappears")
    patrol_loop.set_defaults(func=cmd_patrol_loop)
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
