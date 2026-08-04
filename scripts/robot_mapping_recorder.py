#!/usr/bin/env python3
"""Persistent robot-side rosbag recorder and forensic capture receipt.

The mapping computer may disappear at any time.  A systemd user service owns
this process on the robot, so SSH is only a control and transfer channel.  The
recorder writes enough structured evidence to diagnose a field run without
depending on volatile journald output.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import shutil
import signal
import socket
import sqlite3
import subprocess
import sys
import tempfile
import time
import traceback
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Sequence


STATE_SCHEMA = "go2.robot_capture_state.v1"
RECEIPT_SCHEMA = "go2.robot_capture_control.v1"
SEAL_SCHEMA = "go2.robot_capture_seal.v1"
SESSION_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
TOPICS = (
    "/mapping/livox/lidar",
    "/mapping/livox/imu",
    "/mapping/acquisition_pass",
    "/Odometry",
    "/cloud_registered",
    "/tf",
    "/tf_static",
)
REQUIRED_TYPES = {
    "/mapping/livox/lidar": "sensor_msgs/msg/PointCloud2",
    "/mapping/livox/imu": "sensor_msgs/msg/Imu",
    "/mapping/acquisition_pass": "std_msgs/msg/String",
    "/Odometry": "nav_msgs/msg/Odometry",
}
MAXIMUM_HEALTHY_GAP_S = {
    "/mapping/livox/lidar": 1.0,
    "/mapping/livox/imu": 0.25,
    "/mapping/acquisition_pass": 1.0,
    "/Odometry": 1.0,
}


class RecorderError(RuntimeError):
    pass


def _canonical(value: Mapping[str, Any]) -> bytes:
    return json.dumps(
        value, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _atomic_json(path: Path, value: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(prefix=".%s." % path.name, dir=str(path.parent))
    temporary_path = Path(temporary)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            json.dump(value, stream, ensure_ascii=False, sort_keys=True, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(str(temporary_path), str(path))
    finally:
        if temporary_path.exists():
            temporary_path.unlink()


def _append_event(path: Path, stage: str, state: str, **details: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    record = {
        "schema": "go2.robot_capture_event.v1",
        "wallTime": time.time(),
        "monotonicTime": time.monotonic(),
        "stage": stage,
        "state": state,
        "details": details,
    }
    with path.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")
        stream.flush()
        os.fsync(stream.fileno())


def _session(value: str) -> str:
    value = str(value).strip()
    if not SESSION_ID.fullmatch(value):
        raise RecorderError("invalid capture session id")
    return value


def _capture_root() -> Path:
    value = os.environ.get("GO2_MAPPING_CAPTURE_ROOT", "/data/go2/mapping-captures")
    root = Path(value)
    if not root.is_absolute() or root == Path("/") or root.is_symlink():
        raise RecorderError("GO2_MAPPING_CAPTURE_ROOT is unsafe")
    root.mkdir(parents=True, exist_ok=True)
    return root.resolve()


def _session_root(session_id: str) -> Path:
    return _capture_root() / _session(session_id)


def _state_path(session_id: str) -> Path:
    return _session_root(session_id) / "state.json"


def _read_state(session_id: str) -> Dict[str, Any]:
    path = _state_path(session_id)
    if path.is_symlink() or not path.is_file():
        return {
            "schema": STATE_SCHEMA,
            "sessionId": session_id,
            "state": "absent",
            "updatedAt": time.time(),
        }
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise RecorderError("invalid robot capture state: %s" % exc)
    if not isinstance(value, dict) or value.get("schema") != STATE_SCHEMA:
        raise RecorderError("unsupported robot capture state")
    return value


def _write_state(session_id: str, state: str, **details: Any) -> Dict[str, Any]:
    previous = _read_state(session_id)
    created_at = previous.get("createdAt", time.time())
    value = {
        "schema": STATE_SCHEMA,
        "sessionId": session_id,
        "state": state,
        "createdAt": created_at,
        "updatedAt": time.time(),
        **details,
    }
    _atomic_json(_state_path(session_id), value)
    return value


def _directory_bytes(root: Path) -> int:
    total = 0
    if not root.exists():
        return 0
    for path in root.rglob("*"):
        if path.is_file() and not path.is_symlink():
            total += path.stat().st_size
    return total


def _network_counters() -> Dict[str, Dict[str, int]]:
    counters: Dict[str, Dict[str, int]] = {}
    try:
        rows = Path("/proc/net/dev").read_text(encoding="utf-8").splitlines()[2:]
        for row in rows:
            name, raw = row.split(":", 1)
            values = raw.split()
            counters[name.strip()] = {
                "rxBytes": int(values[0]),
                "rxDropped": int(values[3]),
                "txBytes": int(values[8]),
                "txDropped": int(values[11]),
            }
    except (OSError, ValueError, IndexError):
        return {}
    return counters


def _system_metrics(bag_root: Path) -> Dict[str, Any]:
    usage = shutil.disk_usage(str(_capture_root()))
    load = os.getloadavg() if hasattr(os, "getloadavg") else (0.0, 0.0, 0.0)
    return {
        "schema": "go2.robot_capture_system_metrics.v1",
        "wallTime": time.time(),
        "monotonicTime": time.monotonic(),
        "hostname": socket.gethostname(),
        "loadAverage": [round(value, 4) for value in load],
        "disk": {
            "totalBytes": usage.total,
            "usedBytes": usage.used,
            "freeBytes": usage.free,
        },
        "captureBytes": _directory_bytes(bag_root),
        "network": _network_counters(),
    }


def _run_text(command: Sequence[str], timeout_s: float = 8.0) -> Dict[str, Any]:
    started = time.time()
    try:
        completed = subprocess.run(
            list(command),
            check=False,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=timeout_s,
        )
        return {
            "command": list(command),
            "returnCode": completed.returncode,
            "stdout": completed.stdout[-20000:],
            "stderr": completed.stderr[-20000:],
            "startedAt": started,
            "completedAt": time.time(),
        }
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {
            "command": list(command),
            "returnCode": None,
            "stdout": "",
            "stderr": str(exc),
            "startedAt": started,
            "completedAt": time.time(),
        }


def _topic_snapshot(ros2: str) -> Dict[str, Any]:
    return {
        "schema": "go2.robot_capture_topic_snapshot.v1",
        "capturedAt": time.time(),
        "topics": {
            topic: {
                "type": _run_text([ros2, "topic", "type", topic], 5.0),
                "info": _run_text([ros2, "topic", "info", "--verbose", topic], 8.0),
            }
            for topic in TOPICS
        },
    }


def _required_type_gate(ros2: str) -> Dict[str, Any]:
    """Capture only the mandatory type gate before starting rosbag.

    Verbose discovery and host diagnostics are intentionally captured after
    rosbag starts: an unavailable optional /tf topic or a slow ros2 doctor
    must never create a blind interval at the beginning of a field walk.
    """
    return {
        "schema": "go2.robot_capture_topic_type_gate.v1",
        "capturedAt": time.time(),
        "topics": {
            topic: {"type": _run_text([ros2, "topic", "type", topic], 5.0)}
            for topic in REQUIRED_TYPES
        },
    }


def _host_snapshot(ros2: str, phase: str) -> Dict[str, Any]:
    commands = {
        "timedatectl": [
            "timedatectl",
            "show",
            "--property=NTPSynchronized",
            "--property=TimeUSec",
            "--property=Timezone",
        ],
        "chronyTracking": ["chronyc", "tracking"],
        "kernel": ["uname", "-a"],
        "disk": ["df", "-B1", str(_capture_root())],
        "networkLinks": ["ip", "-s", "link"],
        "mappingService": [
            "systemctl",
            "--user",
            "status",
            "--no-pager",
            "go2-mapping-capture.service",
        ],
        "rosDoctor": [ros2, "doctor", "--report"],
    }
    return {
        "schema": "go2.robot_capture_host_snapshot.v1",
        "phase": phase,
        "capturedAt": time.time(),
        "monotonicTime": time.monotonic(),
        "identity": {
            "hostname": socket.gethostname(),
            "siteId": os.environ.get("GO2_SITE_ID"),
            "robotId": os.environ.get("GO2_ROBOT_ID"),
            "sensorId": os.environ.get("GO2_LIDAR_SENSOR_ID"),
            "rosDistro": os.environ.get("ROS_DISTRO"),
            "rmwImplementation": os.environ.get("RMW_IMPLEMENTATION"),
            "rosDomainId": os.environ.get("ROS_DOMAIN_ID"),
        },
        "commands": {
            name: _run_text(command, 30.0 if name == "rosDoctor" else 10.0)
            for name, command in commands.items()
        },
    }


def _validate_topic_types(snapshot: Mapping[str, Any]) -> None:
    topics = snapshot.get("topics", {})
    mismatches = {}
    for topic, expected in REQUIRED_TYPES.items():
        record = topics.get(topic, {}).get("type", {})
        actual = str(record.get("stdout", "")).strip().splitlines()
        actual_type = actual[0] if actual else ""
        if record.get("returnCode") != 0 or actual_type != expected:
            mismatches[topic] = {"expected": expected, "actual": actual_type or "missing"}
    if mismatches:
        raise RecorderError("robot recording topic contract mismatch: %s" % mismatches)


def _percentile(values: Sequence[float], fraction: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    index = max(0, min(len(ordered) - 1, int(math.ceil(fraction * len(ordered))) - 1))
    return float(ordered[index])


def _bag_sqlite_diagnostics(bag_root: Path) -> Dict[str, Any]:
    databases = sorted(bag_root.glob("*.db3"))
    if not databases:
        raise RecorderError("robot rosbag has no sqlite3 storage files")
    totals: Dict[str, Dict[str, Any]] = {}
    monitored_timestamps: Dict[str, list[int]] = {
        topic: [] for topic in MAXIMUM_HEALTHY_GAP_S
    }
    database_rows = []
    for database in databases:
        connection = sqlite3.connect("file:%s?mode=ro" % database, uri=True)
        try:
            topic_ids = {
                int(row[0]): {"name": str(row[1]), "type": str(row[2])}
                for row in connection.execute("SELECT id, name, type FROM topics")
            }
            per_database = {}
            for topic_id, topic in topic_ids.items():
                count, minimum, maximum = connection.execute(
                    "SELECT COUNT(*), MIN(timestamp), MAX(timestamp) "
                    "FROM messages WHERE topic_id = ?",
                    (topic_id,),
                ).fetchone()
                count = int(count)
                per_database[topic["name"]] = count
                aggregate = totals.setdefault(
                    topic["name"],
                    {
                        "type": topic["type"],
                        "messageCount": 0,
                        "firstTimestampNs": None,
                        "lastTimestampNs": None,
                    },
                )
                aggregate["messageCount"] += count
                if count:
                    aggregate["firstTimestampNs"] = (
                        int(minimum)
                        if aggregate["firstTimestampNs"] is None
                        else min(int(minimum), aggregate["firstTimestampNs"])
                    )
                    aggregate["lastTimestampNs"] = (
                        int(maximum)
                        if aggregate["lastTimestampNs"] is None
                        else max(int(maximum), aggregate["lastTimestampNs"])
                    )
                if topic["name"] in monitored_timestamps:
                    monitored_timestamps[topic["name"]].extend(
                        int(row[0])
                        for row in connection.execute(
                            "SELECT timestamp FROM messages "
                            "WHERE topic_id = ? ORDER BY timestamp",
                            (topic_id,),
                        )
                    )
            database_rows.append(
                {
                    "path": database.name,
                    "size": database.stat().st_size,
                    "messageCounts": per_database,
                }
            )
        finally:
            connection.close()

    health_failures = []
    for topic, aggregate in totals.items():
        first = aggregate["firstTimestampNs"]
        last = aggregate["lastTimestampNs"]
        duration = max(0.0, (last - first) / 1e9) if first is not None else 0.0
        aggregate["durationS"] = round(duration, 6)
        aggregate["meanHz"] = round(
            (aggregate["messageCount"] - 1) / duration
            if duration > 0.0 and aggregate["messageCount"] > 1
            else 0.0,
            6,
        )
    for topic, maximum_gap in MAXIMUM_HEALTHY_GAP_S.items():
        timestamps = sorted(monitored_timestamps[topic])
        gaps = [
            (right - left) / 1e9 for left, right in zip(timestamps[:-1], timestamps[1:])
        ]
        record = totals.setdefault(
            topic,
            {
                "type": REQUIRED_TYPES[topic],
                "messageCount": 0,
                "firstTimestampNs": None,
                "lastTimestampNs": None,
                "durationS": 0.0,
                "meanHz": 0.0,
            },
        )
        record["maximumGapS"] = round(max(gaps) if gaps else 0.0, 6)
        record["p95GapS"] = round(_percentile(gaps, 0.95), 6)
        record["gapCountOverLimit"] = sum(value > maximum_gap for value in gaps)
        record["maximumHealthyGapS"] = maximum_gap
        if record["messageCount"] < 1:
            health_failures.append("MISSING_%s" % topic.strip("/").replace("/", "_").upper())
        elif record["gapCountOverLimit"]:
            health_failures.append("GAP_%s" % topic.strip("/").replace("/", "_").upper())
    return {
        "schema": "go2.robot_capture_bag_diagnostics.v1",
        "storage": "sqlite3",
        "databases": database_rows,
        "topics": dict(sorted(totals.items())),
        "health": {"passed": not health_failures, "failureCodes": health_failures},
    }


def _regular_files(root: Path, excluded: Iterable[Path] = ()) -> list[Path]:
    excluded_resolved = {path.resolve() for path in excluded}
    files = []
    for path in sorted(root.rglob("*")):
        if path.is_symlink():
            raise RecorderError("capture contains a symlink: %s" % path)
        if path.is_file() and path.resolve() not in excluded_resolved:
            files.append(path)
        elif not path.is_file() and not path.is_dir():
            raise RecorderError("capture contains a special file: %s" % path)
    return files


def _file_records(root: Path, excluded: Iterable[Path] = ()) -> list[Dict[str, Any]]:
    return [
        {
            "path": path.relative_to(root).as_posix(),
            "size": path.stat().st_size,
            "sha256": _sha256_file(path),
        }
        for path in _regular_files(root, excluded)
    ]


def _run_recorder(session_id: str) -> int:
    session_id = _session(session_id)
    root = _session_root(session_id)
    bag_root = root / "bag"
    events_path = root / "events.jsonl"
    metrics_path = root / "system_metrics.jsonl"
    rosbag_log_path = root / "rosbag.log"
    if bag_root.exists() or bag_root.is_symlink():
        raise RecorderError("robot capture destination already exists")
    root.mkdir(parents=True, exist_ok=True)
    usage = shutil.disk_usage(str(_capture_root()))
    minimum_free = int(os.environ.get("GO2_MAPPING_MINIMUM_FREE_BYTES", str(5 * 1024**3)))
    if usage.free < minimum_free:
        raise RecorderError(
            "robot capture disk has %d bytes free; needs at least %d"
            % (usage.free, minimum_free)
        )
    ros2 = os.environ.get("GO2_ROS2_EXECUTABLE", "/opt/ros/humble/bin/ros2")
    type_gate = _required_type_gate(ros2)
    _atomic_json(root / "topic_type_gate.json", type_gate)
    _validate_topic_types(type_gate)
    command = [
        ros2,
        "bag",
        "record",
        "--storage",
        "sqlite3",
        "--max-bagfile-size",
        str(int(os.environ.get("GO2_MAPPING_MAX_BAGFILE_BYTES", str(4 * 1024**3)))),
        "--output",
        str(bag_root),
        *TOPICS,
    ]
    _append_event(events_path, "recorder", "starting", command=command)
    log_stream = rosbag_log_path.open("ab", buffering=0)
    child = subprocess.Popen(
        command,
        stdin=subprocess.DEVNULL,
        stdout=log_stream,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    stopping = {"requested": False, "signal": None}

    def request_stop(signum: int, _frame: Any) -> None:
        if stopping["requested"]:
            return
        stopping["requested"] = True
        stopping["signal"] = int(signum)
        _append_event(events_path, "recorder", "stop_signal", signal=int(signum))
        if child.poll() is None:
            child.send_signal(signal.SIGINT)

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    started_at = time.time()
    _write_state(
        session_id,
        "recording",
        bagPath=str(bag_root),
        recorderPid=child.pid,
        recorderCommand=command,
        startedAt=started_at,
        minimumFreeBytes=minimum_free,
    )
    _append_event(events_path, "recorder", "recording", pid=child.pid)
    # Full diagnostics can take tens of seconds on a busy ROS graph.  Capture
    # them only after rosbag owns the streams, so the operator can never start
    # walking through an unrecorded diagnostic delay.
    _atomic_json(root / "topic_snapshot_start.json", _topic_snapshot(ros2))
    _atomic_json(root / "host_snapshot_start.json", _host_snapshot(ros2, "start"))
    next_sample = 0.0
    metric_count = 0
    minimum_observed_free = usage.free
    while child.poll() is None:
        now = time.monotonic()
        if now >= next_sample:
            metric = _system_metrics(bag_root)
            minimum_observed_free = min(minimum_observed_free, metric["disk"]["freeBytes"])
            with metrics_path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(metric, ensure_ascii=False, sort_keys=True) + "\n")
                stream.flush()
                os.fsync(stream.fileno())
            metric_count += 1
            _write_state(
                session_id,
                "stopping" if stopping["requested"] else "recording",
                bagPath=str(bag_root),
                recorderPid=child.pid,
                recorderCommand=command,
                startedAt=started_at,
                metricCount=metric_count,
                captureBytes=metric["captureBytes"],
                freeBytes=metric["disk"]["freeBytes"],
                minimumObservedFreeBytes=minimum_observed_free,
                stopSignal=stopping["signal"],
            )
            next_sample = now + float(os.environ.get("GO2_MAPPING_METRIC_PERIOD_S", "2"))
        time.sleep(0.2)
    return_code = int(child.wait())
    log_stream.close()
    _write_state(
        session_id,
        "finalizing",
        bagPath=str(bag_root),
        recorderPid=child.pid,
        recorderReturnCode=return_code,
        startedAt=started_at,
        stoppedAt=time.time(),
        metricCount=metric_count,
        minimumObservedFreeBytes=minimum_observed_free,
        stopSignal=stopping["signal"],
    )
    _append_event(events_path, "recorder", "process_exited", returnCode=return_code)
    end_snapshot = _topic_snapshot(ros2)
    _atomic_json(root / "topic_snapshot_end.json", end_snapshot)
    _atomic_json(root / "host_snapshot_end.json", _host_snapshot(ros2, "end"))
    diagnostics = _bag_sqlite_diagnostics(bag_root)
    diagnostics["recorder"] = {
        "command": command,
        "pid": child.pid,
        "returnCode": return_code,
        "startedAt": started_at,
        "stoppedAt": time.time(),
        "stopSignal": stopping["signal"],
    }
    diagnostics["system"] = {
        "metricCount": metric_count,
        "minimumObservedFreeBytes": minimum_observed_free,
    }
    diagnostics["health"]["passed"] = (
        diagnostics["health"]["passed"] and return_code in {0, 130, -signal.SIGINT}
    )
    if return_code not in {0, 130, -signal.SIGINT}:
        diagnostics["health"]["failureCodes"].append("ROSBAG_RETURN_CODE")
    _atomic_json(root / "capture_integrity.json", diagnostics)

    diagnostic_root = bag_root / "diagnostics"
    diagnostic_root.mkdir()
    final_state = _write_state(
        session_id,
        "sealed" if diagnostics["health"]["passed"] else "failed",
        bagPath=str(bag_root),
        recorderPid=child.pid,
        recorderReturnCode=return_code,
        startedAt=started_at,
        stoppedAt=time.time(),
        metricCount=metric_count,
        minimumObservedFreeBytes=minimum_observed_free,
        productionCaptureHealthy=diagnostics["health"]["passed"],
        failureCodes=diagnostics["health"]["failureCodes"],
    )
    for source in (
        events_path,
        metrics_path,
        rosbag_log_path,
        root / "topic_snapshot_start.json",
        root / "topic_snapshot_end.json",
        root / "topic_type_gate.json",
        root / "host_snapshot_start.json",
        root / "host_snapshot_end.json",
        root / "capture_integrity.json",
        root / "state.json",
    ):
        shutil.copy2(str(source), str(diagnostic_root / source.name))
    seal_path = bag_root / "remote_seal.json"
    files = _file_records(bag_root, excluded=(seal_path,))
    seal = {
        "schema": SEAL_SCHEMA,
        "sessionId": session_id,
        "state": final_state["state"],
        "productionCaptureHealthy": diagnostics["health"]["passed"],
        "createdAt": time.time(),
        "bagPath": str(bag_root),
        "files": files,
        "fileSetHash": hashlib.sha256(_canonical({"files": files})).hexdigest(),
        "diagnosticsSha256": _sha256_file(diagnostic_root / "capture_integrity.json"),
    }
    seal["sealSha256"] = hashlib.sha256(_canonical(seal)).hexdigest()
    _atomic_json(seal_path, seal)
    _append_event(events_path, "recorder", "sealed", sealSha256=seal["sealSha256"])
    return 0 if diagnostics["health"]["passed"] else 74


def _unit(session_id: str) -> str:
    return "go2-mapping-recorder@%s.service" % _session(session_id)


def _unit_active(session_id: str) -> bool:
    return subprocess.run(
        ["systemctl", "--user", "is-active", "--quiet", _unit(session_id)],
        check=False,
    ).returncode == 0


def _active_recorder_units() -> list[str]:
    completed = subprocess.run(
        [
            "systemctl",
            "--user",
            "list-units",
            "--state=active",
            "--plain",
            "--no-legend",
            "go2-mapping-recorder@*.service",
        ],
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if completed.returncode != 0:
        return []
    return [line.split()[0] for line in completed.stdout.splitlines() if line.split()]


def _control(action: str, session_id: str) -> Dict[str, Any]:
    session_id = _session(session_id)
    unit = _unit(session_id)
    if action == "start":
        existing = _read_state(session_id)
        if existing.get("state") in {"sealed", "failed"}:
            raise RecorderError("capture session id already has terminal evidence")
        active_units = _active_recorder_units()
        if active_units and unit not in active_units:
            raise RecorderError(
                "another robot capture is already active: %s" % active_units
            )
        if not _unit_active(session_id):
            subprocess.run(["systemctl", "--user", "reset-failed", unit], check=False)
            subprocess.run(["systemctl", "--user", "start", unit], check=True)
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            state = _read_state(session_id)
            if state.get("state") in {"recording", "failed"}:
                break
            time.sleep(0.25)
    elif action == "stop":
        if _unit_active(session_id):
            subprocess.run(["systemctl", "--user", "stop", unit], check=True, timeout=900)
        # systemctl already waits for rosbag finalization and hashing.  Only
        # allow a short state-file visibility grace period here, otherwise the
        # remote caller's timeout could accidentally be doubled.
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            state = _read_state(session_id)
            if state.get("state") in {"sealed", "failed"}:
                break
            time.sleep(0.5)
    elif action != "status":
        raise RecorderError("unsupported capture control action")
    state = _read_state(session_id)
    receipt = {
        "schema": RECEIPT_SCHEMA,
        "action": action,
        "sessionId": session_id,
        "unit": unit,
        "unitActive": _unit_active(session_id),
        "captureRoot": str(_session_root(session_id)),
        "bagPath": str(_session_root(session_id) / "bag"),
        "state": state,
        "observedAt": time.time(),
    }
    if action == "start" and state.get("state") != "recording":
        raise RecorderError("robot recorder did not reach recording state: %s" % state)
    if action == "stop" and state.get("state") not in {"sealed", "failed"}:
        raise RecorderError("robot recorder did not finalize: %s" % state)
    return receipt


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    run_parser = subparsers.add_parser("run")
    run_parser.add_argument("session_id")
    control_parser = subparsers.add_parser("control")
    control_parser.add_argument("action", choices=("start", "status", "stop"))
    control_parser.add_argument("session_id")
    args = parser.parse_args(argv)
    try:
        if args.command == "run":
            return _run_recorder(args.session_id)
        receipt = _control(args.action, args.session_id)
        print(json.dumps(receipt, ensure_ascii=False, sort_keys=True), flush=True)
        return 0
    except Exception as exc:
        if getattr(args, "command", None) == "run" and getattr(
            args, "session_id", None
        ):
            try:
                session_id = _session(args.session_id)
                root = _session_root(session_id)
                root.mkdir(parents=True, exist_ok=True)
                failure = {
                    "schema": "go2.robot_capture_fatal_error.v1",
                    "sessionId": session_id,
                    "occurredAt": time.time(),
                    "error": str(exc),
                    "traceback": traceback.format_exc(),
                }
                _atomic_json(root / "fatal_error.json", failure)
                _write_state(
                    session_id,
                    "failed",
                    productionCaptureHealthy=False,
                    failureCodes=["RECORDER_FATAL_ERROR"],
                    error=str(exc),
                    fatalErrorPath=str(root / "fatal_error.json"),
                )
                _append_event(
                    root / "events.jsonl",
                    "recorder",
                    "fatal_error",
                    error=str(exc),
                )
            except Exception:
                pass
        print(
            json.dumps(
                {
                    "schema": RECEIPT_SCHEMA,
                    "action": getattr(args, "action", args.command),
                    "sessionId": getattr(args, "session_id", None),
                    "error": str(exc),
                    "observedAt": time.time(),
                },
                ensure_ascii=False,
                sort_keys=True,
            ),
            file=sys.stderr,
            flush=True,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
