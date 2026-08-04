"""Read-only static commissioning for the active Go2 runtime generation."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import time
import uuid
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from unitree_go.msg import SportModeState
from go2_site_ops.map_store import MapVersionStore

from go2_site_ops.static_runtime_core import (
    RECEIPT_SCHEMA,
    REQUIRED_SERVICES,
    REQUIRED_TOPICS,
    evaluate_static_runtime,
)


HASH = re.compile(r"^[0-9a-f]{64}$")
IDENTIFIER = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")


def _tail_lines(path: Path, maximum_bytes=1048576):
    if path.is_symlink() or not path.is_file():
        return []
    with path.open("rb") as stream:
        size = path.stat().st_size
        stream.seek(max(0, size - maximum_bytes))
        data = stream.read()
    lines = data.decode("utf-8", errors="replace").splitlines()
    return lines[1:] if size > maximum_bytes and lines else lines


def _runtime_file_evidence(log_dir: Path):
    root = Path(log_dir).resolve()
    performance_path = root / "performance.jsonl"
    sdk_path = root / "sdk-events.jsonl"
    performance_sample = None
    for line in reversed(_tail_lines(performance_path)):
        if not line.startswith("PERF_SAMPLE "):
            continue
        try:
            value = json.loads(line.split(" ", 1)[1])
        except ValueError:
            continue
        if isinstance(value, dict):
            performance_sample = value
            break
    sdk_events = []
    for line in _tail_lines(sdk_path):
        try:
            value = json.loads(line)
        except ValueError:
            continue
        if isinstance(value, dict):
            sdk_events.append(value)
    startup = next(
        (
            event
            for event in reversed(sdk_events)
            if event.get("event") == "startup_stop"
        ),
        None,
    )
    latest = sdk_events[-1] if sdk_events else None
    now = time.time()
    return {
        "performance": {
            "path": str(performance_path),
            "size": performance_path.stat().st_size
            if performance_path.is_file()
            else 0,
            "latestSample": performance_sample,
            "mtimeAgeS": max(0.0, now - performance_path.stat().st_mtime)
            if performance_path.is_file()
            else None,
        },
        "sdkEvents": {
            "path": str(sdk_path),
            "size": sdk_path.stat().st_size if sdk_path.is_file() else 0,
            "startupStop": startup,
            "latestEvent": latest,
            "mtimeAgeS": max(0.0, now - sdk_path.stat().st_mtime)
            if sdk_path.is_file()
            else None,
        },
    }


class StaticRuntimeObserver(Node):
    def __init__(self):
        super().__init__("static_runtime_commissioning")
        self.samples = {name: [] for name in REQUIRED_TOPICS}
        latched = QoSProfile(depth=10)
        latched.reliability = ReliabilityPolicy.RELIABLE
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(String, "/go2/runtime/status", self._json("/go2/runtime/status"), latched)
        self.create_subscription(String, "/localization/status", self._json("/localization/status"), 10)
        self.create_subscription(String, "/go2/safety/status", self._json("/go2/safety/status"), 10)
        self.create_subscription(String, "/go2/runtime/trace_status", self._json("/go2/runtime/trace_status"), 10)
        self.create_subscription(Bool, "/go2/runtime/motion_authorized", self._bool, latched)
        self.create_subscription(Twist, "/cmd_vel", self._twist, 10)
        self.create_subscription(PointCloud2, "/navigation/cloud_body", self._cloud, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/Odometry", self._odom, qos_profile_sensor_data)
        self.create_subscription(SportModeState, "/lf/sportmodestate", self._robot, qos_profile_sensor_data)

    def _append(self, topic, value):
        if len(self.samples[topic]) < 4:
            self.samples[topic].append(value)

    def _json(self, topic):
        def callback(message):
            try:
                value = json.loads(message.data)
            except (TypeError, ValueError):
                value = {"invalidJson": True}
            self._append(topic, value)
        return callback

    def _bool(self, message):
        self._append("/go2/runtime/motion_authorized", message.data is True)

    def _twist(self, message):
        self._append(
            "/cmd_vel",
            {"values": [float(message.linear.x), float(message.linear.y), float(message.angular.z)]},
        )

    def _cloud(self, message):
        self._append(
            "/navigation/cloud_body",
            {"frameId": message.header.frame_id, "width": int(message.width), "height": int(message.height)},
        )

    def _odom(self, message):
        self._append(
            "/Odometry",
            {"frameId": message.header.frame_id, "childFrameId": message.child_frame_id},
        )

    def _robot(self, message):
        try:
            velocity = [float(message.velocity[0]), float(message.velocity[1]), float(message.yaw_speed)]
            error_code = int(message.error_code)
            mode = int(message.mode)
            progress = float(message.progress)
            gait_type = int(message.gait_type)
        except (AttributeError, IndexError, TypeError, ValueError):
            velocity = [None, None, None]
            error_code = -1
            mode = -1
            progress = None
            gait_type = -1
        self._append(
            "/lf/sportmodestate",
            {
                "errorCode": error_code,
                "mode": mode,
                "progress": progress,
                "gaitType": gait_type,
                "velocity": velocity,
            },
        )

    def graph_evidence(self):
        return {
            "topicTypes": {
                name: types
                for name, types in self.get_topic_names_and_types()
                if name in REQUIRED_TOPICS
            },
            "serviceTypes": {
                name: types
                for name, types in self.get_service_names_and_types()
                if name in REQUIRED_SERVICES
            },
            "samples": self.samples,
        }

    def complete(self):
        graph = self.graph_evidence()
        return (
            all(graph["topicTypes"].get(name) == [kind] for name, kind in REQUIRED_TOPICS.items())
            and all(kind in graph["serviceTypes"].get(name, []) for name, kind in REQUIRED_SERVICES.items())
            and all(len(self.samples[name]) >= 2 for name in REQUIRED_TOPICS)
        )


def _write_receipt(output_dir: Path, receipt):
    requested = output_dir.expanduser()
    if requested.is_symlink():
        raise RuntimeError("output directory cannot be a symlink")
    directory = requested.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    if directory.is_symlink() or not directory.is_dir():
        raise RuntimeError("output directory must be a real directory")
    name = receipt["receiptId"] + ".json"
    payload = (
        json.dumps(
            receipt,
            ensure_ascii=False,
            sort_keys=True,
            indent=2,
            allow_nan=False,
        )
        + "\n"
    ).encode("utf-8")
    digest = hashlib.sha256(payload).hexdigest()
    paths = (
        (directory / name, payload),
        (directory / (name + ".sha256"), (digest + "  " + name + "\n").encode("ascii")),
    )
    for path, content in paths:
        descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        try:
            with os.fdopen(descriptor, "wb", closefd=False) as stream:
                stream.write(content)
                stream.flush()
                os.fsync(stream.fileno())
        finally:
            os.close(descriptor)
        path.chmod(0o444)
    return {
        "receiptPath": str(paths[0][0]),
        "sha256Path": str(paths[1][0]),
        "sha256": digest,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--map-root",
        type=Path,
        default=Path(os.environ.get("GO2_MAP_STORE_ROOT", "/data/go2/maps")),
    )
    parser.add_argument("--site-id", default=os.environ.get("GO2_SITE_ID", ""))
    parser.add_argument("--operator", required=True)
    parser.add_argument("--output-dir", type=Path, default=Path("/data/go2/acceptance"))
    parser.add_argument(
        "--runtime-log-dir",
        type=Path,
        default=Path(
            os.environ.get("GO2_RUNTIME_LOG_DIR", "/data/go2/runtime_logs")
        ),
    )
    parser.add_argument("--timeout-s", type=float, default=30.0)
    args = parser.parse_args(argv)
    site_id = str(args.site_id).strip()
    if not IDENTIFIER.fullmatch(site_id):
        parser.error("site id is required and invalid")
    if not 10.0 <= args.timeout_s <= 120.0 or not math.isfinite(args.timeout_s):
        parser.error("timeout must be within [10, 120] seconds")
    operator = str(args.operator).strip()
    if not operator or len(operator) > 128:
        parser.error("operator is required and must be at most 128 characters")

    store = MapVersionStore(args.map_root)
    active = store.active(site_id)
    if active is None:
        parser.error("site has no active release")
    expected_map_version = str(active.get("versionId", ""))
    expected_manifest_hash = str(active.get("manifestHash", ""))
    if (
        not IDENTIFIER.fullmatch(expected_map_version)
        or not HASH.fullmatch(expected_manifest_hash)
    ):
        parser.error("active release identity is invalid")
    manifest = store.verify(expected_map_version)
    if (
        manifest.get("purpose") != "release"
        or manifest.get("siteId") != site_id
        or manifest.get("manifestHash") != expected_manifest_hash
    ):
        parser.error("active pointer does not match one verified release")

    started_at = time.time()
    rclpy.init()
    node = StaticRuntimeObserver()
    try:
        deadline = time.monotonic() + args.timeout_s
        while rclpy.ok() and time.monotonic() < deadline and not node.complete():
            rclpy.spin_once(
                node,
                timeout_sec=min(0.25, max(0.0, deadline - time.monotonic())),
            )
        evidence = node.graph_evidence()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    evidence["runtimeFiles"] = _runtime_file_evidence(args.runtime_log_dir)
    evaluation = evaluate_static_runtime(
        evidence,
        expected_map_version=expected_map_version,
        expected_manifest_hash=expected_manifest_hash,
    )
    receipt = {
        "schema": RECEIPT_SCHEMA,
        "receiptId": "static-runtime-" + uuid.uuid4().hex,
        "operator": operator,
        "startedAt": started_at,
        "completedAt": time.time(),
        "siteId": site_id,
        "expectedMapVersion": expected_map_version,
        "expectedManifestHash": expected_manifest_hash,
        "readOnlyObservation": True,
        "serviceCallsIssued": False,
        "messagesPublished": False,
        "evidence": evidence,
        "evaluation": evaluation,
        "outcome": "passed" if evaluation["passed"] else "failed",
    }
    artifact = _write_receipt(args.output_dir, receipt)
    print(json.dumps({"receipt": receipt, "artifact": artifact}, ensure_ascii=False, sort_keys=True))
    return 0 if evaluation["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
