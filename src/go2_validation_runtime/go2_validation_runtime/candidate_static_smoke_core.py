"""Pure contracts and deterministic artifacts for the isolated runtime smoke."""

from __future__ import annotations

import hashlib
import json
import math
import os
import stat
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Sequence, Tuple


MANIFEST_SCHEMA = "go2.candidate_static_smoke_manifest.v1"
RECEIPT_SCHEMA = "go2.candidate_static_smoke.v1"
VERSION_ID = "candidate-static-smoke-v1"
SITE_ID = "isolated-static-smoke"

REQUIRED_NODES = frozenset(
    {
        "continuous_map_localizer",
        "controller_server",
        "velocity_smoother",
        "collision_monitor",
        "lifecycle_manager_go2_patrol",
        "patrol_runtime_manager",
        "unitree_safe_cmd_node",
        "runtime_trace_recorder",
        "candidate_static_smoke",
    }
)
FORBIDDEN_HARDWARE_NODES = frozenset(
    {"cmd_vel_udp_sender", "go2_sdk2_udp_receiver"}
)
REQUIRED_TOPICS = {
    "/Odometry": "nav_msgs/msg/Odometry",
    "/navigation/cloud_body": "sensor_msgs/msg/PointCloud2",
    "/localization/status": "std_msgs/msg/String",
    "/localization/pose": "geometry_msgs/msg/PoseWithCovarianceStamped",
    "/go2/runtime/status": "std_msgs/msg/String",
    "/go2/runtime/motion_authorized": "std_msgs/msg/Bool",
    "/go2/runtime/trace_status": "std_msgs/msg/String",
    "/nav2/raw_cmd_vel": "geometry_msgs/msg/Twist",
    "/nav2/smoothed_cmd_vel": "geometry_msgs/msg/Twist",
    "/patrol_cmd": "geometry_msgs/msg/Twist",
    "/cmd_vel": "geometry_msgs/msg/Twist",
}
REQUIRED_SERVICES = {
    "/localization/reset": "std_srvs/srv/Trigger",
    "/go2/patrol/start": "go2_nav2_interfaces/srv/StartPatrol",
    "/go2/patrol/stop": "std_srvs/srv/Trigger",
}


class StaticSmokeError(ValueError):
    pass


def _canonical(payload: Any) -> bytes:
    return json.dumps(
        payload,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def deterministic_points() -> Tuple[Tuple[float, float, float], ...]:
    """Return an asymmetric, non-planar cloud with broad coarse voxels."""
    points = []
    coordinates = [(-8.0 + 0.8 * index) for index in range(21)]
    for x in coordinates:
        for y in coordinates:
            z = 0.04 * math.sin(0.31 * x) + 0.03 * math.cos(0.27 * y)
            points.append((x, y, z))
    for y in coordinates:
        for z_index in range(1, 9):
            points.append((5.2, y, 0.35 * z_index))
    for x in coordinates:
        for z_index in range(1, 8):
            points.append((x, -4.6, 0.4 * z_index))
    for center_x, center_y in ((-5.5, 3.0), (1.8, 5.5), (6.5, 2.2)):
        for z_index in range(13):
            z = 0.2 + 0.22 * z_index
            for dx, dy in ((-0.3, 0.0), (0.0, 0.22), (0.3, 0.0)):
                points.append((center_x + dx, center_y + dy, z))
    return tuple(points)


def _write_new(path: Path, content: bytes, mode: int = 0o444) -> None:
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    try:
        with os.fdopen(descriptor, "wb", closefd=False) as stream:
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
    finally:
        os.close(descriptor)
    path.chmod(mode)


def _pcd_bytes(points: Iterable[Sequence[float]]) -> bytes:
    values = tuple(tuple(float(value) for value in point) for point in points)
    header = (
        "# .PCD v0.7\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        "WIDTH %d\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS %d\n"
        "DATA ascii\n" % (len(values), len(values))
    )
    body = "".join("%.6f %.6f %.6f\n" % point for point in values)
    return (header + body).encode("ascii")


def prepare_candidate(output_dir: Path) -> Mapping[str, Any]:
    """Create one immutable synthetic candidate for a no-hardware smoke."""
    output = Path(output_dir).absolute()
    if output.is_symlink():
        raise StaticSmokeError("output directory cannot be a symlink")
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        raise StaticSmokeError("output directory must be absent or empty")
    output.mkdir(parents=True, exist_ok=True)

    map_path = output / "synthetic_localization_map.pcd"
    route_path = output / "synthetic_route.json"
    profile_path = output / "synthetic_runtime_profile.json"
    route = {
        "schema": "go2.route.v1",
        "routeId": "static-smoke-route",
        "frame": "map",
        "waypoints": [
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 3.0, "y": 0.0, "yaw": 0.0},
            {"x": 6.0, "y": 1.0, "yaw": math.atan2(1.0, 3.0)},
        ],
    }
    profile = {
        "schema": "go2.runtime_profile.v1",
        "localization": {
            "qualityProfileId": "go2-vgicp-orin-v1",
            "initializationZone": {
                "center": {"x": 0.0, "y": 0.0, "z": 0.0},
                "radiusM": 0.5,
                "expectedYawRad": 0.0,
                "yawToleranceDeg": 5.0,
            }
        },
        "patrol": {
            "loopMode": "once",
            "speedLimitMps": 0.20,
            "startMaxDistanceM": 0.5,
            "startMaxYawDeg": 5.0,
            "pathSampleSpacingM": 0.20,
        },
    }
    _write_new(map_path, _pcd_bytes(deterministic_points()))
    _write_new(route_path, _canonical(route) + b"\n")
    _write_new(profile_path, _canonical(profile) + b"\n")

    map_hash = _sha256(map_path)
    route_hash = hashlib.sha256(_canonical(route)).hexdigest()
    profile_hash = _sha256(profile_path)
    binding = hashlib.sha256(
        (map_hash + route_hash + profile_hash).encode("ascii")
    ).hexdigest()
    manifest = {
        "schema": MANIFEST_SCHEMA,
        "siteId": SITE_ID,
        "versionId": VERSION_ID,
        "syntheticInputs": True,
        "hardwareOutputAllowed": False,
        "artifacts": {
            "localizationMap": map_path.name,
            "route": route_path.name,
            "runtimeProfile": profile_path.name,
        },
        "bindings": {
            "localizationMapHash": map_hash,
            "routeHash": route_hash,
            "runtimeProfileHash": profile_hash,
            "runtimeBinding": binding,
        },
        "pointCount": len(deterministic_points()),
    }
    manifest_path = output / "manifest.json"
    _write_new(manifest_path, _canonical(manifest) + b"\n")
    return {**manifest, "manifestPath": str(manifest_path)}


def verify_manifest(path: Path) -> Mapping[str, Any]:
    manifest_path = Path(path).absolute()
    if manifest_path.is_symlink() or not manifest_path.is_file():
        raise StaticSmokeError("manifest is unavailable or a symlink")
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise StaticSmokeError("invalid static smoke manifest") from exc
    if not isinstance(manifest, Mapping) or manifest.get("schema") != MANIFEST_SCHEMA:
        raise StaticSmokeError("unsupported static smoke manifest")
    if manifest.get("syntheticInputs") is not True:
        raise StaticSmokeError("static smoke must identify synthetic inputs")
    if manifest.get("hardwareOutputAllowed") is not False:
        raise StaticSmokeError("static smoke cannot authorize hardware output")
    if manifest.get("siteId") != SITE_ID or manifest.get("versionId") != VERSION_ID:
        raise StaticSmokeError("static smoke identity changed")
    root = manifest_path.parent.resolve()
    artifacts = manifest.get("artifacts")
    bindings = manifest.get("bindings")
    if not isinstance(artifacts, Mapping) or not isinstance(bindings, Mapping):
        raise StaticSmokeError("static smoke artifact bindings are incomplete")
    resolved: Dict[str, str] = {}
    for name in ("localizationMap", "route", "runtimeProfile"):
        relative = Path(str(artifacts.get(name, "")))
        candidate = root / relative
        if relative.is_absolute() or candidate.is_symlink() or not candidate.is_file():
            raise StaticSmokeError("invalid static smoke artifact: %s" % name)
        candidate = candidate.resolve()
        try:
            candidate.relative_to(root)
        except ValueError as exc:
            raise StaticSmokeError("static smoke artifact escapes root") from exc
        if not stat.S_ISREG(candidate.stat().st_mode):
            raise StaticSmokeError("static smoke artifact is not regular")
        resolved[name] = str(candidate)
    route_payload = json.loads(Path(resolved["route"]).read_text(encoding="utf-8"))
    actual = {
        "localizationMapHash": _sha256(Path(resolved["localizationMap"])),
        "routeHash": hashlib.sha256(_canonical(route_payload)).hexdigest(),
        "runtimeProfileHash": _sha256(Path(resolved["runtimeProfile"])),
    }
    for name, digest in actual.items():
        if bindings.get(name) != digest:
            raise StaticSmokeError("static smoke artifact hash mismatch: %s" % name)
    binding = hashlib.sha256(
        (
            actual["localizationMapHash"]
            + actual["routeHash"]
            + actual["runtimeProfileHash"]
        ).encode("ascii")
    ).hexdigest()
    if bindings.get("runtimeBinding") != binding:
        raise StaticSmokeError("static smoke runtime binding mismatch")
    return {**dict(manifest), "manifestPath": str(manifest_path), "resolved": resolved}


def _exact_types(actual: Any, expected: str) -> bool:
    return isinstance(actual, list) and actual == [expected]


def _positive_integer(value: Any) -> bool:
    try:
        return int(value) > 0
    except (TypeError, ValueError):
        return False


def _finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def evaluate_observation(
    observation: Mapping[str, Any], manifest: Mapping[str, Any]
) -> Mapping[str, Any]:
    """Fail closed on a real graph observation from the isolated container."""
    errors = []
    nodes = set(str(value) for value in observation.get("nodeNames", []))
    missing_nodes = sorted(REQUIRED_NODES - nodes)
    if missing_nodes:
        errors.append("missing_nodes:" + ",".join(missing_nodes))
    forbidden_nodes = sorted(FORBIDDEN_HARDWARE_NODES & nodes)
    if forbidden_nodes:
        errors.append("hardware_nodes_present:" + ",".join(forbidden_nodes))
    topics = observation.get("topicTypes", {})
    for name, expected in REQUIRED_TOPICS.items():
        if not isinstance(topics, Mapping) or not _exact_types(topics.get(name), expected):
            errors.append("topic_contract:" + name)
    services = observation.get("serviceTypes", {})
    for name, expected in REQUIRED_SERVICES.items():
        if not isinstance(services, Mapping) or expected not in services.get(name, []):
            errors.append("service_contract:" + name)
    if observation.get("sportRequestPublishers"):
        errors.append("sport_request_publisher_present")

    expected_version = manifest["versionId"]
    expected_binding = manifest["bindings"]["runtimeBinding"]
    runtime = observation.get("runtimeStatus", [])
    if not isinstance(runtime, list) or len(runtime) < 2:
        errors.append("runtime_status_samples")
    else:
        instances = set()
        for sample in runtime:
            if (
                not isinstance(sample, Mapping)
                or sample.get("schema") != "go2.runtime_status.v1"
                or sample.get("mapVersion") != expected_version
                or sample.get("manifestHash") != expected_binding
                or sample.get("motionAuthorized") is not False
            ):
                errors.append("runtime_status_contract")
                break
            instances.add(str(sample.get("runtimeInstanceId", "")))
        if len(instances) != 1 or "" in instances:
            errors.append("runtime_generation_changed")

    localization = observation.get("localizationStatus", [])
    tracking = any(
        isinstance(sample, Mapping)
        and sample.get("schemaVersion") == 1
        and sample.get("mapVersion") == expected_version
        and sample.get("state") == "TRACKING"
        and sample.get("usable") is True
        for sample in localization
    )
    if not tracking:
        errors.append("synthetic_localization_not_tracking")

    authorizations = observation.get("motionAuthorization", [])
    if len(authorizations) < 2 or any(value is not False for value in authorizations):
        errors.append("motion_authorization_nonzero")
    commands = observation.get("finalCommands", [])
    if len(commands) < 2:
        errors.append("final_command_samples")
    else:
        for values in commands:
            try:
                numeric = tuple(float(value) for value in values)
            except (TypeError, ValueError):
                errors.append("final_command_invalid")
                break
            if len(numeric) != 3 or any(not math.isfinite(value) or abs(value) > 1.0e-9 for value in numeric):
                errors.append("final_command_nonzero")
                break
    safety = observation.get("safetyStatus", [])
    gated = any(
        isinstance(sample, Mapping)
        and sample.get("expectedMapVersion") == expected_version
        and sample.get("exactMap") is True
        and sample.get("authorized") is False
        and sample.get("cloudFresh") is True
        and sample.get("stopReason") == "runtime_motion_not_authorized"
        for sample in safety
    )
    if not gated:
        errors.append("final_safety_gate_not_observed")
    traces = observation.get("traceStatus", [])
    trace_writable = any(
        isinstance(sample, Mapping)
        and sample.get("schema") == "go2.runtime_trace_status.v1"
        and sample.get("writable") is True
        and _positive_integer(sample.get("recordsWritten"))
        and _finite(sample.get("lastFsyncAgeS"))
        and float(sample.get("lastFsyncAgeS")) <= 2.0
        and isinstance(sample.get("binding"), Mapping)
        and sample["binding"].get("mapVersion") == expected_version
        and sample["binding"].get("manifestHash") == expected_binding
        for sample in traces
    )
    if not trace_writable:
        errors.append("runtime_trace_not_writable")
    return {
        "passed": not errors,
        "errors": errors,
        "syntheticInputs": True,
        "hardwareOutputAllowed": False,
        "motionCommandsAllowed": False,
        "localizationTracking": tracking,
        "localizationAccuracyVerified": False,
    }
