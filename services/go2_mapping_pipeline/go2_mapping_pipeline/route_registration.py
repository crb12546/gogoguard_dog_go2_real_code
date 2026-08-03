"""Register a field-walked body route against GLIM's optimized trajectory.

The capture console records *when* the robot body occupied each desired patrol
point.  GLIM later provides the optimized LiDAR pose at those same timestamps.
Combining that pose with the validated ``T_base_lidar`` mount transform turns
the operator's first walk into a route in the final ``map`` frame.  No visual
client is allowed to guess or re-anchor this transform.
"""

from __future__ import annotations

import bisect
import hashlib
import json
import math
import os
import tempfile
from pathlib import Path
from typing import Any, Dict, List, Mapping, Sequence, Tuple

from go2_site_ops.calibration import MountCalibration
from go2_site_ops.se3 import RigidTransform, quaternion_normalize


REFERENCE_TRACE_SCHEMA = "go2.reference_route_trace.v1"
MAP_ROUTE_SCHEMA = "go2.map_reference_route.v1"


class RouteRegistrationError(ValueError):
    pass


def _canonical(value: Any) -> bytes:
    return json.dumps(
        value, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _hash(value: str, label: str) -> str:
    normalized = str(value).strip().lower()
    if len(normalized) != 64 or any(c not in "0123456789abcdef" for c in normalized):
        raise RouteRegistrationError("%s must be SHA-256" % label)
    return normalized


def _trajectory(path: Path) -> List[Tuple[float, ...]]:
    path = Path(path).resolve()
    if path.is_symlink() or not path.is_file():
        raise RouteRegistrationError("GLIM LiDAR trajectory is unavailable")
    rows: List[Tuple[float, ...]] = []
    for line_number, raw in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        try:
            row = tuple(float(value) for value in line.split())
        except ValueError as exc:
            raise RouteRegistrationError(
                "trajectory line %d is not numeric" % line_number
            ) from exc
        if len(row) != 8 or not all(math.isfinite(value) for value in row):
            raise RouteRegistrationError(
                "trajectory line %d is not a finite TUM pose" % line_number
            )
        try:
            quaternion_normalize(row[4:8])
        except ValueError as exc:
            raise RouteRegistrationError(
                "trajectory line %d has an invalid quaternion" % line_number
            ) from exc
        if rows and row[0] <= rows[-1][0]:
            raise RouteRegistrationError("trajectory timestamps are not increasing")
        rows.append(row)
    if len(rows) < 2:
        raise RouteRegistrationError("trajectory contains fewer than two poses")
    return rows


def _slerp(left: Sequence[float], right: Sequence[float], ratio: float):
    q0 = quaternion_normalize(left)
    q1 = quaternion_normalize(right)
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0.0:
        q1 = tuple(-value for value in q1)
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        return quaternion_normalize(
            tuple(a + ratio * (b - a) for a, b in zip(q0, q1))
        )
    angle = math.acos(dot)
    scale = math.sin(angle)
    left_weight = math.sin((1.0 - ratio) * angle) / scale
    right_weight = math.sin(ratio * angle) / scale
    return quaternion_normalize(
        tuple(
            left_weight * a + right_weight * b
            for a, b in zip(q0, q1)
        )
    )


def _interpolate(
    rows: Sequence[Tuple[float, ...]],
    timestamps: Sequence[float],
    timestamp: float,
    maximum_time_delta_s: float,
) -> Tuple[RigidTransform, float]:
    index = bisect.bisect_left(timestamps, timestamp)
    if index == 0:
        nearest = abs(timestamps[0] - timestamp)
        if nearest > maximum_time_delta_s:
            raise RouteRegistrationError("reference route begins outside GLIM trajectory")
        row = rows[0]
        return RigidTransform("map", "lidar_link", row[1:4], row[4:8]), nearest
    if index == len(rows):
        nearest = abs(timestamp - timestamps[-1])
        if nearest > maximum_time_delta_s:
            raise RouteRegistrationError("reference route ends outside GLIM trajectory")
        row = rows[-1]
        return RigidTransform("map", "lidar_link", row[1:4], row[4:8]), nearest
    left, right = rows[index - 1], rows[index]
    nearest = min(timestamp - left[0], right[0] - timestamp)
    if nearest > maximum_time_delta_s:
        raise RouteRegistrationError(
            "GLIM trajectory has no sufficiently close pose for the reference route"
        )
    ratio = (timestamp - left[0]) / (right[0] - left[0])
    translation = tuple(
        left[i] + ratio * (right[i] - left[i]) for i in (1, 2, 3)
    )
    return (
        RigidTransform(
            "map",
            "lidar_link",
            translation,
            _slerp(left[4:8], right[4:8], ratio),
        ),
        nearest,
    )


def _yaw(rotation: Sequence[float]) -> float:
    x, y, z, w = rotation
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


def register_reference_route(
    trace: Mapping[str, Any],
    *,
    trajectory_path: Path,
    mount_calibration: MountCalibration,
    capture_manifest_sha256: str,
    output_path: Path,
    maximum_time_delta_s: float = 0.5,
) -> Dict[str, Any]:
    """Write and return a sealed ``map``-frame reference route artifact."""

    if not isinstance(trace, dict) or trace.get("schema") != REFERENCE_TRACE_SCHEMA:
        raise RouteRegistrationError("reference route trace schema is unsupported")
    if trace.get("source") != "field_trace" or trace.get("frame") != "odom":
        raise RouteRegistrationError("only a field-traced odom route can be registered")
    samples = trace.get("samples")
    if not isinstance(samples, list) or len(samples) < 2:
        raise RouteRegistrationError("reference route trace needs at least two samples")
    if not math.isfinite(maximum_time_delta_s) or maximum_time_delta_s <= 0.0:
        raise RouteRegistrationError("maximum time delta must be positive")
    mount_calibration.validate(require_validated=True)

    parsed = []
    previous_timestamp = None
    for index, sample in enumerate(samples):
        if not isinstance(sample, dict):
            raise RouteRegistrationError("reference route sample %d is invalid" % index)
        try:
            timestamp = float(sample["timestamp"])
            pose = tuple(float(value) for value in sample["pose"])
        except (KeyError, TypeError, ValueError) as exc:
            raise RouteRegistrationError(
                "reference route sample %d has no timestamped pose" % index
            ) from exc
        if len(pose) != 3 or not all(math.isfinite(value) for value in (timestamp, *pose)):
            raise RouteRegistrationError("reference route sample %d is non-finite" % index)
        if previous_timestamp is not None and timestamp <= previous_timestamp:
            raise RouteRegistrationError("reference route timestamps are not increasing")
        previous_timestamp = timestamp
        parsed.append((timestamp, pose))

    try:
        corridor_margin_m = float(trace.get("corridorMarginM", 6.0))
    except (TypeError, ValueError) as exc:
        raise RouteRegistrationError("reference corridor margin is invalid") from exc
    if not math.isfinite(corridor_margin_m) or not 0.5 <= corridor_margin_m <= 30.0:
        raise RouteRegistrationError("reference corridor margin is outside [0.5, 30]m")

    rows = _trajectory(trajectory_path)
    timestamps = [row[0] for row in rows]
    lidar_from_base = mount_calibration.transform.inverse()
    waypoints = []
    deltas = []
    for timestamp, odom_pose in parsed:
        map_from_lidar, delta = _interpolate(
            rows, timestamps, timestamp, maximum_time_delta_s
        )
        map_from_base = map_from_lidar.compose(lidar_from_base)
        waypoints.append(
            {
                "x": round(map_from_base.translation_xyz_m[0], 6),
                "y": round(map_from_base.translation_xyz_m[1], 6),
                "yaw": round(_yaw(map_from_base.rotation_xyzw), 8),
                "sourceTimestamp": timestamp,
                "sourceOdomPose": list(odom_pose),
            }
        )
        deltas.append(delta)

    trace_hash = hashlib.sha256(_canonical(trace)).hexdigest()
    trajectory_path = Path(trajectory_path).resolve()
    artifact: Dict[str, Any] = {
        "schema": MAP_ROUTE_SCHEMA,
        "frame": "map",
        "source": "field_trace",
        "corridorMarginM": corridor_margin_m,
        "waypoints": waypoints,
        "registration": {
            "method": "timestamped_glim_lidar_pose_plus_validated_T_base_lidar",
            "maximumNearestPoseDeltaS": round(max(deltas), 6),
            "meanNearestPoseDeltaS": round(sum(deltas) / len(deltas), 6),
            "maximumAllowedDeltaS": maximum_time_delta_s,
        },
        "provenance": {
            "referenceTraceSha256": trace_hash,
            "captureManifestSha256": _hash(
                capture_manifest_sha256, "capture_manifest_sha256"
            ),
            "glimTrajectorySha256": _sha256_file(trajectory_path),
            "mountCalibrationSha256": mount_calibration.digest,
        },
    }
    artifact["artifactSha256"] = hashlib.sha256(_canonical(artifact)).hexdigest()

    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(
        prefix=".%s." % output_path.name, dir=str(output_path.parent)
    )
    temporary_path = Path(temporary)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
            json.dump(artifact, handle, ensure_ascii=False, sort_keys=True, indent=2)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(str(temporary_path), str(output_path))
    finally:
        if temporary_path.exists():
            temporary_path.unlink()
    return artifact


def validate_map_reference_route(payload: Mapping[str, Any]) -> None:
    if not isinstance(payload, dict) or payload.get("schema") != MAP_ROUTE_SCHEMA:
        raise RouteRegistrationError("map reference route schema is unsupported")
    if payload.get("frame") != "map" or payload.get("source") != "field_trace":
        raise RouteRegistrationError("map reference route has invalid frame or source")
    waypoints = payload.get("waypoints")
    if not isinstance(waypoints, list) or len(waypoints) < 2:
        raise RouteRegistrationError("map reference route has too few waypoints")
    previous_timestamp = None
    for waypoint in waypoints:
        try:
            values = [float(waypoint[name]) for name in ("x", "y", "yaw")]
            timestamp = float(waypoint["sourceTimestamp"])
        except (KeyError, TypeError, ValueError) as exc:
            raise RouteRegistrationError("map reference waypoint is invalid") from exc
        if not all(math.isfinite(value) for value in (*values, timestamp)):
            raise RouteRegistrationError("map reference waypoint is non-finite")
        if previous_timestamp is not None and timestamp <= previous_timestamp:
            raise RouteRegistrationError("map reference timestamps are not increasing")
        previous_timestamp = timestamp
    expected = str(payload.get("artifactSha256", ""))
    unhashed = dict(payload)
    unhashed.pop("artifactSha256", None)
    if expected != hashlib.sha256(_canonical(unhashed)).hexdigest():
        raise RouteRegistrationError("map reference route hash does not match contents")
