"""Observable, repeatable solution for the physical Go2 LiDAR mount.

The field capture contains two independent trajectories.  The Go2 publishes
T_body_world through SportModeState and sensor-only FAST-LIO publishes
T_lidar_calibration_world.  After affine clock alignment, OpenCV solves the
rotational part of AX=XB.  Ordinary safe walking does not reliably observe the
vertical lever arm (and can make weak body-odometry roll/pitch look like full
translation rank), so production translation comes from a repeatable physical
survey against the Go2 hip-axis datum.  Trajectory translation is retained only
as an XY cross-check.  Independent ground/fixed-structure evidence is still
required before production validation.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
from itertools import combinations
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple


CAPTURE_SCHEMA = "go2.mount_calibration_capture.v1"
SOLUTION_SCHEMA = "go2.mount_calibration_solution.v2"
TRANSLATION_SURVEY_SCHEMA = "go2.mount_translation_survey.v1"
CAPTURE_ASSESSMENT_SCHEMA = "go2.mount_calibration_capture_assessment.v1"
CAMPAIGN_ASSESSMENT_SCHEMA = "go2.mount_calibration_campaign_assessment.v1"


class CalibrationSolveError(ValueError):
    """Raised when data, clocks, observability, or repeatability are unsafe."""


def _nonempty(value: Any, label: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise CalibrationSolveError("%s must be a non-empty string" % label)
    return value.strip()


def _finite_vector(value: Any, count: int, label: str) -> List[float]:
    if not isinstance(value, list) or len(value) != count:
        raise CalibrationSolveError("%s must contain %d values" % (label, count))
    try:
        parsed = [float(item) for item in value]
    except (TypeError, ValueError) as exc:
        raise CalibrationSolveError("%s must be numeric" % label) from exc
    if not all(math.isfinite(item) for item in parsed):
        raise CalibrationSolveError("%s must be finite" % label)
    return parsed


def _dependencies():
    try:
        import cv2  # type: ignore
        import numpy as np  # type: ignore
    except ImportError as exc:
        raise CalibrationSolveError(
            "mount calibration requires locked numpy and opencv-python-headless"
        ) from exc
    return np, cv2


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        while True:
            block = handle.read(1024 * 1024)
            if not block:
                break
            digest.update(block)
    return digest.hexdigest()


def _load_translation_survey(
    path: Path,
    *,
    robot_id: str,
    sensor_id: str,
) -> Dict[str, Any]:
    """Validate repeated physical measurements of the LiDAR optical origin.

    The datum is intentionally explicit and human-auditable.  The official Go2
    model places ``base`` at the midpoint of the four hip-abduction axes; the
    operator measures the MID-360 point-cloud origin in +X forward, +Y left,
    +Z up coordinates.  At least three independently recorded readings keep a
    typo or a misplaced ruler from silently becoming a production transform.
    """

    path = Path(path)
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise CalibrationSolveError(
            "cannot read mount translation survey %s: %s" % (path, exc)
        ) from exc
    if not isinstance(value, dict):
        raise CalibrationSolveError("mount translation survey must be an object")
    if value.get("schema") != TRANSLATION_SURVEY_SCHEMA:
        raise CalibrationSolveError("unsupported mount translation survey schema")
    if _nonempty(value.get("robotId"), "survey.robotId") != robot_id:
        raise CalibrationSolveError("translation survey belongs to another robot")
    if _nonempty(value.get("sensorId"), "survey.sensorId") != sensor_id:
        raise CalibrationSolveError("translation survey belongs to another sensor")

    datum = value.get("datum")
    if not isinstance(datum, dict):
        raise CalibrationSolveError("translation survey datum is missing")
    if datum.get("parentFrame") != "base_link":
        raise CalibrationSolveError("translation survey parentFrame must be base_link")
    if datum.get("childFrame") != "lidar_link":
        raise CalibrationSolveError("translation survey childFrame must be lidar_link")
    if datum.get("axes") != "+X forward, +Y left, +Z up":
        raise CalibrationSolveError("translation survey axes convention is unsupported")
    _nonempty(datum.get("baseOriginDefinition"), "survey.datum.baseOriginDefinition")
    _nonempty(datum.get("sensorOriginDefinition"), "survey.datum.sensorOriginDefinition")
    model_source = datum.get("robotModelSource")
    if not isinstance(model_source, dict):
        raise CalibrationSolveError("translation survey robotModelSource is missing")
    _nonempty(model_source.get("uri"), "survey.datum.robotModelSource.uri")
    model_hash = _nonempty(
        model_source.get("sha256"), "survey.datum.robotModelSource.sha256"
    ).lower()
    if len(model_hash) != 64 or any(c not in "0123456789abcdef" for c in model_hash):
        raise CalibrationSolveError("survey robot model hash is not SHA-256")

    observations = value.get("observations")
    if not isinstance(observations, list) or len(observations) < 3:
        raise CalibrationSolveError(
            "translation survey needs at least three repeated observations"
        )
    ids = set()
    translations = []
    resolutions = []
    evidence_hashes = set()
    for index, observation in enumerate(observations):
        label = "survey.observations[%d]" % index
        if not isinstance(observation, dict):
            raise CalibrationSolveError("%s must be an object" % label)
        observation_id = _nonempty(
            observation.get("observationId"), label + ".observationId"
        )
        if observation_id in ids:
            raise CalibrationSolveError("translation survey observation IDs must be distinct")
        ids.add(observation_id)
        translation = _finite_vector(
            observation.get("translationXyzM"), 3, label + ".translationXyzM"
        )
        if any(abs(item) > 1.0 for item in translation):
            raise CalibrationSolveError("translation survey exceeds one-metre mount bounds")
        try:
            resolution = float(observation.get("instrumentResolutionM"))
        except (TypeError, ValueError) as exc:
            raise CalibrationSolveError(
                "%s.instrumentResolutionM must be numeric" % label
            ) from exc
        if not math.isfinite(resolution) or not 0.0 < resolution <= 0.005:
            raise CalibrationSolveError(
                "translation survey instrument resolution must be within (0, 5 mm]"
            )
        _nonempty(observation.get("instrument"), label + ".instrument")
        _nonempty(observation.get("measuredAt"), label + ".measuredAt")
        _nonempty(observation.get("measuredBy"), label + ".measuredBy")
        hashes = observation.get("evidenceSha256")
        if not isinstance(hashes, list) or not hashes:
            raise CalibrationSolveError("%s needs measurement evidence hashes" % label)
        for item in hashes:
            digest = _nonempty(item, label + ".evidenceSha256").lower()
            if len(digest) != 64 or any(c not in "0123456789abcdef" for c in digest):
                raise CalibrationSolveError("%s evidence hash is not SHA-256" % label)
            evidence_hashes.add(digest)
        translations.append(translation)
        resolutions.append(resolution)
    if len(evidence_hashes) < len(observations):
        raise CalibrationSolveError(
            "each translation observation needs independent measurement evidence"
        )

    np, _ = _dependencies()
    values = np.asarray(translations, dtype=float)
    median = np.median(values, axis=0)
    residuals = np.linalg.norm(values - median, axis=1)
    repeat_p95 = _percentile(residuals, 95.0)
    axis_spans = np.max(values, axis=0) - np.min(values, axis=0)
    uncertainty = max(repeat_p95, max(resolutions))
    if repeat_p95 > 0.02 or float(np.max(axis_spans)) > 0.03:
        raise CalibrationSolveError(
            "translation survey repeatability exceeds the 2 cm production gate"
        )
    return {
        "schema": TRANSLATION_SURVEY_SCHEMA,
        "path": str(path.resolve()),
        "sha256": _sha256_file(path),
        "method": _nonempty(value.get("method"), "survey.method"),
        "datum": datum,
        "observationCount": len(observations),
        "evidenceSha256": sorted(evidence_hashes),
        "translationXyzM": [float(item) for item in median],
        "repeatP95M": repeat_p95,
        "axisSpanM": [float(item) for item in axis_spans],
        "instrumentResolutionMaxM": max(resolutions),
        "uncertaintyM": uncertainty,
    }


def _percentile(values, percentile: float) -> float:
    np, _ = _dependencies()
    return float(np.percentile(np.asarray(values, dtype=float), percentile))


def _rotation_angle(rotation) -> float:
    np, _ = _dependencies()
    value = (float(np.trace(rotation)) - 1.0) * 0.5
    return math.acos(max(-1.0, min(1.0, value)))


def _transform(rotation, translation):
    np, _ = _dependencies()
    result = np.eye(4, dtype=float)
    result[:3, :3] = np.asarray(rotation, dtype=float).reshape(3, 3)
    result[:3, 3] = np.asarray(translation, dtype=float).reshape(3)
    return result


def _invert(transform):
    np, _ = _dependencies()
    rotation = transform[:3, :3]
    result = np.eye(4, dtype=float)
    result[:3, :3] = rotation.T
    result[:3, 3] = -(rotation.T @ transform[:3, 3])
    return result


def _rpy_rotation(rpy):
    np, _ = _dependencies()
    roll, pitch, yaw = [float(value) for value in rpy]
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.asarray(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def _quaternion_rotation(quaternion_xyzw):
    np, _ = _dependencies()
    x, y, z, w = [float(value) for value in quaternion_xyzw]
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if abs(norm - 1.0) > 1.0e-3:
        raise CalibrationSolveError("capture contains a non-normalized quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.asarray(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def _rotation_quaternion(rotation) -> List[float]:
    np, _ = _dependencies()
    rotation = np.asarray(rotation, dtype=float)
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (rotation[2, 1] - rotation[1, 2]) / scale
        y = (rotation[0, 2] - rotation[2, 0]) / scale
        z = (rotation[1, 0] - rotation[0, 1]) / scale
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
            x = 0.25 * scale
            y = (rotation[0, 1] + rotation[1, 0]) / scale
            z = (rotation[0, 2] + rotation[2, 0]) / scale
            w = (rotation[2, 1] - rotation[1, 2]) / scale
        elif index == 1:
            scale = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
            x = (rotation[0, 1] + rotation[1, 0]) / scale
            y = 0.25 * scale
            z = (rotation[1, 2] + rotation[2, 1]) / scale
            w = (rotation[0, 2] - rotation[2, 0]) / scale
        else:
            scale = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
            x = (rotation[0, 2] + rotation[2, 0]) / scale
            y = (rotation[1, 2] + rotation[2, 1]) / scale
            z = 0.25 * scale
            w = (rotation[1, 0] - rotation[0, 1]) / scale
    quaternion = np.asarray([x, y, z, w], dtype=float)
    quaternion /= np.linalg.norm(quaternion)
    if quaternion[3] < 0.0:
        quaternion *= -1.0
    return [float(value) for value in quaternion]


def _project_rotation(matrix):
    np, _ = _dependencies()
    left, _, right = np.linalg.svd(np.asarray(matrix, dtype=float))
    rotation = left @ right
    if np.linalg.det(rotation) < 0.0:
        left[:, -1] *= -1.0
        rotation = left @ right
    return rotation


def _mean_rotation(rotations):
    np, _ = _dependencies()
    return _project_rotation(np.mean(np.stack(rotations), axis=0))


def _slerp(rotation_a, rotation_b, fraction: float):
    np, cv2 = _dependencies()
    relative = rotation_a.T @ rotation_b
    vector, _ = cv2.Rodrigues(relative)
    interpolated, _ = cv2.Rodrigues(vector * float(fraction))
    return _project_rotation(rotation_a @ interpolated)


@dataclass(frozen=True)
class ClockFit:
    source_origin_ns: int
    host_origin_ns: int
    scale: float
    offset_s: float
    residual_p95_ms: float
    inlier_fraction: float

    def common_seconds(self, source_ns: int) -> float:
        return (
            self.host_origin_ns * 1.0e-9
            + self.offset_s
            + self.scale * (int(source_ns) - self.source_origin_ns) * 1.0e-9
        )

    def summary(self) -> Dict[str, float]:
        return {
            "scale": self.scale,
            "scalePpm": (self.scale - 1.0) * 1.0e6,
            "offsetS": self.offset_s,
            "receiveResidualP95Ms": self.residual_p95_ms,
            "inlierFraction": self.inlier_fraction,
        }


def _fit_clock(samples: Sequence[Mapping[str, Any]], label: str) -> ClockFit:
    np, _ = _dependencies()
    if len(samples) < 20:
        raise CalibrationSolveError("%s clock needs at least 20 samples" % label)
    source = np.asarray([int(item["sourceStampNs"]) for item in samples], dtype=np.int64)
    host = np.asarray([int(item["receiveMonotonicNs"]) for item in samples], dtype=np.int64)
    if np.any(np.diff(source) <= 0):
        raise CalibrationSolveError("%s source timestamps must increase" % label)
    source_origin = int(source[0])
    host_origin = int(host[0])
    x = (source - source_origin).astype(float) * 1.0e-9
    y = (host - host_origin).astype(float) * 1.0e-9
    keep = np.ones(len(samples), dtype=bool)
    parameters = np.asarray([1.0, 0.0])
    for _ in range(5):
        design = np.column_stack([x[keep], np.ones(int(np.sum(keep)))])
        parameters, _, _, _ = np.linalg.lstsq(design, y[keep], rcond=None)
        residual = y - (parameters[0] * x + parameters[1])
        center = float(np.median(residual[keep]))
        mad = float(np.median(np.abs(residual[keep] - center)))
        threshold = max(0.003, 4.0 * 1.4826 * mad)
        updated = np.abs(residual - center) <= threshold
        if int(np.sum(updated)) < max(20, int(0.70 * len(samples))):
            raise CalibrationSolveError("%s clock receive jitter has too few inliers" % label)
        if np.array_equal(updated, keep):
            break
        keep = updated
    residual = y - (parameters[0] * x + parameters[1])
    p95_ms = float(np.percentile(np.abs(residual[keep]), 95.0) * 1000.0)
    scale = float(parameters[0])
    if not 0.995 <= scale <= 1.005:
        raise CalibrationSolveError("%s clock drift exceeds 5000 ppm" % label)
    if p95_ms > 30.0:
        raise CalibrationSolveError("%s receive-clock residual exceeds 30 ms" % label)
    return ClockFit(
        source_origin_ns=source_origin,
        host_origin_ns=host_origin,
        scale=scale,
        offset_s=float(parameters[1]),
        residual_p95_ms=p95_ms,
        inlier_fraction=float(np.mean(keep)),
    )


def _load_capture(path: Path) -> Dict[str, Any]:
    metadata = None
    summary = None
    body: List[Dict[str, Any]] = []
    lidar: List[Dict[str, Any]] = []
    try:
        with Path(path).open("r", encoding="utf-8") as handle:
            for line_number, line in enumerate(handle, 1):
                value = json.loads(line)
                if not isinstance(value, dict):
                    raise CalibrationSolveError("capture line %d is not an object" % line_number)
                kind = value.get("recordType")
                if kind == "metadata":
                    if metadata is not None:
                        raise CalibrationSolveError("capture has duplicate metadata")
                    metadata = value
                elif kind == "body_pose":
                    body.append(value)
                elif kind == "lidar_pose":
                    lidar.append(value)
                elif kind == "summary":
                    summary = value
                else:
                    raise CalibrationSolveError("capture has unknown record type %r" % kind)
    except (OSError, ValueError, KeyError) as exc:
        if isinstance(exc, CalibrationSolveError):
            raise
        raise CalibrationSolveError("cannot read capture %s: %s" % (path, exc))
    if metadata is None or metadata.get("schema") != CAPTURE_SCHEMA:
        raise CalibrationSolveError("capture metadata/schema is missing")
    if summary is None:
        raise CalibrationSolveError("capture was not closed cleanly")
    if len(body) < 60 or len(lidar) < 60:
        raise CalibrationSolveError("capture needs at least 60 samples per trajectory")
    return {
        "path": str(Path(path).resolve()),
        "sha256": _sha256_file(Path(path)),
        "metadata": metadata,
        "summary": summary,
        "body": body,
        "lidar": lidar,
    }


def _capture_motion_preview(capture: Mapping[str, Any]) -> Dict[str, Any]:
    """Return operator-facing motion facts without weakening solver gates."""

    np, cv2 = _dependencies()
    body = capture["body"]
    lidar = capture["lidar"]
    body_poses = [
        _transform(_rpy_rotation(item["rpyRad"]), item["positionM"])
        for item in body
    ]
    keyframes = _keyframe_indices(body_poses)
    total_translation = 0.0
    total_rotation = 0.0
    axes = []
    translation_design = []
    for first, second in zip(keyframes, keyframes[1:]):
        relative = _invert(body_poses[first]) @ body_poses[second]
        vector, _ = cv2.Rodrigues(relative[:3, :3])
        vector = vector.reshape(3)
        angle = float(np.linalg.norm(vector))
        total_translation += float(np.linalg.norm(relative[:3, 3]))
        total_rotation += angle
        if angle >= math.radians(1.0):
            axes.append(vector)
            translation_design.append(relative[:3, :3] - np.eye(3))

    axis_ratio = 0.0
    axis_singular_values: List[float] = []
    if len(axes) >= 3:
        singular = np.linalg.svd(np.stack(axes), compute_uv=False)
        axis_singular_values = [float(value) for value in singular]
        if singular[0] > 0.0:
            axis_ratio = float(singular[-1] / singular[0])

    translation_rank = 0
    translation_condition = math.inf
    if translation_design:
        design = np.vstack(translation_design)
        singular = np.linalg.svd(design, compute_uv=False)
        translation_rank = int(np.linalg.matrix_rank(design, tol=1.0e-6))
        if singular[-1] > 0.0:
            translation_condition = float(singular[0] / singular[-1])

    rpy = np.unwrap(
        np.asarray([item["rpyRad"] for item in body], dtype=float),
        axis=0,
    )
    rpy_span_deg = [
        math.degrees(float(np.max(rpy[:, axis]) - np.min(rpy[:, axis])))
        for axis in range(3)
    ]
    body_duration = (
        int(body[-1]["sourceStampNs"]) - int(body[0]["sourceStampNs"])
    ) * 1.0e-9
    lidar_duration = (
        int(lidar[-1]["sourceStampNs"]) - int(lidar[0]["sourceStampNs"])
    ) * 1.0e-9
    duration = min(body_duration, lidar_duration)
    result = {
        "durationS": duration,
        "bodySampleCount": len(body),
        "lidarSampleCount": len(lidar),
        "bodyRateHz": (len(body) - 1) / body_duration if body_duration > 0.0 else 0.0,
        "lidarRateHz": (
            (len(lidar) - 1) / lidar_duration if lidar_duration > 0.0 else 0.0
        ),
        "rejectedSampleCount": int(capture["summary"].get("counts", {}).get("rejected", 0)),
        "keyframeCount": len(keyframes),
        "totalTranslationM": total_translation,
        "totalRotationDeg": math.degrees(total_rotation),
        "rollPitchYawSpanDeg": rpy_span_deg,
        "rotationAxisSingularValues": axis_singular_values,
        "rotationAxisRatio": axis_ratio,
        "translationRank": translation_rank,
        "translationCondition": (
            translation_condition if math.isfinite(translation_condition) else None
        ),
    }
    heights = [
        float(item["bodyHeightM"])
        for item in body
        if "bodyHeightM" in item
    ]
    if heights:
        result["bodyHeightRangeM"] = [min(heights), max(heights)]
    return result


def _posture_quality(body: Sequence[Mapping[str, Any]]) -> Dict[str, Any]:
    """Reject future armed captures that include lying down or standing up."""

    heights = [item.get("bodyHeightM") for item in body]
    available = [value for value in heights if value is not None]
    if not available:
        # v1 captures created before explicit arming did not retain body_height.
        # They remain readable, but cannot claim this stronger posture evidence.
        return {"bodyHeightAvailable": False}
    if len(available) != len(body):
        raise CalibrationSolveError("body height is missing from part of the capture")
    parsed = [float(value) for value in available]
    if not all(math.isfinite(value) for value in parsed):
        raise CalibrationSolveError("body height contains a non-finite value")
    minimum = min(parsed)
    maximum = max(parsed)
    standing_fraction = sum(0.22 <= value <= 0.42 for value in parsed) / len(parsed)
    if minimum < 0.20 or maximum > 0.45 or maximum - minimum > 0.12:
        raise CalibrationSolveError(
            "capture includes a lying/standing posture transition"
        )
    if standing_fraction < 0.95:
        raise CalibrationSolveError("capture does not remain in a standing posture")
    start_ns = int(body[0]["sourceStampNs"])
    end_ns = int(body[-1]["sourceStampNs"])
    edge_window_ns = int(1.5e9)
    start_window = [
        item
        for item in body
        if int(item["sourceStampNs"]) <= start_ns + edge_window_ns
    ]
    end_window = [
        item
        for item in body
        if int(item["sourceStampNs"]) >= end_ns - edge_window_ns
    ]

    def stationary(item: Mapping[str, Any]) -> bool:
        velocity = [float(value) for value in item.get("velocityMS", [])]
        return (
            len(velocity) == 3
            and max(abs(value) for value in velocity) <= 0.08
            and abs(float(item.get("yawSpeedRadS", math.inf))) <= 0.10
        )

    starts_stationary = len(start_window) >= 20 and all(
        stationary(item) for item in start_window
    )
    ends_stationary = len(end_window) >= 20 and all(
        stationary(item) for item in end_window
    )
    if not starts_stationary:
        raise CalibrationSolveError(
            "capture does not begin with a stationary standing window"
        )
    if not ends_stationary:
        raise CalibrationSolveError(
            "capture does not end with a stationary standing window"
        )
    return {
        "bodyHeightAvailable": True,
        "minimumBodyHeightM": minimum,
        "maximumBodyHeightM": maximum,
        "standingSampleFraction": standing_fraction,
        "initialStationaryWindowS": 1.5,
        "finalStationaryWindowS": 1.5,
        "startsStationary": starts_stationary,
        "endsStationary": ends_stationary,
    }


def _recapture_guidance(error: str) -> Dict[str, str]:
    cases = (
        (
            "closed cleanly",
            "capture_not_closed",
            "本组数据没有正常结束，请不要使用残留的 inprogress 文件，重新录制一组。",
        ),
        (
            "at least 60 samples",
            "capture_too_short",
            "本组时间太短，请连续采集至少 30 秒，并在开始和结束各静止约 2 秒。",
        ),
        (
            "overlap is shorter",
            "capture_too_short",
            "两路传感器同时有效的时间太短，请重新连续采集至少 30 秒。",
        ),
        (
            "angular excitation is too weak",
            "add_distinct_turns",
            "转动特征不够明显；下一组请低速做不等间隔的左转、停顿、右转，避免匀速画圆。",
        ),
        (
            "clock offset is ambiguous",
            "add_distinct_turns",
            "动作节奏过于重复；下一组请加入长短不同的转动和停顿，让两路时间能唯一对齐。",
        ),
        (
            "correlation is below",
            "add_distinct_turns",
            "机身与雷达轨迹没有可靠对齐；请检查场景是否有固定结构，并重新做清晰的左、右转动。",
        ),
        (
            "fewer than 12 motion keyframes",
            "move_farther",
            "有效动作太少；请扩大移动范围，增加转向和横向变化。",
        ),
        (
            "total body rotation is below",
            "rotate_more",
            "累计转向不足；请增加左转和右转，总转动量至少达到 120°。",
        ),
        (
            "total body translation is below",
            "translate_more",
            "累计位移不足；请在固定结构较多的区域移动至少 1 米，不要只在原地转圈。",
        ),
        (
            "rotation axes are nearly parallel",
            "vary_motion_axes",
            "动作几乎都绕同一方向；请加入斜向、横移和自然的小幅俯仰/侧倾变化，禁止搬起机器狗。",
        ),
        (
            "translation is not fully observable",
            "vary_motion_axes",
            "安装位置仍无法完整求出；下一组不要只走直线或只原地转向，请组合前进、横移和转弯。",
        ),
        (
            "methods disagree",
            "improve_scene_and_motion",
            "不同解算方法不一致；请选择墙角、路沿等固定结构丰富的区域，低速平稳地重新采集。",
        ),
        (
            "lying/standing posture transition",
            "start_upright_before_arming",
            "本组包含趴卧或起身过程；请先让狗站稳，确认身高稳定后再武装录制。",
        ),
        (
            "does not remain in a standing posture",
            "remain_upright",
            "录制窗口内未持续保持正常站立；请全程站立、低速平稳重新采集。",
        ),
        (
            "does not begin with a stationary standing window",
            "hold_still_at_start",
            "开始片段未连续站稳；请在系统显示开始后先保持站立静止约 2 秒。",
        ),
        (
            "does not end with a stationary standing window",
            "hold_still_at_end",
            "结束时机器狗仍在运动；系统应继续等待连续停稳 2 秒后再封存。",
        ),
        (
            "total body rotation exceeds",
            "reduce_turning",
            "累计转向过多；下一组只做 3～4 个 30～60° 的小转弯，不要原地转圈或绕大圈。",
        ),
        (
            "holdout translation residual",
            "improve_scene_and_motion",
            "留出的独立片段位置误差过大；请避开树叶、人车等动态物体后重新采集。",
        ),
        (
            "holdout rotation residual",
            "improve_scene_and_motion",
            "留出的独立片段角度误差过大；请在固定结构丰富的场景低速平稳地重新采集。",
        ),
    )
    lowered = error.lower()
    for fragment, code, message in cases:
        if fragment in lowered:
            return {"code": code, "message": message}
    return {
        "code": "engineering_review",
        "message": "本组数据未通过质量门禁，原文件已保留；请交由工程人员查看详细原因后再采集。",
    }


def assess_capture(path: Path) -> Dict[str, Any]:
    """Assess one closed session and turn solver failures into field guidance."""

    path = Path(path)
    base: Dict[str, Any] = {
        "schema": CAPTURE_ASSESSMENT_SCHEMA,
        "capturePath": str(path.resolve()),
        "state": "needs_recapture",
    }
    try:
        capture = _load_capture(path)
        base.update(
            {
                "captureId": capture["metadata"]["captureId"],
                "captureSha256": capture["sha256"],
                "robotId": capture["metadata"]["robotId"],
                "sensorId": capture["metadata"]["sensorId"],
                "motion": _capture_motion_preview(capture),
            }
        )
        solved = solve_capture(path)
    except CalibrationSolveError as exc:
        detail = str(exc)
        base["failure"] = {"detail": detail, **_recapture_guidance(detail)}
        return base

    base.update(
        {
            "state": "accepted",
            "clock": solved["clock"],
            "observability": solved["observability"],
            "posture": solved["posture"],
            "solver": solved["solver"],
            "holdout": solved["holdout"],
            "nextAction": {
                "code": "capture_next_independent_session",
                "message": "本组合格。请完全结束本次采集后重新启动一组，并更换起步方向和动作顺序。",
            },
        }
    )
    return base


def assess_campaign(
    capture_paths: Sequence[Path],
    translation_survey_path: Optional[Path] = None,
) -> Dict[str, Any]:
    """Assess independent sessions before emitting a measured calibration."""

    assessments = [assess_capture(Path(path)) for path in capture_paths]
    accepted = [item for item in assessments if item.get("state") == "accepted"]
    hashes = [item.get("captureSha256") for item in accepted]
    identities = {
        (item.get("robotId"), item.get("sensorId")) for item in accepted
    }
    digest_input = "\n".join(sorted(str(value) for value in hashes)).encode("ascii")
    result: Dict[str, Any] = {
        "schema": CAMPAIGN_ASSESSMENT_SCHEMA,
        "campaignId": "mount-campaign-" + hashlib.sha256(digest_input).hexdigest()[:16],
        "state": "collecting",
        "captureCount": len(assessments),
        "acceptedCaptureCount": len(accepted),
        "requiredAcceptedCaptureCount": 3,
        "captures": assessments,
    }
    if len(identities) > 1:
        result["state"] = "identity_mismatch"
        result["nextAction"] = {
            "code": "check_robot_sensor_identity",
            "message": "合格数据不属于同一条机器狗和同一台雷达，请检查设备编号，不能混合解算。",
        }
        return result
    if len(hashes) != len(set(hashes)):
        result["state"] = "duplicate_capture"
        result["nextAction"] = {
            "code": "capture_new_independent_session",
            "message": "检测到重复文件；必须真正重新启动并采集新的独立一组。",
        }
        return result
    if len(accepted) < 3:
        remaining = 3 - len(accepted)
        result["nextAction"] = {
            "code": "capture_more_sessions",
            "message": "还需要 %d 组合格的独立采集；不合格组保留作审计，但不参与解算。" % remaining,
        }
        return result

    accepted_paths = [Path(item["capturePath"]) for item in accepted]
    if translation_survey_path is None:
        try:
            np, _ = _dependencies()
            solved_runs = [solve_capture(path) for path in accepted_paths]
            rotations = [run["transform"][:3, :3] for run in solved_runs]
            center = _mean_rotation(rotations)
            residuals = [
                math.degrees(_rotation_angle(center.T @ rotation))
                for rotation in rotations
            ]
            repeat_p95 = _percentile(residuals, 95.0)
            if repeat_p95 > 0.75:
                raise CalibrationSolveError(
                    "repeat-run mount rotation spread exceeds 0.75 degrees"
                )
            trajectory = np.stack(
                [run["transform"][:3, 3] for run in solved_runs]
            )
            result.update(
                {
                    "state": "awaiting_translation_survey",
                    "robotId": accepted[0]["robotId"],
                    "sensorId": accepted[0]["sensorId"],
                    "rotationPreview": {
                        "rotationXyzw": _rotation_quaternion(center),
                        "repeatP95Deg": repeat_p95,
                        "trajectoryTranslationCandidatesXyzM": [
                            [float(value) for value in row] for row in trajectory
                        ],
                        "translationWarning": (
                            "trajectory Z is not production-authoritative"
                        ),
                    },
                    "nextAction": {
                        "code": "complete_translation_survey",
                        "message": (
                            "三组角度数据一致；下一步按界面测量雷达中心相对四个髋关节轴中心的"
                            "前后、左右和上下距离，不能用平地行走强算安装高度。"
                        ),
                    },
                }
            )
            return result
        except CalibrationSolveError as exc:
            result["state"] = "sessions_disagree"
            result["failure"] = {"detail": str(exc), **_recapture_guidance(str(exc))}
            result["nextAction"] = {
                "code": "engineering_compare_sessions",
                "message": "各组合格但角度结果不一致，不能挑一组强行发布；请先比较场景和动作质量。",
            }
            return result
    try:
        solution = solve_mount_calibration(
            accepted_paths,
            Path(translation_survey_path),
        )
    except CalibrationSolveError as exc:
        result["state"] = "sessions_disagree"
        result["failure"] = {"detail": str(exc), **_recapture_guidance(str(exc))}
        result["nextAction"] = {
            "code": "engineering_compare_sessions",
            "message": "各组合格但彼此结果不一致，不能挑一组强行发布；请先比较场景和动作质量。",
        }
        return result

    result.update(
        {
            "state": "ready_to_solve",
            "robotId": accepted[0]["robotId"],
            "sensorId": accepted[0]["sensorId"],
            "solutionPreview": solution,
            "nextAction": {
                "code": "write_measured_solution",
                "message": "多组结果一致，可以封存实测外参；之后仍须用地面和固定结构做独立验证。",
            },
        }
    )
    return result


def _time_alignment(body, lidar, body_clock: ClockFit, lidar_clock: ClockFit):
    np, _ = _dependencies()
    body_t = np.asarray([body_clock.common_seconds(item["sourceStampNs"]) for item in body])
    lidar_t = np.asarray([lidar_clock.common_seconds(item["sourceStampNs"]) for item in lidar])
    body_speed = np.asarray(
        [np.linalg.norm(np.asarray(item["gyroscopeRadS"], dtype=float)) for item in body]
    )
    lidar_speed = np.asarray(
        [np.linalg.norm(np.asarray(item["angularVelocityRadS"], dtype=float)) for item in lidar]
    )
    start = max(float(body_t[0]), float(lidar_t[0])) + 0.3
    end = min(float(body_t[-1]), float(lidar_t[-1])) - 0.3
    if end - start < 10.0:
        raise CalibrationSolveError("clock overlap is shorter than 10 seconds")
    grid = np.arange(start, end, 0.02)
    body_profile = np.interp(grid, body_t, body_speed)
    body_center = body_profile - np.mean(body_profile)
    body_scale = float(np.std(body_center))
    if body_scale < 0.05:
        raise CalibrationSolveError("body angular excitation is too weak for time alignment")
    body_center /= body_scale

    candidates = np.arange(-0.250, 0.2501, 0.002)
    scores = []
    for offset in candidates:
        lidar_profile = np.interp(grid, lidar_t + offset, lidar_speed)
        lidar_center = lidar_profile - np.mean(lidar_profile)
        lidar_scale = float(np.std(lidar_center))
        if lidar_scale < 1.0e-6:
            scores.append(-1.0)
        else:
            scores.append(float(np.mean(body_center * (lidar_center / lidar_scale))))
    best_index = int(np.argmax(scores))
    best_score = float(scores[best_index])
    best_offset = float(candidates[best_index])
    alternatives = [
        score
        for index, score in enumerate(scores)
        if abs(float(candidates[index]) - best_offset) >= 0.030
    ]
    ambiguity_margin = best_score - max(alternatives)
    if best_score < 0.55:
        raise CalibrationSolveError("body/LiDAR clock correlation is below 0.55")
    if ambiguity_margin < 0.003:
        raise CalibrationSolveError("body/LiDAR clock offset is ambiguous")
    return {
        "bodyTimes": body_t,
        "lidarTimes": lidar_t + best_offset,
        "refinedLidarOffsetS": best_offset,
        "angularSpeedCorrelation": best_score,
        "ambiguityMargin": ambiguity_margin,
    }


def _interpolate_body(body, body_times, query_time: float):
    np, _ = _dependencies()
    upper = int(np.searchsorted(body_times, query_time, side="right"))
    if upper <= 0 or upper >= len(body):
        raise CalibrationSolveError("body interpolation query is out of range")
    lower = upper - 1
    interval = float(body_times[upper] - body_times[lower])
    if interval <= 0.0 or interval > 0.12:
        raise CalibrationSolveError("body trajectory has a timestamp gap over 120 ms")
    fraction = (query_time - float(body_times[lower])) / interval
    position_a = np.asarray(body[lower]["positionM"], dtype=float)
    position_b = np.asarray(body[upper]["positionM"], dtype=float)
    rotation_a = _rpy_rotation(body[lower]["rpyRad"])
    rotation_b = _rpy_rotation(body[upper]["rpyRad"])
    return _transform(
        _slerp(rotation_a, rotation_b, fraction),
        position_a + fraction * (position_b - position_a),
    )


def _keyframe_indices(body_poses) -> List[int]:
    selected = [0]
    anchor = body_poses[0]
    for index in range(1, len(body_poses)):
        relative = _invert(anchor) @ body_poses[index]
        translation = float(sum(value * value for value in relative[:3, 3]) ** 0.5)
        rotation = _rotation_angle(relative[:3, :3])
        if translation >= 0.05 or rotation >= math.radians(3.0):
            selected.append(index)
            anchor = body_poses[index]
    if selected[-1] != len(body_poses) - 1:
        selected.append(len(body_poses) - 1)
    return selected


def _observability(body_poses, lidar_poses) -> Dict[str, Any]:
    np, cv2 = _dependencies()
    indices = _keyframe_indices(body_poses)
    if len(indices) < 12:
        raise CalibrationSolveError("fewer than 12 motion keyframes")
    axes = []
    translation_design = []
    total_rotation = 0.0
    total_translation = 0.0
    for first, second in zip(indices, indices[1:]):
        relative = _invert(body_poses[first]) @ body_poses[second]
        rotation_vector, _ = cv2.Rodrigues(relative[:3, :3])
        vector = rotation_vector.reshape(3)
        angle = float(np.linalg.norm(vector))
        if angle >= math.radians(1.0):
            axes.append(vector)
            translation_design.append(relative[:3, :3] - np.eye(3))
        total_rotation += angle
        total_translation += float(np.linalg.norm(relative[:3, 3]))
    if total_rotation < math.radians(120.0):
        raise CalibrationSolveError("total body rotation is below 120 degrees")
    if total_rotation > math.radians(720.0):
        raise CalibrationSolveError("total body rotation exceeds 720 degrees")
    if total_translation < 1.0:
        raise CalibrationSolveError("total body translation is below 1 metre")
    if len(axes) < 6:
        raise CalibrationSolveError("too few rotated keyframe intervals")
    axis_singular = np.linalg.svd(np.stack(axes), compute_uv=False)
    axis_ratio = float(axis_singular[-1] / axis_singular[0])
    if axis_ratio < 0.02:
        raise CalibrationSolveError(
            "rotation axes are nearly parallel; add pitch/roll excitation"
        )
    design = np.vstack(translation_design)
    singular = np.linalg.svd(design, compute_uv=False)
    rank = int(np.linalg.matrix_rank(design, tol=1.0e-6))
    condition = float(singular[0] / singular[-1]) if singular[-1] > 0.0 else math.inf
    # Report the apparent translation rank, but do not use it to authorize a
    # 3-D lever arm.  Small gait roll/pitch can make this matrix numerically
    # full rank while the corresponding body-odometry translation is far too
    # noisy to recover the vertical mount offset.  Production translation is
    # supplied by a separately sealed physical survey.
    return {
        "sampleCount": len(body_poses),
        "keyframeCount": len(indices),
        "durationS": None,
        "totalRotationDeg": math.degrees(total_rotation),
        "totalTranslationM": total_translation,
        "rotationAxisSingularValues": [float(value) for value in axis_singular],
        "rotationAxisRatio": axis_ratio,
        "translationRank": rank,
        "translationCondition": condition,
    }


def _solve_methods(body_poses, lidar_poses) -> Tuple[Any, Dict[str, Any]]:
    np, cv2 = _dependencies()
    methods = {
        "PARK": cv2.CALIB_HAND_EYE_PARK,
        "TSAI": cv2.CALIB_HAND_EYE_TSAI,
        "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
        "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
    }
    robot_rotations = [pose[:3, :3] for pose in body_poses]
    robot_translations = [pose[:3, 3].reshape(3, 1) for pose in body_poses]
    target_to_lidar = [_invert(pose) for pose in lidar_poses]
    target_rotations = [pose[:3, :3] for pose in target_to_lidar]
    target_translations = [pose[:3, 3].reshape(3, 1) for pose in target_to_lidar]
    solutions: Dict[str, Any] = {}
    failures: Dict[str, str] = {}
    for name, method in methods.items():
        try:
            rotation, translation = cv2.calibrateHandEye(
                robot_rotations,
                robot_translations,
                target_rotations,
                target_translations,
                method=method,
            )
            transform = _transform(rotation, translation)
            if not np.all(np.isfinite(transform)) or abs(np.linalg.det(rotation) - 1.0) > 1.0e-3:
                raise ValueError("non-finite or non-rigid result")
            solutions[name] = transform
        except Exception as exc:  # OpenCV uses several exception types here.
            failures[name] = str(exc)
    # Daniilidis translation is numerically unstable on the real, near-planar
    # trajectories even when PARK/TSAI/HORAUD agree on rotation.  Translation
    # is not being estimated from this step, so consensus is deliberately
    # rotational: PARK plus at least two other methods must agree within 1 deg.
    if "PARK" not in solutions or len(solutions) < 3:
        raise CalibrationSolveError("fewer than three valid hand-eye rotation methods")
    consensus = None
    names = sorted(solutions)
    for size in range(len(names), 2, -1):
        for candidate in combinations(names, size):
            if "PARK" not in candidate:
                continue
            rotation_spread = max(
                math.degrees(
                    _rotation_angle(
                        solutions["PARK"][:3, :3].T
                        @ solutions[name][:3, :3]
                    )
                )
                for name in candidate
            )
            if rotation_spread <= 1.0:
                translation_spread = max(
                    float(
                        np.linalg.norm(
                            solutions[name][:3, 3] - solutions["PARK"][:3, 3]
                        )
                    )
                    for name in candidate
                )
                consensus = (candidate, translation_spread, rotation_spread)
                break
        if consensus is not None:
            break
    if consensus is None:
        raise CalibrationSolveError("hand-eye rotation methods disagree beyond safe limits")
    consensus_names, translation_spread, rotation_spread = consensus
    primary_name = "PARK"
    primary = solutions[primary_name].copy()
    primary[:3, :3] = _mean_rotation(
        [solutions[name][:3, :3] for name in consensus_names]
    )
    outlier_names = sorted(set(names) - set(consensus_names))
    return primary, {
        "library": "OpenCV",
        "libraryVersion": str(cv2.__version__),
        "primaryMethod": primary_name,
        "methods": names,
        "consensusMethods": list(consensus_names),
        "outlierMethods": outlier_names,
        "failedMethods": failures,
        "methodTranslationSpreadM": translation_spread,
        "methodRotationSpreadDeg": rotation_spread,
        "solutions": {
            name: {
                "translationXyzM": [float(value) for value in transform[:3, 3]],
                "rotationXyzw": _rotation_quaternion(transform[:3, :3]),
            }
            for name, transform in sorted(solutions.items())
        },
    }


def _holdout_metrics(body_poses, lidar_poses, mount_transform) -> Dict[str, float]:
    np, _ = _dependencies()
    worlds = [
        body @ mount_transform @ _invert(lidar)
        for body, lidar in zip(body_poses, lidar_poses)
    ]
    mean_rotation = _mean_rotation([value[:3, :3] for value in worlds])
    median_translation = np.median(
        np.stack([value[:3, 3] for value in worlds]), axis=0
    )
    translation = [
        float(np.linalg.norm(value[:3, 3] - median_translation)) for value in worlds
    ]
    rotation = [
        math.degrees(_rotation_angle(mean_rotation.T @ value[:3, :3]))
        for value in worlds
    ]
    return {
        "translationP95M": _percentile(translation, 95.0),
        "rotationP95Deg": _percentile(rotation, 95.0),
        "translationMaxM": max(translation),
        "rotationMaxDeg": max(rotation),
    }


def solve_capture(path: Path) -> Dict[str, Any]:
    np, _ = _dependencies()
    capture = _load_capture(path)
    body = capture["body"]
    lidar = capture["lidar"]
    posture = _posture_quality(body)
    body_clock = _fit_clock(body, "body")
    lidar_clock = _fit_clock(lidar, "lidar")
    alignment = _time_alignment(body, lidar, body_clock, lidar_clock)
    body_times = alignment.pop("bodyTimes")
    lidar_times = alignment.pop("lidarTimes")

    body_poses = []
    lidar_poses = []
    paired_times = []
    for item, aligned_time in zip(lidar, lidar_times):
        if aligned_time <= body_times[0] or aligned_time >= body_times[-1]:
            continue
        body_poses.append(_interpolate_body(body, body_times, float(aligned_time)))
        lidar_poses.append(
            _transform(
                _quaternion_rotation(item["quaternionXyzw"]),
                item["positionM"],
            )
        )
        paired_times.append(float(aligned_time))
    if len(body_poses) < 60:
        raise CalibrationSolveError("fewer than 60 synchronized poses")
    observability = _observability(body_poses, lidar_poses)
    observability["durationS"] = paired_times[-1] - paired_times[0]

    keyframes = _keyframe_indices(body_poses)
    training = [index for number, index in enumerate(keyframes) if number % 5 != 0]
    holdout = [index for number, index in enumerate(keyframes) if number % 5 == 0]
    if len(training) < 10 or len(holdout) < 3:
        raise CalibrationSolveError("not enough train/holdout keyframes")
    mount, method_metrics = _solve_methods(
        [body_poses[index] for index in training],
        [lidar_poses[index] for index in training],
    )
    holdout_metrics = _holdout_metrics(
        [body_poses[index] for index in holdout],
        [lidar_poses[index] for index in holdout],
        mount,
    )
    if holdout_metrics["rotationP95Deg"] > 1.5:
        raise CalibrationSolveError("holdout rotation residual exceeds 1.5 degrees")
    return {
        "captureId": capture["metadata"]["captureId"],
        "capturePath": capture["path"],
        "captureSha256": capture["sha256"],
        "robotId": capture["metadata"]["robotId"],
        "sensorId": capture["metadata"]["sensorId"],
        "transform": mount,
        "trajectoryTranslationRole": (
            "diagnostic XY cross-check only; never used as production Z"
        ),
        "clock": {
            "body": body_clock.summary(),
            "lidar": lidar_clock.summary(),
            **alignment,
        },
        "observability": observability,
        "posture": posture,
        "solver": method_metrics,
        "holdout": holdout_metrics,
    }


def solve_mount_calibration(
    capture_paths: Sequence[Path],
    translation_survey_path: Path,
) -> Dict[str, Any]:
    np, _ = _dependencies()
    if len(capture_paths) < 3:
        raise CalibrationSolveError("at least three independent captures are required")
    runs = [solve_capture(Path(path)) for path in capture_paths]
    robot_ids = {run["robotId"] for run in runs}
    sensor_ids = {run["sensorId"] for run in runs}
    capture_ids = {run["captureId"] for run in runs}
    if len(robot_ids) != 1 or len(sensor_ids) != 1:
        raise CalibrationSolveError("captures do not belong to one robot and sensor")
    if len(capture_ids) != len(runs):
        raise CalibrationSolveError("duplicate capture_id is not independent evidence")

    transforms = [run.pop("transform") for run in runs]
    consensus_rotation = _mean_rotation([value[:3, :3] for value in transforms])
    trajectory_translation = np.median(
        np.stack([value[:3, 3] for value in transforms]), axis=0
    )
    trajectory_xy_spread = [
        float(np.linalg.norm(value[:2, 3] - trajectory_translation[:2]))
        for value in transforms
    ]
    rotation_spread = [
        math.degrees(_rotation_angle(consensus_rotation.T @ value[:3, :3]))
        for value in transforms
    ]
    trajectory_xy_repeat_p95 = _percentile(trajectory_xy_spread, 95.0)
    rotation_p95 = _percentile(rotation_spread, 95.0)
    if rotation_p95 > 0.75:
        raise CalibrationSolveError("repeat-run mount rotation spread exceeds 0.75 degrees")

    robot_id = next(iter(robot_ids))
    sensor_id = next(iter(sensor_ids))
    survey = _load_translation_survey(
        Path(translation_survey_path),
        robot_id=robot_id,
        sensor_id=sensor_id,
    )
    surveyed_translation = np.asarray(survey["translationXyzM"], dtype=float)
    trajectory_xy_survey_residual = float(
        np.linalg.norm(trajectory_translation[:2] - surveyed_translation[:2])
    )
    # Body odometry translation and the sensor-only FAST-LIO trajectory do not
    # share a production-grade translational reference.  Their XY comparison is
    # useful for spotting a gross sign/datum mistake, but it is not allowed to
    # reject a repeatable physical survey.  Independent fixed-structure point
    # cloud validation remains the authoritative translation gate.
    trajectory_xy_check_passed = trajectory_xy_survey_residual <= 0.08
    trajectory_xy_repeat_check_passed = trajectory_xy_repeat_p95 <= 0.04

    return {
        "schema": SOLUTION_SCHEMA,
        "state": "measured",
        "generatedAt": datetime.now(timezone.utc).isoformat().replace("+00:00", "Z"),
        "robotId": robot_id,
        "sensorId": sensor_id,
        "method": (
            "multi-session OpenCV hand-eye rotation plus repeated physical "
            "hip-axis-datum translation survey"
        ),
        "transform": {
            "parent_frame": "base_link",
            "child_frame": "lidar_link",
            "translation_xyz_m": [float(value) for value in surveyed_translation],
            "rotation_xyzw": _rotation_quaternion(consensus_rotation),
        },
        "translationSurvey": survey,
        "trajectoryTranslationCrossCheck": {
            "role": "XY consistency check only; Z is structurally untrusted",
            "medianCandidateXyzM": [float(value) for value in trajectory_translation],
            "repeatXyP95M": trajectory_xy_repeat_p95,
            "surveyXyResidualM": trajectory_xy_survey_residual,
            "advisoryRepeatThresholdM": 0.04,
            "advisorySurveyResidualThresholdM": 0.08,
            "repeatCheckPassed": trajectory_xy_repeat_check_passed,
            "surveyCheckPassed": trajectory_xy_check_passed,
            "productionGate": False,
        },
        "quality": {
            "captureCount": len(runs),
            "repeatRotationP95Deg": rotation_p95,
            "maximumHoldoutRotationP95Deg": max(
                run["holdout"]["rotationP95Deg"] for run in runs
            ),
            "translationSurveyRepeatP95M": survey["repeatP95M"],
            "translationSurveyUncertaintyM": survey["uncertaintyM"],
            "trajectoryTranslationXyRepeatP95M": trajectory_xy_repeat_p95,
            "trajectoryTranslationXySurveyResidualM": trajectory_xy_survey_residual,
        },
        "runs": runs,
        "validation": {
            "productionAuthorized": False,
            "reason": (
                "Fit, holdout, and repeatability passed; independent ground and "
                "fixed-structure validation is still required"
            ),
            "requiredEvidence": [
                "ground_plane_residual",
                "fixed_structure_repeatability",
                "engineering_approval",
            ],
        },
    }


def write_solution(
    capture_paths: Sequence[Path],
    output_path: Path,
    translation_survey_path: Path,
) -> Dict[str, Any]:
    output_path = Path(output_path)
    temporary = output_path.with_name(".%s.inprogress" % output_path.name)
    checksum_path = output_path.with_name(output_path.name + ".sha256")
    checksum_temporary = checksum_path.with_name(".%s.inprogress" % checksum_path.name)
    for path in (output_path, temporary, checksum_path, checksum_temporary):
        if path.exists():
            raise CalibrationSolveError("output already exists: %s" % path)
    result = solve_mount_calibration(capture_paths, translation_survey_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with temporary.open("x", encoding="utf-8") as handle:
        json.dump(result, handle, ensure_ascii=False, sort_keys=True, indent=2)
        handle.write("\n")
        handle.flush()
        os.fsync(handle.fileno())
    temporary.replace(output_path)
    output_path.chmod(0o444)
    checksum = _sha256_file(output_path)
    with checksum_temporary.open("x", encoding="ascii") as handle:
        handle.write("%s  %s\n" % (checksum, output_path.name))
        handle.flush()
        os.fsync(handle.fileno())
    checksum_temporary.replace(checksum_path)
    checksum_path.chmod(0o444)
    return result
