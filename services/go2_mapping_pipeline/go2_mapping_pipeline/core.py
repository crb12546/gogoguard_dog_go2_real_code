"""Reproducible GLIM mapping jobs and immutable review-map publication.

This module intentionally contains no ROS imports.  It launches pinned command
line tools with argument arrays, records every input and command, and only
publishes outputs after structural and trajectory validation.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import shutil
import stat
import subprocess
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

from .overview import (
    OVERVIEW_DISPLAY_EXPONENT,
    OverviewError,
    SiteOverviewPlan,
    potree_input_pipeline,
)
from .map_quality import MapQualityError, MapQualityPolicy, build_map_quality_bundle
from .route_registration import (
    RouteRegistrationError,
    register_reference_route,
    validate_map_reference_route,
)


IDENTIFIER = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
SHA256 = re.compile(r"^[0-9a-f]{64}$")
GLIM_REQUIRED_CONFIG = (
    "config.json",
    "config_ros.json",
    "config_sensors.json",
    "config_preprocess.json",
    "config_logging.json",
    "config_viewer.json",
    "config_odometry_cpu.json",
    "config_sub_mapping_cpu.json",
    "config_global_mapping_cpu.json",
    "config_odometry_gpu.json",
    "config_sub_mapping_gpu.json",
    "config_global_mapping_gpu.json",
)


class PipelineError(ValueError):
    """Raised when a mapping job would be ambiguous or unsafe."""


class MapQualityGateRejected(PipelineError):
    """Raised after diagnostics are sealed for a rejected map export."""


def _identifier(value: str, label: str) -> str:
    normalized = str(value).strip()
    if not IDENTIFIER.fullmatch(normalized):
        raise PipelineError("invalid %s: %r" % (label, value))
    return normalized


def _site_id(value: str) -> str:
    normalized = str(value).strip()
    if (
        not normalized
        or len(normalized) > 128
        or normalized in {".", ".."}
        or "/" in normalized
        or "\\" in normalized
        or any(ord(character) < 32 for character in normalized)
    ):
        raise PipelineError("invalid site_id: %r" % value)
    return normalized


def _hash(value: str, label: str) -> str:
    normalized = str(value).strip().lower()
    if not SHA256.fullmatch(normalized):
        raise PipelineError("%s must be a SHA-256 digest" % label)
    return normalized


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        while True:
            chunk = handle.read(1024 * 1024)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def _canonical_json(value: Any) -> bytes:
    return json.dumps(
        value,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")


def _atomic_json(path: Path, payload: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(
        prefix=".%s." % path.name,
        dir=str(path.parent),
    )
    temporary_path = Path(temporary)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, ensure_ascii=False, sort_keys=True, indent=2)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(str(temporary_path), str(path))
    finally:
        if temporary_path.exists():
            temporary_path.unlink()


def _append_event(root: Path, stage: str, state: str, **details: Any) -> None:
    """Append one durable, machine-readable mapping factory event."""

    path = Path(root) / "logs" / "events.jsonl"
    path.parent.mkdir(parents=True, exist_ok=True)
    event = {
        "schema": "go2.mapping_factory_event.v1",
        "occurredAt": time.time(),
        "stage": str(stage),
        "state": str(state),
        "details": details,
    }
    with path.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(event, ensure_ascii=False, sort_keys=True) + "\n")
        stream.flush()
        os.fsync(stream.fileno())


def _jsonc_without_comments(text: str) -> str:
    result: List[str] = []
    index = 0
    in_string = False
    escaped = False
    while index < len(text):
        character = text[index]
        following = text[index + 1] if index + 1 < len(text) else ""
        if in_string:
            result.append(character)
            if escaped:
                escaped = False
            elif character == "\\":
                escaped = True
            elif character == '"':
                in_string = False
            index += 1
            continue
        if character == '"':
            in_string = True
            result.append(character)
            index += 1
            continue
        if character == "/" and following == "/":
            index += 2
            while index < len(text) and text[index] not in "\r\n":
                index += 1
            continue
        if character == "/" and following == "*":
            end = text.find("*/", index + 2)
            if end < 0:
                raise PipelineError("unterminated block comment in GLIM config")
            result.append("\n" * text[index : end + 2].count("\n"))
            index = end + 2
            continue
        result.append(character)
        index += 1
    if in_string:
        raise PipelineError("unterminated string in GLIM config")
    return "".join(result)


def _read_jsonc(path: Path) -> Dict[str, Any]:
    try:
        value = json.loads(_jsonc_without_comments(path.read_text(encoding="utf-8")))
    except (OSError, ValueError) as exc:
        raise PipelineError("invalid GLIM config %s: %s" % (path, exc))
    if not isinstance(value, dict):
        raise PipelineError("GLIM config must be an object: %s" % path)
    return value


def _write_json(path: Path, value: Mapping[str, Any]) -> None:
    path.write_text(
        json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2) + "\n",
        encoding="utf-8",
    )


def _regular_files(root: Path) -> Iterable[Path]:
    for path in sorted(root.rglob("*")):
        if path.is_symlink():
            raise PipelineError("mapping input contains a symlink: %s" % path)
        if path.is_file():
            yield path
        elif not path.is_dir():
            raise PipelineError("mapping input contains a special file: %s" % path)


def _directory_identity(root: Path) -> Dict[str, Any]:
    files = [
        {
            "path": path.relative_to(root).as_posix(),
            "size": path.stat().st_size,
            "sha256": _sha256_file(path),
        }
        for path in _regular_files(root)
    ]
    return {
        "files": files,
        "fileSetHash": hashlib.sha256(_canonical_json(files)).hexdigest(),
    }


def _copy_regular_tree(source: Path, destination: Path) -> None:
    source = Path(source).resolve()
    if not source.is_dir():
        raise PipelineError("source directory does not exist: %s" % source)
    if destination.exists():
        raise PipelineError("destination already exists: %s" % destination)
    shutil.copytree(str(source), str(destination), symlinks=False)
    # The destination is the provenance boundary; copied output must no longer
    # contain links into a mutable install or capture directory.
    list(_regular_files(destination))


def _make_regular_tree_owner_writable(root: Path) -> None:
    """Make a copied work tree editable without changing its source modes."""
    for path in [root, *sorted(root.rglob("*"))]:
        if path.is_symlink():
            raise PipelineError("mapping input contains a symlink: %s" % path)
        mode = stat.S_IMODE(path.stat().st_mode)
        if path.is_dir():
            path.chmod(mode | stat.S_IRUSR | stat.S_IWUSR | stat.S_IXUSR)
        elif path.is_file():
            path.chmod(mode | stat.S_IRUSR | stat.S_IWUSR)


def _seal_regular_tree(root: Path) -> None:
    """Remove write bits after a task-specific config has been materialized."""
    paths = [*sorted(root.rglob("*"), reverse=True), root]
    for path in paths:
        if path.is_symlink():
            raise PipelineError("mapping output contains a symlink: %s" % path)
        mode = stat.S_IMODE(path.stat().st_mode)
        path.chmod(mode & ~(stat.S_IWUSR | stat.S_IWGRP | stat.S_IWOTH))


def _validate_xyz_comparison_ply(path: Path, expected_point_count: int) -> None:
    """Validate the exact binary XYZ PLY emitted by the native extractor."""
    if path.is_symlink() or not path.is_file():
        raise PipelineError("comparison cloud must be a regular PLY file")
    if expected_point_count < 1 or expected_point_count > 1_000_000_000:
        raise PipelineError("comparison cloud point count is unsafe")
    with path.open("rb") as handle:
        header_lines = []
        for _ in range(32):
            line = handle.readline(512)
            if not line or len(line) >= 512:
                raise PipelineError("comparison PLY header is incomplete")
            try:
                decoded = line.decode("ascii").rstrip("\r\n")
            except UnicodeDecodeError:
                raise PipelineError("comparison PLY header is not ASCII")
            header_lines.append(decoded)
            if decoded == "end_header":
                break
        if not header_lines or header_lines[-1] != "end_header":
            raise PipelineError("comparison PLY has no end_header")
        payload_offset = handle.tell()
    required_lines = {
        "ply",
        "format binary_little_endian 1.0",
        "comment frame map",
        "property float x",
        "property float y",
        "property float z",
        "end_header",
    }
    if not required_lines <= set(header_lines):
        raise PipelineError("comparison PLY violates the map-frame XYZ contract")
    vertex_lines = [line for line in header_lines if line.startswith("element vertex ")]
    if vertex_lines != ["element vertex %d" % expected_point_count]:
        raise PipelineError("comparison PLY vertex count does not match its record")
    expected_size = payload_offset + expected_point_count * 12
    if path.stat().st_size != expected_size:
        raise PipelineError("comparison PLY binary payload size is invalid")


def _comparison_cloud_sources(
    observations: Mapping[str, Any],
    observations_path: Path,
) -> List[Dict[str, Any]]:
    sessions = observations.get("sessions")
    records = observations.get("comparisonClouds")
    if not isinstance(sessions, list) or not isinstance(records, list):
        raise PipelineError("stability observations have no per-pass comparison clouds")
    session_ids = {
        str(record.get("acquisitionId", ""))
        for record in sessions
        if isinstance(record, Mapping)
    }
    if not session_ids or any(not IDENTIFIER.fullmatch(value) for value in session_ids):
        raise PipelineError("stability observations contain unsafe acquisition ids")
    root = observations_path.parent / "comparison_clouds"
    if root.is_symlink() or not root.is_dir():
        raise PipelineError("comparison cloud directory is unavailable")
    parsed: List[Dict[str, Any]] = []
    seen = set()
    for record in records:
        if not isinstance(record, Mapping) or set(record) != {
            "acquisitionId",
            "path",
            "frame",
            "pointCount",
        }:
            raise PipelineError("comparison cloud record is incomplete")
        acquisition_id = str(record.get("acquisitionId", ""))
        relative_text = str(record.get("path", ""))
        if (
            acquisition_id not in session_ids
            or acquisition_id in seen
            or relative_text != acquisition_id + ".ply"
            or record.get("frame") != "map"
        ):
            raise PipelineError("comparison cloud does not match its acquisition pass")
        try:
            point_count = int(record.get("pointCount"))
        except (TypeError, ValueError):
            raise PipelineError("comparison cloud point count is invalid")
        source = (root / relative_text).resolve()
        try:
            source.relative_to(root.resolve())
        except ValueError:
            raise PipelineError("comparison cloud path escapes its artifact root")
        _validate_xyz_comparison_ply(source, point_count)
        parsed.append(
            {
                "acquisitionId": acquisition_id,
                "source": source,
                "pointCount": point_count,
                "sourcePlySha256": _sha256_file(source),
            }
        )
        seen.add(acquisition_id)
    if seen != session_ids:
        raise PipelineError("every acquisition pass must have one comparison cloud")
    return sorted(parsed, key=lambda item: item["acquisitionId"])


def _dynamic_map_artifacts(
    observations: Mapping[str, Any],
    observations_path: Path,
) -> Dict[str, Dict[str, Any]]:
    records = observations.get("artifacts")
    if not isinstance(records, Mapping) or set(records) != {"cleanMap", "dynamicMap"}:
        raise PipelineError("dynamic map observations have no exact artifact set")
    root = observations_path.parent / "dynamic_map"
    if root.is_symlink() or not root.is_dir():
        raise PipelineError("dynamic map artifact directory is unavailable")
    parsed: Dict[str, Dict[str, Any]] = {}
    for name, expected_path in (
        ("cleanMap", "clean_map.pcd"),
        ("dynamicMap", "dynamic_map.pcd"),
    ):
        record = records.get(name)
        if not isinstance(record, Mapping):
            raise PipelineError("dynamic map artifact record is missing")
        try:
            point_count = int(record.get("pointCount"))
        except (TypeError, ValueError):
            raise PipelineError("dynamic map artifact point count is invalid")
        if (
            record.get("path") != expected_path
            or record.get("frame") != "map"
            or point_count < 0
            or not SHA256.fullmatch(str(record.get("sha256", "")))
        ):
            raise PipelineError("dynamic map artifact contract is invalid: %s" % name)
        path = (root / expected_path).resolve()
        try:
            path.relative_to(root.resolve())
        except ValueError:
            raise PipelineError("dynamic map artifact escapes its root")
        if path.is_symlink() or not path.is_file():
            raise PipelineError("dynamic map artifact is unavailable: %s" % name)
        digest = _sha256_file(path)
        if digest != record["sha256"]:
            raise PipelineError("dynamic map artifact hash mismatch: %s" % name)
        parsed[name] = {
            "path": path,
            "pointCount": point_count,
            "sha256": digest,
        }
    return parsed


@dataclass(frozen=True)
class SensorInternalCalibration:
    """MID360 internal IMU -> LiDAR transform used by GLIM.

    This is not the slanted base_link -> lidar_link mount transform.  Requiring
    an explicit validated record prevents a mount angle from being inserted
    into GLIM's internal sensor calibration by mistake.
    """

    calibration_id: str
    t_lidar_imu_tum: Tuple[float, float, float, float, float, float, float]
    source: Any
    validated: bool

    def __post_init__(self) -> None:
        _identifier(self.calibration_id, "sensor calibration id")
        if not self.validated:
            raise PipelineError("T_lidar_imu must be explicitly validated")
        if isinstance(self.source, Mapping):
            if not self.source:
                raise PipelineError("sensor calibration source is required")
        elif not str(self.source).strip():
            raise PipelineError("sensor calibration source is required")
        if len(self.t_lidar_imu_tum) != 7:
            raise PipelineError("T_lidar_imu must contain seven TUM values")
        values = tuple(float(value) for value in self.t_lidar_imu_tum)
        if not all(math.isfinite(value) for value in values):
            raise PipelineError("T_lidar_imu values must be finite")
        quaternion_norm = math.sqrt(sum(value * value for value in values[3:]))
        if abs(quaternion_norm - 1.0) > 1.0e-3:
            raise PipelineError("T_lidar_imu quaternion must be normalized")

    def to_dict(self) -> Dict[str, Any]:
        return {
            "schema": "go2.sensor_internal_calibration.v1",
            "calibrationId": self.calibration_id,
            "transform": {
                "name": "T_lidar_imu",
                "meaning": "p_lidar = T_lidar_imu * p_imu",
                "parentFrame": "lidar_link",
                "childFrame": "lidar_imu",
                "tum": [float(value) for value in self.t_lidar_imu_tum],
            },
            "source": (
                dict(self.source)
                if isinstance(self.source, Mapping)
                else str(self.source)
            ),
            "validated": True,
        }

    @classmethod
    def from_file(cls, path: Path) -> "SensorInternalCalibration":
        try:
            payload = json.loads(Path(path).read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise PipelineError("invalid sensor calibration file: %s" % exc)
        if (
            not isinstance(payload, dict)
            or payload.get("schema") != "go2.sensor_internal_calibration.v1"
        ):
            raise PipelineError("unsupported sensor calibration schema")
        transform = payload.get("transform")
        if not isinstance(transform, dict):
            raise PipelineError("sensor calibration has no transform")
        if transform.get("parentFrame") not in {None, "lidar_link"}:
            raise PipelineError("sensor calibration parent must be lidar_link")
        if transform.get("childFrame") not in {None, "lidar_imu"}:
            raise PipelineError("sensor calibration child must be lidar_imu")
        tum = transform.get("tum")
        if not isinstance(tum, list) or len(tum) != 7:
            raise PipelineError("sensor calibration transform must be TUM[7]")
        return cls(
            calibration_id=str(payload.get("calibrationId", "")),
            t_lidar_imu_tum=tuple(float(value) for value in tum),
            source=payload.get("source", ""),
            validated=payload.get("validated") is True,
        )

    @property
    def sha256(self) -> str:
        return hashlib.sha256(_canonical_json(self.to_dict())).hexdigest()


class GlimConfigBuilder:
    def __init__(
        self,
        base_config_dir: Path,
        *,
        glim_commit: str,
        glim_ros2_commit: str,
    ):
        self.base_config_dir = Path(base_config_dir).resolve()
        self.glim_commit = _identifier(glim_commit, "GLIM commit")
        self.glim_ros2_commit = _identifier(glim_ros2_commit, "GLIM ROS2 commit")
        missing = [
            name
            for name in GLIM_REQUIRED_CONFIG
            if not (self.base_config_dir / name).is_file()
        ]
        if missing:
            raise PipelineError("GLIM base config is incomplete: %s" % missing)

    def build(
        self,
        destination: Path,
        calibration: SensorInternalCalibration,
        *,
        compute_profile: str = "cpu",
        points_topic: str = "/livox/lidar",
        imu_topic: str = "/livox/imu",
    ) -> Dict[str, Any]:
        if compute_profile not in {"cpu", "gpu"}:
            raise PipelineError("compute_profile must be cpu or gpu")
        if not points_topic.startswith("/") or not imu_topic.startswith("/"):
            raise PipelineError("GLIM input topics must be absolute ROS topic names")
        destination = Path(destination)
        _copy_regular_tree(self.base_config_dir, destination)
        # Installations are deliberately sealed read-only.  A mapping job gets
        # a private writable copy, which is sealed again after all per-job
        # parameters and provenance have been written.
        _make_regular_tree_owner_writable(destination)

        global_config = _read_jsonc(destination / "config.json")
        global_section = global_config.get("global")
        if not isinstance(global_section, dict):
            raise PipelineError("config.json has no global section")
        global_section.update(
            {
                "config_odometry": "config_odometry_%s.json" % compute_profile,
                "config_sub_mapping": "config_sub_mapping_%s.json" % compute_profile,
                "config_global_mapping": "config_global_mapping_%s.json" % compute_profile,
            }
        )
        _write_json(destination / "config.json", global_config)

        ros_config = _read_jsonc(destination / "config_ros.json")
        ros_section = ros_config.get("glim_ros")
        if not isinstance(ros_section, dict):
            raise PipelineError("config_ros.json has no glim_ros section")
        ros_section.update(
            {
                "enable_local_mapping": True,
                "enable_global_mapping": True,
                "keep_raw_points": False,
                "acc_scale": 9.80665,
                "imu_topic": imu_topic,
                "points_topic": points_topic,
                "imu_frame_id": "lidar_imu",
                "lidar_frame_id": "lidar_link",
                "base_frame_id": "base_link",
                "odom_frame_id": "odom",
                "map_frame_id": "map",
                "publish_imu2lidar": False,
                # Offline batch processing must not spend GPU/CPU on UI and
                # must not require a display server.
                "extension_modules": [],
            }
        )
        _write_json(destination / "config_ros.json", ros_config)

        sensor_config = _read_jsonc(destination / "config_sensors.json")
        sensor_section = sensor_config.get("sensors")
        if not isinstance(sensor_section, dict):
            raise PipelineError("config_sensors.json has no sensors section")
        sensor_section.update(
            {
                "T_lidar_imu": [
                    float(value) for value in calibration.t_lidar_imu_tum
                ],
                "intensity_field": "intensity",
                "ring_field": "",
                "global_shutter_lidar": False,
                "autoconf_perpoint_times": True,
                "autoconf_prefer_frame_time": False,
            }
        )
        _write_json(destination / "config_sensors.json", sensor_config)

        configured_identity = _directory_identity(destination)
        manifest = {
            "schema": "go2.glim_config.v1",
            "createdAt": time.time(),
            "glimCommit": self.glim_commit,
            "glimRos2Commit": self.glim_ros2_commit,
            "computeProfile": compute_profile,
            "pointsTopic": points_topic,
            "pointsType": "sensor_msgs/msg/PointCloud2",
            "imuTopic": imu_topic,
            "imuType": "sensor_msgs/msg/Imu",
            "sensorInternalCalibration": calibration.to_dict(),
            "sensorInternalCalibrationHash": calibration.sha256,
            "configFileSetHash": configured_identity["fileSetHash"],
        }
        _write_json(destination / "go2_config_manifest.json", manifest)
        _seal_regular_tree(destination)
        return manifest


def _bag_topics(metadata: str) -> Tuple[Dict[str, str], Dict[str, int]]:
    topics: Dict[str, str] = {}
    message_counts: Dict[str, int] = {}
    blocks = re.split(r"(?m)^\s*-\s+topic_metadata:\s*$", metadata)[1:]
    for block in blocks:
        name_match = re.search(r"(?m)^\s+name:\s*['\"]?([^'\"\s]+)", block)
        type_match = re.search(r"(?m)^\s+type:\s*['\"]?([^'\"\s]+)", block)
        count_match = re.search(r"(?m)^\s+message_count:\s*(\d+)\s*$", block)
        if name_match and type_match:
            name = name_match.group(1)
            topics[name] = type_match.group(1)
            message_counts[name] = int(count_match.group(1)) if count_match else 0
    return topics, message_counts


@dataclass(frozen=True)
class BagIdentity:
    path: Path
    storage_files: Tuple[Path, ...]
    topics: Mapping[str, str]
    message_counts: Mapping[str, int]
    files: Tuple[Mapping[str, Any], ...]
    file_set_hash: str

    @classmethod
    def inspect(
        cls,
        bag_path: Path,
        *,
        points_topic: str = "/mapping/livox/lidar",
        imu_topic: str = "/mapping/livox/imu",
        pass_topic: Optional[str] = None,
    ) -> "BagIdentity":
        bag_path = Path(bag_path).resolve()
        if not bag_path.is_dir() or bag_path.is_symlink():
            raise PipelineError("rosbag must be a regular directory: %s" % bag_path)
        metadata_path = bag_path / "metadata.yaml"
        if not metadata_path.is_file() or metadata_path.is_symlink():
            raise PipelineError("rosbag metadata.yaml is missing")
        storage = tuple(
            sorted(
                path
                for pattern in ("*.db3", "*.mcap")
                for path in bag_path.glob(pattern)
                if path.is_file() and not path.is_symlink()
            )
        )
        if not storage:
            raise PipelineError("rosbag contains no .db3 or .mcap storage file")
        topics, message_counts = _bag_topics(
            metadata_path.read_text(encoding="utf-8")
        )
        expected = {
            points_topic: "sensor_msgs/msg/PointCloud2",
            imu_topic: "sensor_msgs/msg/Imu",
        }
        if pass_topic is not None:
            expected[str(pass_topic)] = "std_msgs/msg/String"
        mismatches = {
            topic: {"expected": expected_type, "actual": topics.get(topic)}
            for topic, expected_type in expected.items()
            if topics.get(topic) != expected_type
        }
        if mismatches:
            raise PipelineError(
                "rosbag GLIM topic contract mismatch: %s" % mismatches
            )
        empty_topics = [topic for topic in expected if message_counts.get(topic, 0) < 1]
        if empty_topics:
            raise PipelineError("rosbag required topics contain no messages: %s" % empty_topics)
        selected = (metadata_path,) + storage
        files = tuple(
            {
                "path": path.relative_to(bag_path).as_posix(),
                "size": path.stat().st_size,
                "sha256": _sha256_file(path),
            }
            for path in selected
        )
        file_set_hash = hashlib.sha256(_canonical_json(files)).hexdigest()
        return cls(bag_path, storage, topics, message_counts, files, file_set_hash)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "schema": "go2.rosbag_identity.v1",
            "path": str(self.path),
            "topics": dict(sorted(self.topics.items())),
            "messageCounts": dict(sorted(self.message_counts.items())),
            "storageFiles": [
                path.relative_to(self.path).as_posix() for path in self.storage_files
            ],
            "files": [dict(record) for record in self.files],
            "fileSetHash": self.file_set_hash,
        }


PRODUCTION_CAPTURE_SCHEMA = "go2.mapping_capture_manifest.v2"
PRODUCTION_CAPTURE_CLASS = "production_field_mapping"


def _validated_production_capture_manifest(
    path: Path,
    *,
    expected_sha256: str,
    bag: BagIdentity,
    site_id: str,
    operator: str,
    sensor_internal_calibration_sha256: str,
) -> Dict[str, Any]:
    """Verify the sealed acquisition contract before GLIM sees its bag."""

    path = Path(path).resolve()
    if path.is_symlink() or not path.is_file():
        raise PipelineError("production capture manifest must be a regular file")
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise PipelineError("invalid production capture manifest: %s" % exc)
    if not isinstance(payload, dict) or payload.get("schema") != PRODUCTION_CAPTURE_SCHEMA:
        raise PipelineError("GLIM production input requires a v2 capture manifest")
    if payload.get("captureClass") != PRODUCTION_CAPTURE_CLASS:
        raise PipelineError("GLIM production input has the wrong capture class")
    if payload.get("productionMapEligible") is not True:
        raise PipelineError("capture is not eligible for a production map")
    authority = payload.get("captureAuthority")
    if (
        not isinstance(authority, dict)
        or authority.get("kind") != "robot_local_persistent"
        or authority.get("productionEligible") is not True
    ):
        raise PipelineError("production capture was not recorded on the robot")
    for name in (
        "robotSealSha256",
        "robotDeclaredSealSha256",
        "robotFileSetHash",
        "diagnosticsSha256",
    ):
        _hash(authority.get(name), "capture authority %s" % name)

    supplied_hash = _hash(payload.get("manifestSha256"), "capture manifest hash")
    unsigned = dict(payload)
    unsigned.pop("manifestSha256", None)
    actual_hash = hashlib.sha256(_canonical_json(unsigned)).hexdigest()
    if supplied_hash != actual_hash:
        raise PipelineError("capture manifest hash does not match its contents")
    if supplied_hash != _hash(expected_sha256, "expected capture manifest hash"):
        raise PipelineError("capture manifest differs from the sealed intake job")

    evidence = payload.get("sessionEvidence")
    if not isinstance(evidence, dict):
        raise PipelineError("capture manifest has no session evidence")
    if str(evidence.get("siteId", "")) != site_id:
        raise PipelineError("capture manifest belongs to a different site")
    if str(evidence.get("operator", "")).strip() != operator:
        raise PipelineError("capture manifest belongs to a different operator")
    if payload.get("sessionEvidenceSha256") != hashlib.sha256(
        _canonical_json(evidence)
    ).hexdigest():
        raise PipelineError("capture session evidence hash does not match its contents")
    summary = evidence.get("coverageSummary")
    if (
        not isinstance(summary, dict)
        or any(int(summary.get(name, -1)) != 0 for name in ("missingCells", "weakCells", "reviewCells"))
    ):
        raise PipelineError("capture manifest does not prove complete coverage")

    recorded_bag = payload.get("bag")
    if (
        not isinstance(recorded_bag, dict)
        or recorded_bag.get("schema") != "go2.rosbag_identity.v1"
        or recorded_bag.get("fileSetHash") != bag.file_set_hash
        or "/mapping/acquisition_pass" not in recorded_bag.get("topics", {})
        or int(recorded_bag.get("messageCounts", {}).get("/mapping/acquisition_pass", 0)) < 1
    ):
        raise PipelineError("capture manifest does not match the sealed rosbag")

    route_contract = payload.get("referenceRoute")
    if not isinstance(route_contract, dict):
        raise PipelineError("capture manifest has no reference-route contract")
    required_route = route_contract.get("required") is True
    present_route = isinstance(evidence.get("referenceRoute"), dict)
    if route_contract.get("present") is not present_route or required_route != present_route:
        raise PipelineError("capture reference-route contract is inconsistent")

    binding = payload.get("calibrationBinding")
    if not isinstance(binding, dict):
        raise PipelineError("capture manifest has no calibration binding")
    required_hashes = (
        "coordinateContractSha256",
        "mountCalibrationSha256",
        "sensorInternalCalibrationSha256",
    )
    for name in required_hashes:
        _hash(binding.get(name), "capture %s" % name)
    for name in ("robotId", "sensorId", "mountCalibrationId"):
        if not str(binding.get(name, "")).strip():
            raise PipelineError("capture calibration binding has no %s" % name)
    if binding["sensorInternalCalibrationSha256"] != sensor_internal_calibration_sha256:
        raise PipelineError("capture uses a different MID-360 internal calibration")

    return payload


def _trajectory_rows(path: Path) -> List[Tuple[float, ...]]:
    rows: List[Tuple[float, ...]] = []
    for line_number, raw in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        values = line.split()
        if len(values) != 8:
            raise PipelineError(
                "%s line %d is not a TUM pose" % (path.name, line_number)
            )
        try:
            parsed = tuple(float(value) for value in values)
        except ValueError:
            raise PipelineError(
                "%s line %d contains a non-number" % (path.name, line_number)
            )
        if not all(math.isfinite(value) for value in parsed):
            raise PipelineError(
                "%s line %d contains a non-finite value" % (path.name, line_number)
            )
        quaternion_norm = math.sqrt(sum(value * value for value in parsed[4:8]))
        if abs(quaternion_norm - 1.0) > 0.02:
            raise PipelineError(
                "%s line %d has an invalid quaternion" % (path.name, line_number)
            )
        rows.append(parsed)
    if len(rows) < 2:
        raise PipelineError("%s contains fewer than two poses" % path.name)
    return rows


def validate_glim_dump(path: Path) -> Dict[str, Any]:
    path = Path(path).resolve()
    if not path.is_dir() or path.is_symlink():
        raise PipelineError("GLIM dump does not exist: %s" % path)
    required = ("graph.bin", "traj_imu.txt", "traj_lidar.txt")
    missing = [name for name in required if not (path / name).is_file()]
    if missing:
        raise PipelineError("GLIM dump is incomplete: %s" % missing)
    if not (path / "config" / "config.json").is_file():
        raise PipelineError("GLIM dump has no saved config/config.json")
    if (path / "graph.bin").stat().st_size == 0:
        raise PipelineError("GLIM graph.bin is empty")
    submaps = [
        child
        for child in sorted(path.iterdir())
        if child.is_dir() and re.fullmatch(r"\d{6}", child.name)
    ]
    if not submaps:
        raise PipelineError("GLIM dump contains no numbered submaps")
    lidar_rows = _trajectory_rows(path / "traj_lidar.txt")
    imu_rows = _trajectory_rows(path / "traj_imu.txt")
    if any(right[0] <= left[0] for left, right in zip(lidar_rows[:-1], lidar_rows[1:])):
        raise PipelineError("GLIM lidar trajectory timestamps are not increasing")
    steps = [
        math.sqrt(sum((right[index] - left[index]) ** 2 for index in (1, 2, 3)))
        for left, right in zip(lidar_rows[:-1], lidar_rows[1:])
    ]
    duration = lidar_rows[-1][0] - lidar_rows[0][0]
    if duration <= 0.0:
        raise PipelineError("GLIM trajectory duration is not positive")
    maximum_step = max(steps)
    if maximum_step > 10.0:
        raise PipelineError(
            "GLIM trajectory has a %.2f m discontinuity" % maximum_step
        )
    distance = sum(steps)
    identity = _directory_identity(path)
    return {
        "schema": "go2.glim_dump_quality.v1",
        "path": str(path),
        "poseCount": len(lidar_rows),
        "imuPoseCount": len(imu_rows),
        "submapCount": len(submaps),
        "durationS": round(duration, 3),
        "trajectoryDistanceM": round(distance, 3),
        "maximumPoseStepM": round(maximum_step, 3),
        "fileSetHash": identity["fileSetHash"],
        "status": "accepted",
    }


class SubprocessRunner:
    def run(
        self,
        command: Sequence[str],
        *,
        cwd: Path,
        log_path: Path,
    ) -> int:
        log_path.parent.mkdir(parents=True, exist_ok=True)
        with log_path.open("wb") as log:
            completed = subprocess.run(
                [str(value) for value in command],
                cwd=str(cwd),
                stdout=log,
                stderr=subprocess.STDOUT,
                check=False,
            )
        return int(completed.returncode)


class MappingPipeline:
    def __init__(
        self,
        root: Path,
        config_builder: GlimConfigBuilder,
        *,
        runner: Optional[Any] = None,
        ros2_executable: str = "ros2",
        xvfb_run_executable: str = "xvfb-run",
        potree_converter_executable: str = "PotreeConverter",
        pdal_executable: str = "pdal",
        gdal_translate_executable: str = "gdal_translate",
        stability_extractor_executable: str = "go2_stability_observation_extractor",
        dynamic_review_engine: Optional[Any] = None,
        overview_resolution_m: float = 0.10,
        map_quality_policy: Optional[MapQualityPolicy] = None,
        points_topic: str = "/mapping/livox/lidar",
        imu_topic: str = "/mapping/livox/imu",
    ):
        self.root = Path(root).resolve()
        self.sessions_root = self.root / "sessions"
        self.builds_root = self.root / "builds"
        self.sessions_root.mkdir(parents=True, exist_ok=True)
        self.builds_root.mkdir(parents=True, exist_ok=True)
        self.config_builder = config_builder
        self.runner = runner or SubprocessRunner()
        self.ros2_executable = str(ros2_executable)
        self.xvfb_run_executable = str(xvfb_run_executable)
        self.potree_converter_executable = str(potree_converter_executable)
        self.pdal_executable = str(pdal_executable)
        self.gdal_translate_executable = str(gdal_translate_executable)
        self.stability_extractor_executable = str(stability_extractor_executable)
        self.dynamic_review_engine = dynamic_review_engine
        self.overview_resolution_m = float(overview_resolution_m)
        self.map_quality_policy = map_quality_policy or MapQualityPolicy()
        if (
            not math.isfinite(self.overview_resolution_m)
            or self.overview_resolution_m < 0.02
            or self.overview_resolution_m > 0.50
        ):
            raise PipelineError("overview_resolution_m must be within [0.02, 0.50]")
        if not points_topic.startswith("/") or not imu_topic.startswith("/"):
            raise PipelineError("mapping input topics must be absolute")
        self.points_topic = points_topic
        self.imu_topic = imu_topic

    def prepare_session(
        self,
        *,
        session_id: str,
        site_id: str,
        operator: str,
        bag_path: Path,
        calibration: SensorInternalCalibration,
        compute_profile: str = "cpu",
        capture_manifest_path: Optional[Path] = None,
        capture_manifest_sha256: Optional[str] = None,
    ) -> Dict[str, Any]:
        session_id = _identifier(session_id, "session_id")
        site_id = _site_id(site_id)
        if not str(operator).strip():
            raise PipelineError("operator is required")
        session_root = self.sessions_root / session_id
        if session_root.exists():
            raise PipelineError("mapping session already exists: %s" % session_id)
        bag = BagIdentity.inspect(
            bag_path,
            points_topic=self.points_topic,
            imu_topic=self.imu_topic,
        )
        production_manifest = None
        if capture_manifest_path is not None or capture_manifest_sha256 is not None:
            if capture_manifest_path is None or capture_manifest_sha256 is None:
                raise PipelineError(
                    "production GLIM input needs both capture manifest path and hash"
                )
            production_manifest = _validated_production_capture_manifest(
                capture_manifest_path,
                expected_sha256=capture_manifest_sha256,
                bag=bag,
                site_id=site_id,
                operator=str(operator).strip(),
                sensor_internal_calibration_sha256=calibration.sha256,
            )
        session_root.mkdir(parents=True)
        try:
            capture_contract: Dict[str, Any]
            if production_manifest is None:
                capture_contract = {
                    "classification": "engineering_unsealed",
                    "productionMapEligible": False,
                    "manifestPath": None,
                    "manifestSha256": None,
                    "calibrationBinding": None,
                }
            else:
                staged_manifest = session_root / "capture_manifest.json"
                _atomic_json(staged_manifest, production_manifest)
                capture_contract = {
                    "classification": str(production_manifest["captureClass"]),
                    "productionMapEligible": True,
                    "manifestPath": str(staged_manifest),
                    "manifestSha256": str(production_manifest["manifestSha256"]),
                    "calibrationBinding": dict(
                        production_manifest["calibrationBinding"]
                    ),
                }
            config_manifest = self.config_builder.build(
                session_root / "config",
                calibration,
                compute_profile=compute_profile,
                points_topic=self.points_topic,
                imu_topic=self.imu_topic,
            )
            command = self._glim_rosbag_command(
                bag.path,
                session_root / "config",
                session_root / "dump",
            )
            job = {
                "schema": "go2.mapping_session_job.v1",
                "sessionId": session_id,
                "siteId": site_id,
                "operator": str(operator).strip(),
                "state": "prepared",
                "createdAt": time.time(),
                "updatedAt": time.time(),
                "bag": bag.to_dict(),
                "captureContract": capture_contract,
                "glimConfig": config_manifest,
                "command": command,
                "dumpPath": str(session_root / "dump"),
                "quality": None,
                "failure": None,
            }
            _atomic_json(session_root / "job.json", job)
            _append_event(
                session_root,
                "glim_session",
                "prepared",
                sessionId=session_id,
                bagFileSetHash=bag.file_set_hash,
                captureClass=capture_contract["classification"],
                productionMapEligible=capture_contract["productionMapEligible"],
            )
            return job
        except Exception:
            shutil.rmtree(str(session_root), ignore_errors=True)
            raise

    def run_session(self, session_id: str) -> Dict[str, Any]:
        job, path = self._read_session_job(session_id)
        if job["state"] != "prepared":
            raise PipelineError("session is not prepared: %s" % job["state"])
        job["state"] = "running"
        job["startedAt"] = time.time()
        job["updatedAt"] = time.time()
        _atomic_json(path, job)
        session_root = path.parent
        _append_event(
            session_root,
            "glim_session",
            "started",
            sessionId=job["sessionId"],
        )
        try:
            return_code = self.runner.run(
                job["command"],
                cwd=session_root,
                log_path=session_root / "logs" / "glim_rosbag.log",
            )
            job["returnCode"] = return_code
            if return_code != 0:
                raise PipelineError("GLIM rosbag processing exited with %d" % return_code)
            quality = validate_glim_dump(Path(job["dumpPath"]))
            job["state"] = "complete"
            job["quality"] = quality
            job["completedAt"] = time.time()
            job["updatedAt"] = time.time()
            _atomic_json(path, job)
            _append_event(
                session_root,
                "glim_session",
                "complete",
                sessionId=job["sessionId"],
                poseCount=quality["poseCount"],
                submapCount=quality["submapCount"],
                trajectoryDistanceM=quality["trajectoryDistanceM"],
                dumpFileSetHash=quality["fileSetHash"],
            )
            return job
        except Exception as exc:
            job["state"] = "failed"
            job["failure"] = str(exc)
            job["updatedAt"] = time.time()
            _atomic_json(path, job)
            _append_event(
                session_root,
                "glim_session",
                "failed",
                sessionId=job["sessionId"],
                message=str(exc),
            )
            raise

    def session_status(self, session_id: str) -> Dict[str, Any]:
        job, _ = self._read_session_job(session_id)
        return job

    def register_reference_route(
        self,
        session_id: str,
        *,
        trace: Mapping[str, Any],
        mount_calibration: Any,
        capture_manifest_sha256: str,
    ) -> Dict[str, Any]:
        """Bind a timestamped field walk to this session's optimized map."""

        job, path = self._read_session_job(session_id)
        if job.get("state") != "complete":
            raise PipelineError("reference route requires a complete GLIM session")
        output = path.parent / "reference_route.json"
        trajectory = Path(str(job["dumpPath"])) / "traj_lidar.txt"
        if output.exists() or output.is_symlink():
            if output.is_symlink() or not output.is_file():
                raise PipelineError("existing reference route is unsafe")
            try:
                artifact = json.loads(output.read_text(encoding="utf-8"))
                validate_map_reference_route(artifact)
            except (OSError, ValueError, RouteRegistrationError) as exc:
                raise PipelineError("existing reference route is invalid: %s" % exc) from exc
            trace_hash = hashlib.sha256(
                json.dumps(
                    trace,
                    ensure_ascii=False,
                    sort_keys=True,
                    separators=(",", ":"),
                ).encode("utf-8")
            ).hexdigest()
            provenance = artifact.get("provenance", {})
            if (
                provenance.get("referenceTraceSha256") != trace_hash
                or provenance.get("captureManifestSha256")
                != _hash(capture_manifest_sha256, "capture_manifest_sha256")
                or provenance.get("glimTrajectorySha256") != _sha256_file(trajectory)
                or provenance.get("mountCalibrationSha256")
                != mount_calibration.digest
            ):
                raise PipelineError("existing reference route belongs to different inputs")
        else:
            try:
                artifact = register_reference_route(
                    trace,
                    trajectory_path=trajectory,
                    mount_calibration=mount_calibration,
                    capture_manifest_sha256=capture_manifest_sha256,
                    output_path=output,
                )
            except RouteRegistrationError as exc:
                raise PipelineError("reference route registration failed: %s" % exc) from exc
        job.setdefault("artifacts", {})["referenceRoute"] = str(output)
        job["referenceRouteSha256"] = artifact["artifactSha256"]
        job["updatedAt"] = time.time()
        _atomic_json(path, job)
        return {
            "path": str(output),
            "sha256": artifact["artifactSha256"],
            "waypointCount": len(artifact["waypoints"]),
        }

    def abandon_interrupted_session(
        self,
        session_id: str,
        *,
        reason: str,
    ) -> Dict[str, Any]:
        job, path = self._read_session_job(session_id)
        if job.get("state") != "running":
            raise PipelineError("only a running GLIM session can be abandoned")
        if not str(reason).strip():
            raise PipelineError("interrupted session needs a reason")
        job["state"] = "interrupted"
        job["failure"] = str(reason).strip()
        job["interruptedAt"] = time.time()
        job["updatedAt"] = time.time()
        _atomic_json(path, job)
        return job

    def create_build(
        self,
        *,
        build_id: str,
        site_id: str,
        session_ids: Sequence[str],
        reference_route_path: Optional[Path] = None,
    ) -> Dict[str, Any]:
        build_id = _identifier(build_id, "build_id")
        site_id = _site_id(site_id)
        normalized_sessions = [
            _identifier(value, "session_id") for value in session_ids
        ]
        if not normalized_sessions or len(set(normalized_sessions)) != len(normalized_sessions):
            raise PipelineError("build needs unique source sessions")
        jobs = []
        for session_id in normalized_sessions:
            job, _ = self._read_session_job(session_id)
            if job["state"] != "complete":
                raise PipelineError("source session is not complete: %s" % session_id)
            if job["siteId"] != site_id:
                raise PipelineError("source sessions belong to different sites")
            jobs.append(job)
        source_contracts = []
        for job in jobs:
            contract = job.get("captureContract")
            if not isinstance(contract, dict):
                contract = {
                    "classification": "legacy_unclassified",
                    "productionMapEligible": False,
                    "manifestPath": None,
                    "manifestSha256": None,
                    "calibrationBinding": None,
                }
            source_contracts.append(dict(contract))
        production_eligible = all(
            contract.get("classification") == PRODUCTION_CAPTURE_CLASS
            and contract.get("productionMapEligible") is True
            and isinstance(contract.get("calibrationBinding"), dict)
            and str(contract.get("manifestPath", ""))
            and str(contract.get("manifestSha256", ""))
            for contract in source_contracts
        )
        normalized_reference_route = None
        if reference_route_path is not None:
            if len(jobs) != 1:
                raise PipelineError(
                    "a registered reference route cannot be reused after a manual map merge"
                )
            normalized_reference_route = Path(reference_route_path).resolve()
            expected = jobs[0].get("artifacts", {}).get("referenceRoute")
            if str(normalized_reference_route) != str(expected):
                raise PipelineError("reference route does not belong to the mapping session")
            try:
                payload = json.loads(normalized_reference_route.read_text(encoding="utf-8"))
                validate_map_reference_route(payload)
            except (OSError, ValueError, RouteRegistrationError) as exc:
                raise PipelineError("registered reference route is invalid: %s" % exc) from exc
        build_root = self.builds_root / build_id
        if build_root.exists():
            raise PipelineError("mapping build already exists: %s" % build_id)
        build_root.mkdir(parents=True)
        first_dump = Path(jobs[0]["dumpPath"])
        build = {
            "schema": "go2.mapping_build.v1",
            "buildId": build_id,
            "siteId": site_id,
            "sourceSessionIds": normalized_sessions,
            "sourceCaptureContracts": source_contracts,
            "productionMapEligible": production_eligible,
            "state": "awaiting_merge_review" if len(jobs) > 1 else "dump_selected",
            "createdAt": time.time(),
            "updatedAt": time.time(),
            "sessionQuality": {
                job["sessionId"]: job["quality"] for job in jobs
            },
            "mergeWorkOrder": {
                "required": len(jobs) > 1,
                "tool": "GLIM offline_viewer",
                "sourceDumps": [job["dumpPath"] for job in jobs],
                "instructions": [
                    "Open the first dump as a new map and every other dump as an additional map.",
                    "Run global registration, then fine registration, and create only converged factors.",
                    "Find overlapping submaps, optimize, inspect graph warnings, and save a new merged dump.",
                ],
                "launchCommand": [
                    self.ros2_executable,
                    "run",
                    "glim_ros",
                    "offline_viewer",
                    str(first_dump),
                    "--config_path",
                    str(first_dump / "config"),
                ],
            },
            "selectedDumpPath": str(first_dump) if len(jobs) == 1 else None,
            "referenceRoutePath": (
                str(normalized_reference_route)
                if normalized_reference_route is not None
                else None
            ),
            "mergeApproval": None,
            "artifacts": {},
            "mapVersionId": None,
        }
        _atomic_json(build_root / "build.json", build)
        _append_event(
            build_root,
            "map_build",
            "created",
            buildId=build_id,
            sourceSessionIds=normalized_sessions,
            productionMapEligible=production_eligible,
            mergeRequired=len(jobs) > 1,
        )
        return build

    def accept_merged_dump(
        self,
        *,
        build_id: str,
        merged_dump: Path,
        approved_by: str,
        note: str,
    ) -> Dict[str, Any]:
        build, path = self._read_build(build_id)
        if build["state"] != "awaiting_merge_review":
            raise PipelineError("build is not waiting for a merged dump")
        if not str(approved_by).strip() or not str(note).strip():
            raise PipelineError("merge approval needs approver and review note")
        quality = validate_glim_dump(merged_dump)
        staged = path.parent / "merged_dump"
        _copy_regular_tree(Path(merged_dump), staged)
        staged_quality = validate_glim_dump(staged)
        if staged_quality["fileSetHash"] != quality["fileSetHash"]:
            raise PipelineError("merged dump changed while it was staged")
        build["state"] = "dump_selected"
        build["selectedDumpPath"] = str(staged)
        build["mergeApproval"] = {
            "approvedBy": str(approved_by).strip(),
            "approvedAt": time.time(),
            "note": str(note).strip(),
            "quality": staged_quality,
        }
        build["updatedAt"] = time.time()
        _atomic_json(path, build)
        _append_event(
            path.parent,
            "map_merge",
            "approved",
            buildId=build_id,
            approvedBy=str(approved_by).strip(),
            dumpFileSetHash=staged_quality["fileSetHash"],
        )
        return build

    def build_status(self, build_id: str) -> Dict[str, Any]:
        build, _ = self._read_build(build_id)
        return build

    def produce_review_artifacts(self, build_id: str) -> Dict[str, Any]:
        build, path = self._read_build(build_id)
        if build["state"] != "dump_selected":
            raise PipelineError("build has no approved GLIM dump")
        build_root = path.parent
        selected_dump = Path(build["selectedDumpPath"])
        validate_glim_dump(selected_dump)
        artifacts_root = build_root / "artifacts"
        if artifacts_root.exists():
            raise PipelineError("build artifacts already exist")
        artifacts_root.mkdir()
        ply = artifacts_root / "map.ply"
        quality_root = artifacts_root / "quality"
        potree = artifacts_root / "potree"
        overview = artifacts_root / "overview"
        conversion = artifacts_root / "conversion"
        conversion.mkdir()
        capture_manifests = None
        if build.get("productionMapEligible") is True:
            capture_manifests = artifacts_root / "capture_manifests"
            capture_manifests.mkdir()
            source_contracts = build.get("sourceCaptureContracts", [])
            if len(source_contracts) != len(build["sourceSessionIds"]):
                raise PipelineError("build capture contracts do not match source sessions")
            for session_id, source in zip(build["sourceSessionIds"], source_contracts):
                source_path = Path(str(source.get("manifestPath", "")))
                if source_path.is_symlink() or not source_path.is_file():
                    raise PipelineError("sealed capture manifest is unavailable")
                try:
                    payload = json.loads(source_path.read_text(encoding="utf-8"))
                except (OSError, ValueError) as exc:
                    raise PipelineError("sealed capture manifest is invalid: %s" % exc)
                supplied_hash = _hash(
                    payload.get("manifestSha256"), "capture manifest hash"
                )
                unsigned = dict(payload)
                unsigned.pop("manifestSha256", None)
                if (
                    supplied_hash != source.get("manifestSha256")
                    or supplied_hash
                    != hashlib.sha256(_canonical_json(unsigned)).hexdigest()
                ):
                    raise PipelineError("sealed capture manifest changed after GLIM")
                _atomic_json(
                    capture_manifests / (str(session_id) + ".json"), payload
                )
        reference_route = None
        if build.get("referenceRoutePath"):
            reference_route = artifacts_root / "reference_route.json"
            shutil.copy2(str(Path(build["referenceRoutePath"])), str(reference_route))
            try:
                validate_map_reference_route(
                    json.loads(reference_route.read_text(encoding="utf-8"))
                )
            except (OSError, ValueError, RouteRegistrationError) as exc:
                raise PipelineError("cannot stage reference route: %s" % exc) from exc
        potree_input_las = conversion / "potree-input.las"
        potree_input_pipeline_path = conversion / "potree-input.pipeline.json"
        config_path = selected_dump / "config"
        if not config_path.is_dir():
            # Current GLIM dumps save a config directory.  Refuse to export
            # with a different ambient config because that breaks provenance.
            raise PipelineError("selected GLIM dump has no saved config directory")
        export_command = [
            self.xvfb_run_executable,
            "--auto-servernum",
            "--server-args=-screen 0 1280x720x24",
            self.ros2_executable,
            "run",
            "glim_ros",
            "offline_viewer",
            str(selected_dump),
            "--config_path",
            str(config_path),
            "--export_path",
            str(ply),
        ]
        # GLIM exports PLY while PotreeConverter 2.1.1 curates LAS/LAZ input.
        # Preserve the canonical PLY and build an explicit, reproducible LAS
        # bridge with PDAL instead of relying on an unsupported file path.
        _atomic_json(
            potree_input_pipeline_path,
            potree_input_pipeline(ply, potree_input_las),
        )
        potree_input_command = [
            self.pdal_executable,
            "pipeline",
            str(potree_input_pipeline_path),
        ]
        potree_command = [
            self.potree_converter_executable,
            str(potree_input_las),
            "-o",
            str(potree),
        ]
        # The overview plan is finalized after PotreeConverter exposes the
        # exact map bounds. Commands are recorded before they run below.
        build["state"] = "exporting"
        build["commands"] = {
            "exportPly": export_command,
            "potreeInput": potree_input_command,
            "potree": potree_command,
        }
        build["updatedAt"] = time.time()
        _atomic_json(path, build)
        _atomic_json(build_root / "logs" / "commands.json", build["commands"])
        _append_event(build_root, "review_export", "started", buildId=build_id)
        try:
            return_code = self.runner.run(
                export_command,
                cwd=build_root,
                log_path=build_root / "logs" / "export_ply.log",
            )
            if return_code != 0 or not ply.is_file() or ply.stat().st_size == 0:
                raise PipelineError("GLIM PLY export failed")
            _append_event(
                build_root,
                "glim_ply_export",
                "complete",
                bytes=ply.stat().st_size,
                sha256=_sha256_file(ply),
            )
            try:
                quality_result = build_map_quality_bundle(
                    ply,
                    quality_root,
                    policy=self.map_quality_policy,
                    trajectory_path=selected_dump / "traj_lidar.txt",
                )
            except MapQualityError as exc:
                raise PipelineError("map geometry inspection failed: %s" % exc) from exc
            build["mapQuality"] = quality_result
            build.setdefault("artifacts", {})["mapQuality"] = str(quality_root)
            build["updatedAt"] = time.time()
            _atomic_json(path, build)
            _append_event(
                build_root,
                "map_geometry_quality",
                str(quality_result["state"]),
                failureCodes=list(quality_result["failureCodes"]),
                manifestSha256=quality_result["manifestSha256"],
            )
            return_code = self.runner.run(
                potree_input_command,
                cwd=build_root,
                log_path=build_root / "logs" / "pdal_potree_input.log",
            )
            if (
                return_code != 0
                or not potree_input_las.is_file()
                or potree_input_las.stat().st_size == 0
            ):
                raise PipelineError("PDAL PLY-to-LAS conversion failed")
            return_code = self.runner.run(
                potree_command,
                cwd=build_root,
                log_path=build_root / "logs" / "potree_converter.log",
            )
            required_potree = ("metadata.json", "hierarchy.bin", "octree.bin")
            missing = [name for name in required_potree if not (potree / name).is_file()]
            if return_code != 0 or missing:
                raise PipelineError("Potree conversion failed: missing %s" % missing)
            try:
                overview_plan = SiteOverviewPlan.from_potree_metadata(
                    potree / "metadata.json",
                    resolution_m=self.overview_resolution_m,
                )
            except OverviewError as exc:
                raise PipelineError("cannot plan site overview: %s" % exc)
            overview.mkdir()
            overview_pipeline = overview / "pipeline.json"
            overview_tif = overview / "density.tif"
            overview_png = overview / "density.png"
            _atomic_json(
                overview_pipeline,
                overview_plan.pdal_pipeline(ply, overview_tif),
            )
            pdal_command = [
                self.pdal_executable,
                "pipeline",
                str(overview_pipeline),
            ]
            png_command = [
                self.gdal_translate_executable,
                "-of",
                "PNG",
                "-ot",
                "Byte",
                "-scale",
                "-exponent",
                str(OVERVIEW_DISPLAY_EXPONENT),
                str(overview_tif),
                str(overview_png),
            ]
            build["commands"]["overviewRaster"] = pdal_command
            build["commands"]["overviewPng"] = png_command
            _atomic_json(build_root / "logs" / "commands.json", build["commands"])
            build["overviewPlan"] = {
                "resolutionM": overview_plan.resolution_m,
                "origin": [overview_plan.origin_x, overview_plan.origin_y],
                "widthPx": overview_plan.width_px,
                "heightPx": overview_plan.height_px,
            }
            build["updatedAt"] = time.time()
            _atomic_json(path, build)
            return_code = self.runner.run(
                pdal_command,
                cwd=build_root,
                log_path=build_root / "logs" / "pdal_overview.log",
            )
            if return_code != 0 or not overview_tif.is_file() or overview_tif.stat().st_size == 0:
                raise PipelineError("PDAL overview rasterization failed")
            return_code = self.runner.run(
                png_command,
                cwd=build_root,
                log_path=build_root / "logs" / "gdal_overview_png.log",
            )
            if return_code != 0 or not overview_png.is_file() or overview_png.stat().st_size == 0:
                raise PipelineError("GDAL overview PNG conversion failed")
            try:
                overview_metadata = overview_plan.metadata(
                    source_ply=ply,
                    pipeline_json=overview_pipeline,
                    density_tif=overview_tif,
                    density_png=overview_png,
                )
            except OverviewError as exc:
                raise PipelineError("cannot seal site overview: %s" % exc)
            _atomic_json(overview / "metadata.json", overview_metadata)
            geometry_eligible = bool(build["mapQuality"].get("geometryEligible"))
            build["state"] = (
                "review_artifacts_ready" if geometry_eligible else "map_quality_failed"
            )
            build["artifacts"] = {
                "glimDump": str(selected_dump),
                "mapCloud": str(ply),
                "mapQuality": str(quality_root),
                "potree": str(potree),
                "siteOverview": str(overview),
                **(
                    {"referenceRoute": str(reference_route)}
                    if reference_route is not None
                    else {}
                ),
                **(
                    {"captureManifests": str(capture_manifests)}
                    if capture_manifests is not None
                    else {}
                ),
                "identity": _directory_identity(artifacts_root),
            }
            build["updatedAt"] = time.time()
            _atomic_json(path, build)
            _append_event(
                build_root,
                "review_export",
                "complete" if geometry_eligible else "rejected",
                buildState=build["state"],
            )
            if not geometry_eligible:
                raise MapQualityGateRejected(
                    "map geometry quality gate rejected the GLIM export: %s"
                    % ",".join(build["mapQuality"]["failureCodes"])
                )
            return build
        except MapQualityGateRejected:
            raise
        except Exception as exc:
            build["state"] = "artifact_export_failed"
            build["failure"] = str(exc)
            build["updatedAt"] = time.time()
            _atomic_json(path, build)
            raise

    def _produce_review_comparison_artifacts(
        self,
        build: Dict[str, Any],
        path: Path,
        sources: Sequence[Mapping[str, Any]],
    ) -> Dict[str, Dict[str, Any]]:
        """Convert registered per-pass PLY evidence with PDAL and Potree.

        The native extractor owns registration and pass membership.  This
        method deliberately delegates point-cloud format conversion and
        out-of-core tiling to the mature tools already pinned for the main
        review map.
        """
        artifacts_root = path.parent / "artifacts"
        potree_root = Path(str(build.get("artifacts", {}).get("potree", "")))
        conversion_root = artifacts_root / "conversion"
        comparison_potree_root = potree_root / "comparisons"
        comparison_conversion_root = conversion_root / "comparisons"
        if not potree_root.is_dir() or not conversion_root.is_dir():
            raise PipelineError("main review artifacts are unavailable")
        if comparison_potree_root.exists() or comparison_conversion_root.exists():
            raise PipelineError("review comparison artifacts already exist")
        comparison_potree_root.mkdir()
        comparison_conversion_root.mkdir()
        commands: List[Dict[str, Any]] = []
        result: Dict[str, Dict[str, Any]] = {}
        try:
            for source in sources:
                acquisition_id = str(source["acquisitionId"])
                source_ply = Path(source["source"])
                pass_conversion_root = comparison_conversion_root / acquisition_id
                pass_conversion_root.mkdir()
                las_path = pass_conversion_root / "potree-input.las"
                pipeline_path = pass_conversion_root / "potree-input.pipeline.json"
                output_root = comparison_potree_root / acquisition_id
                _atomic_json(
                    pipeline_path,
                    potree_input_pipeline(source_ply, las_path),
                )
                pdal_command = [
                    self.pdal_executable,
                    "pipeline",
                    str(pipeline_path),
                ]
                potree_command = [
                    self.potree_converter_executable,
                    str(las_path),
                    "-o",
                    str(output_root),
                ]
                commands.append(
                    {
                        "acquisitionId": acquisition_id,
                        "sourcePlySha256": str(source["sourcePlySha256"]),
                        "pdal": pdal_command,
                        "potree": potree_command,
                    }
                )
                return_code = self.runner.run(
                    pdal_command,
                    cwd=path.parent,
                    log_path=(
                        path.parent
                        / "logs"
                        / ("comparison_%s_pdal.log" % acquisition_id)
                    ),
                )
                if return_code != 0 or not las_path.is_file() or las_path.stat().st_size == 0:
                    raise PipelineError(
                        "PDAL comparison conversion failed for %s" % acquisition_id
                    )
                return_code = self.runner.run(
                    potree_command,
                    cwd=path.parent,
                    log_path=(
                        path.parent
                        / "logs"
                        / ("comparison_%s_potree.log" % acquisition_id)
                    ),
                )
                required = ("metadata.json", "hierarchy.bin", "octree.bin")
                missing = [name for name in required if not (output_root / name).is_file()]
                if return_code != 0 or missing:
                    raise PipelineError(
                        "Potree comparison conversion failed for %s: missing %s"
                        % (acquisition_id, missing)
                    )
                metadata_path = output_root / "metadata.json"
                try:
                    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
                except (OSError, ValueError) as exc:
                    raise PipelineError(
                        "invalid comparison Potree metadata for %s: %s"
                        % (acquisition_id, exc)
                    )
                if not isinstance(metadata, dict) or "boundingBox" not in metadata:
                    raise PipelineError(
                        "comparison Potree metadata has no bounds for %s"
                        % acquisition_id
                    )
                metadata_sha256 = _sha256_file(metadata_path)
                provenance_path = output_root / "provenance.json"
                provenance = {
                    "schema": "go2.review_comparison_provenance.v1",
                    "acquisitionId": acquisition_id,
                    "frame": "map",
                    "sourcePlySha256": str(source["sourcePlySha256"]),
                    "sourcePointCount": int(source["pointCount"]),
                    "pdalPipelineSha256": _sha256_file(pipeline_path),
                    "metadataSha256": metadata_sha256,
                    "conversion": {
                        "pdalExecutable": Path(self.pdal_executable).name,
                        "potreeConverterExecutable": Path(
                            self.potree_converter_executable
                        ).name,
                    },
                }
                _atomic_json(provenance_path, provenance)
                result[acquisition_id] = {
                    "acquisitionId": acquisition_id,
                    "artifact": "potree",
                    "metadataPath": "comparisons/%s/metadata.json" % acquisition_id,
                    "metadataSha256": metadata_sha256,
                    "provenancePath": "comparisons/%s/provenance.json"
                    % acquisition_id,
                    "provenanceSha256": _sha256_file(provenance_path),
                    "sourcePlySha256": str(source["sourcePlySha256"]),
                    "pointCount": int(source["pointCount"]),
                }
            build.setdefault("commands", {})["reviewComparisonClouds"] = commands
            return result
        except Exception:
            # These roots were required not to exist and were created by this
            # invocation, so removing them cannot touch a prior sealed map.
            shutil.rmtree(str(comparison_potree_root), ignore_errors=True)
            shutil.rmtree(str(comparison_conversion_root), ignore_errors=True)
            raise

    @staticmethod
    def _bind_visual_comparisons(
        queue: Any,
        artifacts: Mapping[str, Mapping[str, Any]],
    ) -> None:
        for task in queue.tasks.values():
            if task.kind != "object_persistence":
                continue
            rows = task.evidence.get("acquisitionComparison")
            if not isinstance(rows, list):
                raise PipelineError("object review task has no acquisition comparison")
            present = [row for row in rows if row.get("state") == "present"]
            clear = [row for row in rows if row.get("state") == "clear"]
            if not present or not clear:
                raise PipelineError("object review task has no present/clear evidence pair")
            present_row = sorted(
                present,
                key=lambda row: (
                    -int(row.get("hitVoxelCount", 0)),
                    -int(row.get("observableVoxelCount", 0)),
                    -int(
                        artifacts.get(str(row.get("acquisitionId", "")), {}).get(
                            "pointCount", 0
                        )
                    ),
                    str(row.get("acquisitionId", "")),
                ),
            )[0]
            clear_row = sorted(
                clear,
                key=lambda row: (
                    -int(row.get("observableVoxelCount", 0)),
                    -int(
                        artifacts.get(str(row.get("acquisitionId", "")), {}).get(
                            "pointCount", 0
                        )
                    ),
                    str(row.get("acquisitionId", "")),
                ),
            )[0]
            present_id = str(present_row.get("acquisitionId", ""))
            clear_id = str(clear_row.get("acquisitionId", ""))
            if present_id not in artifacts or clear_id not in artifacts:
                raise PipelineError("review comparison artifact is missing for selected evidence")
            task.evidence = {
                **dict(task.evidence),
                "visualComparison": {
                    "schema": "go2.review_visual_comparison.v1",
                    "frame": "map",
                    "cameraContract": "same_task_bounds_v1",
                    "present": dict(artifacts[present_id]),
                    "clear": dict(artifacts[clear_id]),
                },
            }

    def generate_review_tasks(
        self,
        build_id: str,
        *,
        observations_path: Path,
    ) -> Dict[str, Any]:
        """Turn approved dynamic-map observations into safe field-fact tasks.

        DUFOMap owns the static/dynamic classification.  Native ray traversal
        only supplies the conservative present/clear/occluded explanation.
        """
        from go2_site_ops.stability import StabilityEvidenceMap

        build, path = self._read_build(build_id)
        if build["state"] not in {
            "review_artifacts_ready",
            "stability_observations_ready",
        }:
            raise PipelineError("review point-cloud artifacts are not ready")
        observations_path = Path(observations_path)
        if observations_path.is_symlink() or not observations_path.is_file():
            raise PipelineError("stability observations must be a regular JSON file")
        try:
            observations = json.loads(observations_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise PipelineError("invalid stability observations: %s" % exc)
        if not isinstance(observations, dict):
            raise PipelineError("stability observations must be an object")
        review_root = path.parent / "artifacts" / "review"
        if review_root.exists():
            raise PipelineError("review evidence already exists")
        try:
            evidence = StabilityEvidenceMap.from_observation_payload(
                observations,
                allow_legacy=False,
            )
        except (TypeError, ValueError) as exc:
            raise PipelineError("unsafe stability observations: %s" % exc)

        comparison_sources = _comparison_cloud_sources(observations, observations_path)
        comparison_artifacts = self._produce_review_comparison_artifacts(
            build,
            path,
            comparison_sources,
        )

        review_root.mkdir(parents=True)
        evidence_payload = evidence.to_dict()
        evidence_payload["observationSourceHash"] = _sha256_file(observations_path)
        queue = evidence.review_queue()
        self._bind_visual_comparisons(queue, comparison_artifacts)
        task_payload = queue.to_dict()
        evidence_path = review_root / "stability_evidence.json"
        tasks_path = review_root / "tasks.json"
        _atomic_json(evidence_path, evidence_payload)
        _atomic_json(tasks_path, task_payload)

        build["state"] = "review_tasks_ready"
        build["artifacts"]["stabilityEvidence"] = str(evidence_path)
        build["artifacts"]["reviewTasks"] = str(tasks_path)
        build["artifacts"]["identity"] = _directory_identity(path.parent / "artifacts")
        build["stability"] = {
            "observationSource": str(observations_path.resolve()),
            "observationSourceHash": evidence_payload["observationSourceHash"],
            "summary": evidence_payload["summary"],
            "reviewTaskCount": task_payload["summary"]["total"],
            "visualComparisonPassCount": len(comparison_artifacts),
        }
        build["updatedAt"] = time.time()
        _atomic_json(path, build)
        _append_event(
            path.parent,
            "review_tasks",
            "complete",
            buildId=build_id,
            taskCount=task_payload["summary"]["total"],
            visualComparisonPassCount=len(comparison_artifacts),
        )
        return build

    def extract_stability_observations(self, build_id: str) -> Dict[str, Any]:
        """Register scan frames, run DUFOMap, and seal explainable evidence."""
        build, path = self._read_build(build_id)
        if build["state"] != "review_artifacts_ready":
            raise PipelineError("review geometry is not ready for stability extraction")
        source_session_ids = build.get("sourceSessionIds")
        if not isinstance(source_session_ids, list) or len(source_session_ids) != 1:
            raise PipelineError(
                "automatic stability extraction currently requires one rosbag with multiple marked passes"
            )
        session, _ = self._read_session_job(str(source_session_ids[0]))
        if session.get("state") != "complete":
            raise PipelineError("source mapping session is not complete")
        bag = session.get("bag")
        if not isinstance(bag, dict):
            raise PipelineError("source mapping session has no sealed bag identity")
        selected_dump = Path(str(build.get("selectedDumpPath", "")))
        validate_glim_dump(selected_dump)
        trajectory = selected_dump / "traj_lidar.txt"
        trajectory_hash = _sha256_file(trajectory)
        analysis_root = path.parent / "artifacts" / "analysis"
        raw_observations_path = analysis_root / "octomap_observability.json"
        observations_path = analysis_root / "stability_observations.json"
        comparison_cloud_root = analysis_root / "comparison_clouds"
        registered_scan_root = analysis_root / "registered_scans"
        dynamic_map_root = analysis_root / "dynamic_map"
        clean_map_path = dynamic_map_root / "clean_map.pcd"
        dynamic_map_path = dynamic_map_root / "dynamic_map.pcd"
        if (
            raw_observations_path.exists()
            or raw_observations_path.is_symlink()
            or observations_path.exists()
            or observations_path.is_symlink()
        ):
            raise PipelineError("stability observations already exist")
        if any(
            candidate.exists() or candidate.is_symlink()
            for candidate in (comparison_cloud_root, registered_scan_root, dynamic_map_root)
        ):
            raise PipelineError("dynamic review analysis outputs already exist")
        analysis_root.mkdir(parents=True, exist_ok=True)
        command = [
            self.stability_extractor_executable,
            "--bag",
            str(bag["path"]),
            "--trajectory",
            str(trajectory),
            "--output",
            str(raw_observations_path),
            "--comparison-cloud-root",
            str(comparison_cloud_root),
            "--registered-scan-root",
            str(registered_scan_root),
            "--bag-hash",
            str(bag["fileSetHash"]),
            "--trajectory-hash",
            trajectory_hash,
            "--resolution-m",
            "0.25",
        ]
        build["state"] = "extracting_stability"
        build.setdefault("commands", {})["stabilityObservations"] = command
        build["stabilityObservationAttempt"] = int(
            build.get("stabilityObservationAttempt", 0)
        ) + 1
        build["updatedAt"] = time.time()
        _atomic_json(path, build)
        try:
            return_code = self.runner.run(
                command,
                cwd=path.parent,
                log_path=path.parent / "logs" / "stability_observations.log",
            )
            if return_code != 0:
                raise PipelineError(
                    "stability observation extractor exited with %d" % return_code
                )
            engine = self.dynamic_review_engine
            if engine is None:
                from .dynamic_review import DufomapReviewEngine

                engine = DufomapReviewEngine()
            build["state"] = "extracting_dynamic_map"
            build.setdefault("commands", {})["dynamicMapReview"] = {
                "engine": "dufomap",
                "version": "1.1.1",
                "rawObservations": str(raw_observations_path),
                "registeredScanRoot": str(registered_scan_root),
            }
            build["updatedAt"] = time.time()
            _atomic_json(path, build)
            engine.run(
                raw_observations_path=raw_observations_path,
                registered_scan_root=registered_scan_root,
                output_path=observations_path,
                clean_map_path=clean_map_path,
                dynamic_map_path=dynamic_map_path,
            )
            return self._accept_stability_observations(
                build,
                path,
                observations_path,
                expected_bag_hash=str(bag["fileSetHash"]),
                expected_trajectory_hash=trajectory_hash,
            )
        except Exception as exc:
            build["state"] = "stability_extraction_failed"
            build["failure"] = str(exc)
            build["updatedAt"] = time.time()
            _atomic_json(path, build)
            raise

    def recover_interrupted_stability_extraction(
        self,
        build_id: str,
    ) -> Dict[str, Any]:
        build, path = self._read_build(build_id)
        if build.get("state") not in {"extracting_stability", "extracting_dynamic_map"}:
            raise PipelineError("build is not in interrupted stability extraction")
        source_session_ids = build.get("sourceSessionIds")
        if not isinstance(source_session_ids, list) or len(source_session_ids) != 1:
            raise PipelineError("interrupted stability source sessions are invalid")
        session, _ = self._read_session_job(str(source_session_ids[0]))
        bag = session.get("bag")
        if not isinstance(bag, dict):
            raise PipelineError("source mapping session has no sealed bag identity")
        trajectory = Path(str(build["selectedDumpPath"])) / "traj_lidar.txt"
        observations_path = (
            path.parent / "artifacts" / "analysis" / "stability_observations.json"
        )
        if observations_path.is_file() and not observations_path.is_symlink():
            return self._accept_stability_observations(
                build,
                path,
                observations_path,
                expected_bag_hash=str(bag["fileSetHash"]),
                expected_trajectory_hash=_sha256_file(trajectory),
            )
        raw_observations_path = (
            path.parent / "artifacts" / "analysis" / "octomap_observability.json"
        )
        registered_scan_root = (
            path.parent / "artifacts" / "analysis" / "registered_scans"
        )
        if (
            raw_observations_path.is_file()
            and not raw_observations_path.is_symlink()
            and registered_scan_root.is_dir()
            and not registered_scan_root.is_symlink()
        ):
            engine = self.dynamic_review_engine
            if engine is None:
                from .dynamic_review import DufomapReviewEngine

                engine = DufomapReviewEngine()
            dynamic_map_root = path.parent / "artifacts" / "analysis" / "dynamic_map"
            engine.run(
                raw_observations_path=raw_observations_path,
                registered_scan_root=registered_scan_root,
                output_path=observations_path,
                clean_map_path=dynamic_map_root / "clean_map.pcd",
                dynamic_map_path=dynamic_map_root / "dynamic_map.pcd",
            )
            return self._accept_stability_observations(
                build,
                path,
                observations_path,
                expected_bag_hash=str(bag["fileSetHash"]),
                expected_trajectory_hash=_sha256_file(trajectory),
            )
        history = list(build.get("history", []))
        history.append(
            {
                "at": time.time(),
                "action": "stability_extraction_interrupted_before_atomic_output",
            }
        )
        build["history"] = history
        build["state"] = "review_artifacts_ready"
        build["updatedAt"] = time.time()
        _atomic_json(path, build)
        return build

    @staticmethod
    def _accept_stability_observations(
        build: Dict[str, Any],
        path: Path,
        observations_path: Path,
        *,
        expected_bag_hash: str,
        expected_trajectory_hash: str,
    ) -> Dict[str, Any]:
        if observations_path.is_symlink() or not observations_path.is_file():
            raise PipelineError("stability extractor produced no regular JSON file")
        try:
            payload = json.loads(observations_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise PipelineError("invalid native stability observations: %s" % exc)
        if not isinstance(payload, dict):
            raise PipelineError("native stability observations must be an object")
        source = payload.get("source")
        if (
            not isinstance(source, dict)
            or source.get("bagFileSetHash") != expected_bag_hash
            or source.get("trajectorySha256") != expected_trajectory_hash
        ):
            raise PipelineError("stability observations do not match their sealed inputs")
        from go2_site_ops.stability import StabilityEvidenceMap

        try:
            evidence = StabilityEvidenceMap.from_observation_payload(
                payload,
                allow_legacy=False,
            )
        except (TypeError, ValueError) as exc:
            raise PipelineError("unsafe native stability observations: %s" % exc)
        comparisons = _comparison_cloud_sources(payload, observations_path)
        dynamic_maps = _dynamic_map_artifacts(payload, observations_path)
        build["state"] = "stability_observations_ready"
        build.setdefault("artifacts", {})["stabilityObservations"] = str(
            observations_path
        )
        build["artifacts"]["dynamicMapAnalysis"] = str(
            observations_path.parent / "dynamic_map"
        )
        build["stabilityObservation"] = {
            "sha256": _sha256_file(observations_path),
            "engine": dict(evidence.algorithm_contract or {}),
            "sessionIds": sorted(evidence.session_ids),
            "voxelSummary": evidence.summary(),
            "dynamicMapArtifacts": {
                name: {
                    "pointCount": record["pointCount"],
                    "sha256": record["sha256"],
                }
                for name, record in dynamic_maps.items()
            },
            "comparisonClouds": [
                {
                    "acquisitionId": item["acquisitionId"],
                    "pointCount": item["pointCount"],
                    "sourcePlySha256": item["sourcePlySha256"],
                }
                for item in comparisons
            ],
        }
        build["updatedAt"] = time.time()
        _atomic_json(path, build)
        _append_event(
            path.parent,
            "stability_observations",
            "complete",
            buildId=build["buildId"],
            sessionIds=sorted(evidence.session_ids),
            comparisonCloudCount=len(comparisons),
        )
        return build

    def publish_review_version(
        self,
        *,
        build_id: str,
        map_store: Any,
        created_by: str,
        coordinate_contract_hash: str,
        calibration_bundle_hash: str,
        version_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        build, path = self._read_build(build_id)
        if build["state"] != "review_tasks_ready":
            raise PipelineError("review evidence and tasks are not ready")
        contract_hash = _hash(coordinate_contract_hash, "coordinate_contract_hash")
        calibration_hash = _hash(calibration_bundle_hash, "calibration_bundle_hash")
        if build.get("productionMapEligible") is not True:
            raise PipelineError(
                "engineering or unsealed captures cannot enter the map version store"
            )
        source_contracts = build.get("sourceCaptureContracts")
        if not isinstance(source_contracts, list) or not source_contracts:
            raise PipelineError("production build has no capture contracts")
        for source in source_contracts:
            binding = source.get("calibrationBinding") if isinstance(source, dict) else None
            if not isinstance(binding, dict):
                raise PipelineError("production build has no calibration binding")
            if binding.get("coordinateContractSha256") != contract_hash:
                raise PipelineError("capture uses a different coordinate contract")
            if binding.get("sensorInternalCalibrationSha256") != calibration_hash:
                raise PipelineError("capture uses a different MID-360 internal calibration")
        artifacts = build["artifacts"]
        notes = "Generated by mapping build %s" % build["buildId"]
        try:
            version_artifacts = {
                "glim_dump": Path(artifacts["glimDump"]),
                "map_cloud": Path(artifacts["mapCloud"]),
                "map_quality": Path(artifacts["mapQuality"]),
                "potree": Path(artifacts["potree"]),
                "site_overview": Path(artifacts["siteOverview"]),
                "stability_evidence": Path(artifacts["stabilityEvidence"]),
                "review_tasks": Path(artifacts["reviewTasks"]),
            }
            if artifacts.get("dynamicMapAnalysis"):
                version_artifacts["dynamic_map_analysis"] = Path(
                    artifacts["dynamicMapAnalysis"]
                )
            if artifacts.get("referenceRoute"):
                version_artifacts["reference_route"] = Path(artifacts["referenceRoute"])
            if artifacts.get("captureManifests"):
                version_artifacts["capture_manifests"] = Path(
                    artifacts["captureManifests"]
                )
            manifest = map_store.create_version(
                site_id=build["siteId"],
                created_by=created_by,
                source_session_ids=build["sourceSessionIds"],
                artifacts=version_artifacts,
                coordinate_contract_hash=contract_hash,
                calibration_hash=calibration_hash,
                purpose="review",
                notes=notes,
                version_id=version_id,
            )
        except Exception as exc:
            if version_id is None:
                raise
            try:
                existing = map_store.verify(version_id)
            except Exception:
                raise exc
            if (
                existing.get("purpose") != "review"
                or existing.get("siteId") != build["siteId"]
                or existing.get("sourceSessionIds")
                != sorted(build["sourceSessionIds"])
                or existing.get("coordinateContractHash") != contract_hash
                or existing.get("calibrationHash") != calibration_hash
                or existing.get("notes") != notes
            ):
                raise PipelineError(
                    "deterministic review version belongs to different evidence"
                )
            manifest = existing
        build["state"] = "review_version_published"
        build["mapVersionId"] = manifest["versionId"]
        build["mapManifestHash"] = manifest["manifestHash"]
        build["updatedAt"] = time.time()
        _atomic_json(path, build)
        _append_event(
            path.parent,
            "review_version",
            "published",
            buildId=build_id,
            versionId=manifest["versionId"],
            manifestHash=manifest["manifestHash"],
        )
        return manifest

    def _glim_rosbag_command(
        self,
        bag_path: Path,
        config_path: Path,
        dump_path: Path,
    ) -> List[str]:
        return [
            self.ros2_executable,
            "run",
            "glim_ros",
            "glim_rosbag",
            str(bag_path),
            "--ros-args",
            "-p",
            "config_path:=%s" % config_path,
            "-p",
            "dump_path:=%s" % dump_path,
            "-p",
            "auto_quit:=true",
        ]

    def _read_session_job(self, session_id: str) -> Tuple[Dict[str, Any], Path]:
        session_id = _identifier(session_id, "session_id")
        path = self.sessions_root / session_id / "job.json"
        return self._read_record(path, "go2.mapping_session_job.v1"), path

    def _read_build(self, build_id: str) -> Tuple[Dict[str, Any], Path]:
        build_id = _identifier(build_id, "build_id")
        path = self.builds_root / build_id / "build.json"
        return self._read_record(path, "go2.mapping_build.v1"), path

    @staticmethod
    def _read_record(path: Path, schema: str) -> Dict[str, Any]:
        try:
            value = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise PipelineError("mapping record unavailable: %s" % exc)
        if not isinstance(value, dict) or value.get("schema") != schema:
            raise PipelineError("unsupported mapping record schema")
        return value
