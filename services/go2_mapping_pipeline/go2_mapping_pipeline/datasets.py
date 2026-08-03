"""Inventory rosbag datasets without overstating what they can prove.

The catalog is intentionally cheap: it hashes metadata, not multi-gigabyte bag
payloads.  A dataset is fully hashed only when it is sealed into a validation
run by :func:`replay_dataset_identity`.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any, Callable, Dict, Iterable, Mapping, Optional


class DatasetCatalogError(ValueError):
    """Raised when a rosbag metadata record is unsafe or unreadable."""


def _canonical_json(value: Any) -> bytes:
    return json.dumps(
        value,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")


def _default_yaml_loader(text: str) -> Any:
    try:
        import yaml
    except ImportError as exc:
        raise DatasetCatalogError(
            "dataset catalog requires PyYAML 6.0.2"
        ) from exc
    return yaml.safe_load(text)


def _topic_records(information: Mapping[str, Any]) -> Dict[str, Dict[str, Any]]:
    result: Dict[str, Dict[str, Any]] = {}
    records = information.get("topics_with_message_count", [])
    if not isinstance(records, list):
        raise DatasetCatalogError("topics_with_message_count must be an array")
    for record in records:
        if not isinstance(record, Mapping):
            raise DatasetCatalogError("topic record must be an object")
        metadata = record.get("topic_metadata")
        if not isinstance(metadata, Mapping):
            raise DatasetCatalogError("topic record has no topic_metadata")
        name = str(metadata.get("name", "")).strip()
        message_type = str(metadata.get("type", "")).strip()
        if not name.startswith("/") or not message_type:
            raise DatasetCatalogError("topic name/type is invalid")
        if name in result:
            raise DatasetCatalogError("duplicate topic in metadata: %s" % name)
        result[name] = {
            "type": message_type,
            "messageCount": int(record.get("message_count", 0)),
        }
    return result


def _has_topic(
    topics: Mapping[str, Mapping[str, Any]],
    name: str,
    message_type: str,
) -> bool:
    return (
        name in topics
        and topics[name].get("type") == message_type
        and int(topics[name].get("messageCount", 0)) > 0
    )


def _has_external_reference(topics: Mapping[str, Mapping[str, Any]]) -> bool:
    prefixes = (
        "/validation/reference_pose",
        "/ground_truth",
        "/mocap/",
        "/motion_capture/",
        "/rtk/",
        "/survey/",
    )
    return any(
        any(name == prefix.rstrip("/") or name.startswith(prefix) for prefix in prefixes)
        for name in topics
    )


def _capabilities(topics: Mapping[str, Mapping[str, Any]]) -> Dict[str, bool]:
    direct_glim = (
        _has_topic(topics, "/mapping/livox/lidar", "sensor_msgs/msg/PointCloud2")
        and _has_topic(topics, "/mapping/livox/imu", "sensor_msgs/msg/Imu")
    )
    cross_pass_stability = direct_glim and _has_topic(
        topics,
        "/mapping/acquisition_pass",
        "std_msgs/msg/String",
    )
    legacy_livox = (
        _has_topic(topics, "/livox/lidar", "livox_ros_driver2/msg/CustomMsg")
        and _has_topic(topics, "/livox/imu", "sensor_msgs/msg/Imu")
    )
    localization = (
        _has_topic(topics, "/cloud_registered_body", "sensor_msgs/msg/PointCloud2")
        and _has_topic(topics, "/Odometry", "nav_msgs/msg/Odometry")
    )
    control = (
        _has_topic(topics, "/cmd_vel", "geometry_msgs/msg/Twist")
        and _has_topic(topics, "/patrol_cmd", "geometry_msgs/msg/Twist")
    )
    external_reference = _has_external_reference(topics)
    return {
        "directGlimInput": direct_glim,
        "mappingPipelineRegression": direct_glim or legacy_livox,
        "crossPassStabilityInput": cross_pass_stability,
        "legacyLivoxConvertible": legacy_livox,
        "localizationRegression": localization,
        "controlRegression": control,
        "externalAccuracyReference": external_reference,
        "activationAccuracyEvidence": external_reference and localization,
    }


def _limitations(capabilities: Mapping[str, bool]) -> list[str]:
    limitations = []
    if not capabilities["directGlimInput"]:
        if capabilities["legacyLivoxConvertible"]:
            limitations.append("legacy_livox_custommsg_requires_deterministic_conversion")
        else:
            limitations.append("no_raw_glim_mapping_input")
    if not capabilities["externalAccuracyReference"]:
        limitations.append("no_external_reference_cannot_certify_position_or_yaw_accuracy")
    if capabilities["directGlimInput"] and not capabilities["crossPassStabilityInput"]:
        limitations.append("no_pass_marker_cannot_generate_cross_pass_stability")
    if not capabilities["controlRegression"]:
        limitations.append("no_end_to_end_control_commands")
    return limitations


def _regular_relative_file(root: Path, relative: Any) -> Path:
    value = str(relative).strip()
    candidate = (root / value).resolve()
    if not value or candidate.parent != root.resolve() or candidate.is_symlink():
        raise DatasetCatalogError("unsafe rosbag relative file path: %r" % relative)
    if not candidate.is_file():
        raise DatasetCatalogError("rosbag data file is missing: %s" % candidate)
    return candidate


def _catalog_entry(
    root: Path,
    metadata_path: Path,
    load_yaml: Callable[[str], Any],
) -> Dict[str, Any]:
    if metadata_path.is_symlink():
        raise DatasetCatalogError("metadata symlink is not allowed")
    raw = metadata_path.read_text(encoding="utf-8")
    payload = load_yaml(raw)
    if not isinstance(payload, Mapping):
        raise DatasetCatalogError("metadata is empty or is not an object")
    information = payload.get("rosbag2_bagfile_information")
    if not isinstance(information, Mapping):
        raise DatasetCatalogError("unsupported rosbag metadata")
    topics = _topic_records(information)
    relative_files = information.get("relative_file_paths", [])
    if not isinstance(relative_files, list) or not relative_files:
        raise DatasetCatalogError("rosbag metadata has no data files")
    data_files = []
    for relative_file in relative_files:
        path = _regular_relative_file(metadata_path.parent, relative_file)
        data_files.append({"path": path.name, "size": path.stat().st_size})
    capabilities = _capabilities(topics)
    duration = information.get("duration", {})
    duration_ns = (
        int(duration.get("nanoseconds", 0))
        if isinstance(duration, Mapping)
        else 0
    )
    return {
        "datasetId": metadata_path.parent.relative_to(root).as_posix(),
        "metadataPath": metadata_path.relative_to(root).as_posix(),
        "metadataHash": hashlib.sha256(raw.encode("utf-8")).hexdigest(),
        "storageIdentifier": information.get("storage_identifier"),
        "durationS": duration_ns / 1.0e9,
        "messageCount": int(information.get("message_count", 0)),
        "dataFiles": data_files,
        "topics": topics,
        "capabilities": capabilities,
        "limitations": _limitations(capabilities),
    }


def catalog_datasets(
    root: Path,
    *,
    yaml_loader: Optional[Callable[[str], Any]] = None,
    strict: bool = False,
) -> Dict[str, Any]:
    root = Path(root).resolve()
    if root.is_symlink() or not root.is_dir():
        raise DatasetCatalogError("dataset root must be a regular directory")
    load_yaml = yaml_loader or _default_yaml_loader
    entries = []
    invalid_entries = []
    for metadata_path in sorted(root.rglob("metadata.yaml")):
        try:
            entries.append(_catalog_entry(root, metadata_path, load_yaml))
        except (DatasetCatalogError, OSError, UnicodeError, ValueError, TypeError) as exc:
            if strict:
                raise DatasetCatalogError(
                    "%s: %s" % (metadata_path.relative_to(root), exc)
                ) from exc
            invalid_entries.append(
                {
                    "metadataPath": metadata_path.relative_to(root).as_posix(),
                    "error": str(exc),
                }
            )
    catalog = {
        "schema": "go2.replay_dataset_catalog.v1",
        "sourceRoot": str(root),
        "datasetCount": len(entries),
        "invalidDatasetCount": len(invalid_entries),
        "datasets": entries,
        "invalidDatasets": invalid_entries,
    }
    catalog["catalogHash"] = hashlib.sha256(
        _canonical_json({"datasets": entries, "invalidDatasets": invalid_entries})
    ).hexdigest()
    return catalog


def write_dataset_catalog(catalog: Mapping[str, Any], output: Path) -> None:
    output = Path(output)
    if output.exists():
        raise DatasetCatalogError("catalog output already exists: %s" % output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        json.dumps(catalog, ensure_ascii=False, sort_keys=True, indent=2) + "\n",
        encoding="utf-8",
    )
