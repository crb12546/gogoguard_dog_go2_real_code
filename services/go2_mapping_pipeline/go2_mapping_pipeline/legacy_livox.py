"""Deterministic, provenance-preserving migration of legacy Livox ROS 2 bags.

The old robot recorded ``livox_ros_driver2/msg/CustomMsg``.  GLIM requires
``sensor_msgs/msg/PointCloud2`` with a per-point time field.  This module
reconstructs the exact packed PointXYZRTLT layout emitted by Livox driver 2 in
PointCloud2 mode and corrects the old bag-record backlog to sensor event time.

It intentionally does not invent acquisition-pass markers.  Converted bags
are valid for GLIM research and mapping-pipeline regression, but not for
automatic cross-pass stability or production map release evidence.
"""

from __future__ import annotations

import hashlib
import importlib.metadata
import json
import math
import os
import shutil
import statistics
import struct
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Optional, Sequence


ROSBAGS_VERSION = "0.11.3"
SCHEMA = "go2.legacy_livox_conversion.v1"
TOOL_VERSION = "go2-legacy-livox-converter-v1"
SOURCE_LIDAR_TOPIC = "/livox/lidar"
SOURCE_IMU_TOPIC = "/livox/imu"
TARGET_LIDAR_TOPIC = "/mapping/livox/lidar"
TARGET_IMU_TOPIC = "/mapping/livox/imu"
CUSTOM_MSG_TYPE = "livox_ros_driver2/msg/CustomMsg"
POINTCLOUD2_TYPE = "sensor_msgs/msg/PointCloud2"
IMU_TYPE = "sensor_msgs/msg/Imu"
POINT_STRUCT = struct.Struct("<ffffBBd")
MAXIMUM_SCAN_OFFSET_NS = 500_000_000
MAXIMUM_RECORD_DELAY_NS = 60_000_000_000


class LegacyLivoxConversionError(ValueError):
    """Raised when a legacy bag cannot be migrated without guessing."""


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


def _regular_files(root: Path) -> Iterable[Path]:
    for path in sorted(root.rglob("*")):
        if path.is_symlink():
            raise LegacyLivoxConversionError("bag tree contains a symlink: %s" % path)
        if path.is_file():
            yield path
        elif not path.is_dir():
            raise LegacyLivoxConversionError("bag tree contains a special file: %s" % path)


def _directory_identity(root: Path) -> Dict[str, Any]:
    files = [
        {
            "path": path.relative_to(root).as_posix(),
            "size": path.stat().st_size,
            "sha256": _sha256_file(path),
        }
        for path in _regular_files(root)
    ]
    if not files:
        raise LegacyLivoxConversionError("bag directory contains no regular files")
    return {
        "files": files,
        "fileSetHash": hashlib.sha256(_canonical_json(files)).hexdigest(),
    }


def _stamp_ns(stamp: Any) -> int:
    try:
        sec = int(stamp.sec)
        nanosec = int(stamp.nanosec)
    except (AttributeError, TypeError, ValueError) as exc:
        raise LegacyLivoxConversionError("message has an invalid ROS timestamp") from exc
    if sec < 0 or nanosec < 0 or nanosec >= 1_000_000_000:
        raise LegacyLivoxConversionError("message timestamp is outside ROS 2 range")
    value = sec * 1_000_000_000 + nanosec
    if value <= 0:
        raise LegacyLivoxConversionError("message timestamp is zero")
    return value


def _ns_parts(value: int) -> tuple[int, int]:
    if value <= 0:
        raise LegacyLivoxConversionError("sensor event timestamp must be positive")
    sec, nanosec = divmod(int(value), 1_000_000_000)
    if sec > 2_147_483_647:
        raise LegacyLivoxConversionError("sensor event timestamp exceeds ROS 2 int32 seconds")
    return sec, nanosec


def pack_custom_points(message: Any) -> bytes:
    """Pack CustomMsg points in the exact 26-byte Livox PointXYZRTLT layout."""
    try:
        points = list(message.points)
        point_num = int(message.point_num)
        timebase = int(message.timebase)
    except (AttributeError, TypeError, ValueError) as exc:
        raise LegacyLivoxConversionError("legacy LiDAR message is incomplete") from exc
    if point_num != len(points) or point_num < 100 or point_num > 1_000_000:
        raise LegacyLivoxConversionError("legacy LiDAR point_num does not match a safe payload")
    if timebase <= 0:
        raise LegacyLivoxConversionError("legacy LiDAR timebase is invalid")
    payload = bytearray(point_num * POINT_STRUCT.size)
    for index, point in enumerate(points):
        try:
            offset = int(point.offset_time)
            x = float(point.x)
            y = float(point.y)
            z = float(point.z)
            reflectivity = int(point.reflectivity)
            tag = int(point.tag)
            line = int(point.line)
        except (AttributeError, TypeError, ValueError) as exc:
            raise LegacyLivoxConversionError(
                "legacy LiDAR point %d is incomplete" % index
            ) from exc
        if (
            offset < 0
            or offset > MAXIMUM_SCAN_OFFSET_NS
            or not all(math.isfinite(value) for value in (x, y, z))
            or reflectivity < 0
            or reflectivity > 255
            or tag < 0
            or tag > 255
            or line < 0
            or line > 255
        ):
            raise LegacyLivoxConversionError(
                "legacy LiDAR point %d violates the Livox field contract" % index
            )
        POINT_STRUCT.pack_into(
            payload,
            index * POINT_STRUCT.size,
            x,
            y,
            z,
            float(reflectivity),
            tag,
            line,
            float(timebase + offset),
        )
    return bytes(payload)


def _load_rosbags() -> Dict[str, Any]:
    try:
        installed = importlib.metadata.version("rosbags")
    except importlib.metadata.PackageNotFoundError as exc:
        raise LegacyLivoxConversionError(
            "legacy conversion requires pinned rosbags==%s" % ROSBAGS_VERSION
        ) from exc
    if installed != ROSBAGS_VERSION:
        raise LegacyLivoxConversionError(
            "legacy conversion requires rosbags==%s, found %s"
            % (ROSBAGS_VERSION, installed)
        )
    try:
        import numpy
        from rosbags.rosbag2 import Reader, Writer
        from rosbags.typesys import Stores, get_typestore, get_types_from_msg
    except ImportError as exc:
        raise LegacyLivoxConversionError("rosbags runtime is incomplete") from exc
    return {
        "numpy": numpy,
        "Reader": Reader,
        "Writer": Writer,
        "Stores": Stores,
        "get_typestore": get_typestore,
        "get_types_from_msg": get_types_from_msg,
    }


def _typestore(runtime: Mapping[str, Any], custom_point_msg: Path, custom_msg: Path) -> Any:
    for path in (custom_point_msg, custom_msg):
        if path.is_symlink() or not path.is_file():
            raise LegacyLivoxConversionError("Livox message definition is unavailable: %s" % path)
    store = runtime["get_typestore"](runtime["Stores"].ROS2_FOXY)
    definitions: Dict[str, Any] = {}
    definitions.update(
        runtime["get_types_from_msg"](
            custom_point_msg.read_text(encoding="utf-8"),
            "livox_ros_driver2/msg/CustomPoint",
        )
    )
    definitions.update(
        runtime["get_types_from_msg"](
            custom_msg.read_text(encoding="utf-8"),
            CUSTOM_MSG_TYPE,
        )
    )
    store.register(definitions)
    return store


def _delay_summary(values_ns: Sequence[int]) -> Dict[str, float]:
    if not values_ns:
        raise LegacyLivoxConversionError("cannot summarize an empty timestamp stream")
    return {
        "minimumMs": min(values_ns) / 1.0e6,
        "medianMs": statistics.median(values_ns) / 1.0e6,
        "maximumMs": max(values_ns) / 1.0e6,
    }


def _point_fields(store: Any) -> list[Any]:
    field = store.types["sensor_msgs/msg/PointField"]
    return [
        field(name="x", offset=0, datatype=field.FLOAT32, count=1),
        field(name="y", offset=4, datatype=field.FLOAT32, count=1),
        field(name="z", offset=8, datatype=field.FLOAT32, count=1),
        field(name="intensity", offset=12, datatype=field.FLOAT32, count=1),
        field(name="tag", offset=16, datatype=field.UINT8, count=1),
        field(name="line", offset=17, datatype=field.UINT8, count=1),
        field(name="timestamp", offset=18, datatype=field.FLOAT64, count=1),
    ]


def _pointcloud2(store: Any, numpy: Any, message: Any) -> Any:
    timebase = int(message.timebase)
    header_ns = _stamp_ns(message.header.stamp)
    if header_ns != timebase:
        raise LegacyLivoxConversionError(
            "legacy LiDAR header stamp does not exactly match timebase"
        )
    payload = pack_custom_points(message)
    sec, nanosec = _ns_parts(timebase)
    time_type = store.types["builtin_interfaces/msg/Time"]
    header_type = store.types["std_msgs/msg/Header"]
    cloud_type = store.types[POINTCLOUD2_TYPE]
    width = int(message.point_num)
    return cloud_type(
        header=header_type(
            stamp=time_type(sec=sec, nanosec=nanosec),
            frame_id="lidar_link",
        ),
        height=1,
        width=width,
        fields=_point_fields(store),
        is_bigendian=False,
        point_step=POINT_STRUCT.size,
        row_step=width * POINT_STRUCT.size,
        data=numpy.frombuffer(payload, dtype=numpy.uint8).copy(),
        is_dense=True,
    )


def _validate_source_connections(connections: Sequence[Any]) -> Dict[str, Any]:
    by_topic = {connection.topic: connection for connection in connections}
    expected = {
        SOURCE_LIDAR_TOPIC: CUSTOM_MSG_TYPE,
        SOURCE_IMU_TOPIC: IMU_TYPE,
    }
    actual = {topic: connection.msgtype for topic, connection in by_topic.items()}
    if actual != expected:
        raise LegacyLivoxConversionError(
            "legacy bag topic contract mismatch: expected %s, found %s"
            % (expected, actual)
        )
    if any(int(by_topic[topic].msgcount) <= 0 for topic in expected):
        raise LegacyLivoxConversionError("legacy bag contains an empty required topic")
    return by_topic


def _validate_output(
    output: Path,
    runtime: Mapping[str, Any],
    store: Any,
    expected_counts: Mapping[str, int],
) -> Dict[str, Any]:
    Reader = runtime["Reader"]
    expected_types = {
        TARGET_LIDAR_TOPIC: POINTCLOUD2_TYPE,
        TARGET_IMU_TOPIC: IMU_TYPE,
    }
    counts = {topic: 0 for topic in expected_types}
    first_timestamp: Optional[int] = None
    last_timestamp: Optional[int] = None
    previous_timestamp: Optional[int] = None
    with Reader(output) as reader:
        actual_types = {connection.topic: connection.msgtype for connection in reader.connections}
        if actual_types != expected_types:
            raise LegacyLivoxConversionError("converted bag topic contract is invalid")
        for connection, timestamp, raw in reader.messages():
            timestamp = int(timestamp)
            if previous_timestamp is not None and timestamp < previous_timestamp:
                raise LegacyLivoxConversionError("converted bag is not globally time ordered")
            previous_timestamp = timestamp
            first_timestamp = timestamp if first_timestamp is None else first_timestamp
            last_timestamp = timestamp
            counts[connection.topic] += 1
            message = store.deserialize_cdr(raw, connection.msgtype)
            if _stamp_ns(message.header.stamp) != timestamp:
                raise LegacyLivoxConversionError(
                    "converted message record time does not match sensor event time"
                )
            if connection.topic == TARGET_IMU_TOPIC:
                if message.header.frame_id != "lidar_imu":
                    raise LegacyLivoxConversionError("converted IMU frame is invalid")
                continue
            fields = [
                (field.name, int(field.offset), int(field.datatype), int(field.count))
                for field in message.fields
            ]
            if (
                message.header.frame_id != "lidar_link"
                or int(message.height) != 1
                or int(message.width) < 100
                or bool(message.is_bigendian)
                or int(message.point_step) != POINT_STRUCT.size
                or int(message.row_step) != int(message.width) * POINT_STRUCT.size
                or fields
                != [
                    ("x", 0, 7, 1),
                    ("y", 4, 7, 1),
                    ("z", 8, 7, 1),
                    ("intensity", 12, 7, 1),
                    ("tag", 16, 2, 1),
                    ("line", 17, 2, 1),
                    ("timestamp", 18, 8, 1),
                ]
            ):
                raise LegacyLivoxConversionError("converted PointCloud2 layout is invalid")
            data = memoryview(message.data).tobytes()
            if len(data) != int(message.row_step):
                raise LegacyLivoxConversionError("converted PointCloud2 data length is invalid")
            # PointXYZRTLT stores absolute nanoseconds in float64, matching the
            # Livox driver.  Epoch nanoseconds exceed float64's exact integer
            # range, so compare against the same representable boundary rather
            # than comparing the float to the exact ROS integer timestamp.
            minimum_point_time = float(timestamp)
            maximum_point_time = float(timestamp + MAXIMUM_SCAN_OFFSET_NS)
            for index in range(int(message.width)):
                x, y, z, intensity, tag, line, point_time = POINT_STRUCT.unpack_from(
                    data, index * POINT_STRUCT.size
                )
                if (
                    not all(math.isfinite(value) for value in (x, y, z, intensity, point_time))
                    or intensity < 0.0
                    or intensity > 255.0
                    or tag < 0
                    or line < 0
                    or point_time < minimum_point_time
                    or point_time > maximum_point_time
                ):
                    raise LegacyLivoxConversionError(
                        "converted PointCloud2 contains invalid point data"
                    )
    if counts != dict(expected_counts):
        raise LegacyLivoxConversionError(
            "converted message counts changed: expected %s, found %s"
            % (dict(expected_counts), counts)
        )
    if first_timestamp is None or last_timestamp is None:
        raise LegacyLivoxConversionError("converted bag is empty")
    return {
        "topics": expected_types,
        "messageCounts": counts,
        "firstEventTimeNs": first_timestamp,
        "lastEventTimeNs": last_timestamp,
        "globallyTimeOrdered": True,
    }


def convert_legacy_livox_bag(
    source: Path,
    output: Path,
    *,
    custom_point_msg: Path,
    custom_msg: Path,
) -> Dict[str, Any]:
    """Convert one immutable legacy bag and atomically publish the result."""
    source_input = Path(source)
    if source_input.is_symlink() or not source_input.is_dir():
        raise LegacyLivoxConversionError("source bag must be a regular directory")
    source = source_input.resolve()
    output_input = Path(output)
    if output_input.exists() or output_input.is_symlink():
        raise LegacyLivoxConversionError("output path already exists")
    if not output_input.name or output_input.name in {".", ".."}:
        raise LegacyLivoxConversionError("output path is invalid")
    output_parent = output_input.parent
    if output_parent.is_symlink() or not output_parent.is_dir():
        raise LegacyLivoxConversionError("output parent must be an existing regular directory")
    output = output_parent.resolve() / output_input.name
    source_identity = _directory_identity(source)
    runtime = _load_rosbags()
    store = _typestore(runtime, Path(custom_point_msg), Path(custom_msg))
    Reader = runtime["Reader"]
    Writer = runtime["Writer"]
    numpy = runtime["numpy"]

    temporary_container = Path(
        tempfile.mkdtemp(prefix=".%s." % output.name, dir=str(output.parent))
    )
    staged = temporary_container / "bag"
    lidar_delays: list[int] = []
    imu_delays: list[int] = []
    source_frames = {"lidar": set(), "imu": set()}
    previous_event = {SOURCE_LIDAR_TOPIC: None, SOURCE_IMU_TOPIC: None}
    counts = {TARGET_LIDAR_TOPIC: 0, TARGET_IMU_TOPIC: 0}
    try:
        with Reader(source) as reader:
            source_connections = _validate_source_connections(reader.connections)
            with Writer(staged, version=9) as writer:
                lidar_output = writer.add_connection(
                    TARGET_LIDAR_TOPIC,
                    POINTCLOUD2_TYPE,
                    typestore=store,
                    offered_qos_profiles=source_connections[SOURCE_LIDAR_TOPIC].ext.offered_qos_profiles,
                )
                imu_output = writer.add_connection(
                    TARGET_IMU_TOPIC,
                    IMU_TYPE,
                    typestore=store,
                    offered_qos_profiles=source_connections[SOURCE_IMU_TOPIC].ext.offered_qos_profiles,
                )
                for connection, record_timestamp, raw in reader.messages():
                    message = store.deserialize_cdr(raw, connection.msgtype)
                    if connection.topic == SOURCE_LIDAR_TOPIC:
                        event_timestamp = int(message.timebase)
                        source_frames["lidar"].add(str(message.header.frame_id))
                        converted = _pointcloud2(store, numpy, message)
                        serialized = store.serialize_cdr(converted, POINTCLOUD2_TYPE)
                        target_connection = lidar_output
                        delays = lidar_delays
                        target_topic = TARGET_LIDAR_TOPIC
                    else:
                        event_timestamp = _stamp_ns(message.header.stamp)
                        source_frames["imu"].add(str(message.header.frame_id))
                        message.header.frame_id = "lidar_imu"
                        serialized = store.serialize_cdr(message, IMU_TYPE)
                        target_connection = imu_output
                        delays = imu_delays
                        target_topic = TARGET_IMU_TOPIC
                    prior = previous_event[connection.topic]
                    if prior is not None and event_timestamp < prior:
                        raise LegacyLivoxConversionError(
                            "legacy %s sensor event time is not monotonic"
                            % connection.topic
                        )
                    previous_event[connection.topic] = event_timestamp
                    delay = int(record_timestamp) - event_timestamp
                    if abs(delay) > MAXIMUM_RECORD_DELAY_NS:
                        raise LegacyLivoxConversionError(
                            "legacy bag record delay exceeds the safe normalization limit"
                        )
                    delays.append(delay)
                    writer.write(target_connection, event_timestamp, serialized)
                    counts[target_topic] += 1

        expected_counts = {
            TARGET_LIDAR_TOPIC: int(source_connections[SOURCE_LIDAR_TOPIC].msgcount),
            TARGET_IMU_TOPIC: int(source_connections[SOURCE_IMU_TOPIC].msgcount),
        }
        verification = _validate_output(staged, runtime, store, expected_counts)
        source_identity_after_read = _directory_identity(source)
        if source_identity_after_read != source_identity:
            raise LegacyLivoxConversionError(
                "source bag changed while it was being converted"
            )
        bag_identity = _directory_identity(staged)
        report = {
            "schema": SCHEMA,
            "toolVersion": TOOL_VERSION,
            "createdAt": time.time(),
            "rosbagsVersion": ROSBAGS_VERSION,
            "source": {
                "path": str(source),
                "identity": source_identity,
                "unchangedAfterRead": True,
                "topics": {
                    SOURCE_LIDAR_TOPIC: CUSTOM_MSG_TYPE,
                    SOURCE_IMU_TOPIC: IMU_TYPE,
                },
                "frames": {
                    key: sorted(values) for key, values in source_frames.items()
                },
            },
            "conversion": {
                "targetTopics": {
                    TARGET_LIDAR_TOPIC: POINTCLOUD2_TYPE,
                    TARGET_IMU_TOPIC: IMU_TYPE,
                },
                "pointLayout": {
                    "name": "Livox PointXYZRTLT",
                    "pointStep": POINT_STRUCT.size,
                    "timestamp": "float64 absolute sensor time in nanoseconds",
                },
                "recordTimestampNormalization": {
                    "rule": "rewrite bag record time to ROS header/timebase sensor event time",
                    "lidarOriginalDelay": _delay_summary(lidar_delays),
                    "imuOriginalDelay": _delay_summary(imu_delays),
                },
                "frameNormalization": {
                    "lidar": "lidar_link",
                    "imu": "lidar_imu",
                },
                "acquisitionPassMarkerAdded": False,
            },
            "outputBagIdentity": bag_identity,
            "verification": verification,
            "limitations": [
                "historical_conversion_has_no_acquisition_pass_marker",
                "cannot_generate_cross_pass_stability_or_production_release_evidence",
                "valid_for_glim_research_and_mapping_pipeline_regression_only",
            ],
        }
        report_path = staged / "conversion.json"
        report_path.write_text(
            json.dumps(report, ensure_ascii=False, sort_keys=True, indent=2) + "\n",
            encoding="utf-8",
        )
        os.rename(str(staged), str(output))
        try:
            temporary_container.rmdir()
        except OSError:
            # The published bag is already complete and immutable.  A harmless
            # staging-directory cleanup failure must not turn that success into
            # a reported conversion failure.
            pass
        return report
    except Exception:
        if temporary_container.exists():
            shutil.rmtree(str(temporary_container))
        raise
