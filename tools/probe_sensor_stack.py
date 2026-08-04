#!/usr/bin/env python3
"""Read-only ROS 2 probe for live Go2 LiDAR, odometry, and stationary state."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import struct
import time
from pathlib import Path


def _stamp(message):
    header = getattr(message, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return None
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def _frame(message):
    return str(getattr(getattr(message, "header", None), "frame_id", ""))


def _vector3(value):
    return [float(value.x), float(value.y), float(value.z)]


def _point_timestamp_profile(message):
    """Decode and validate Driver2's absolute nanosecond point timestamps."""
    timestamp_fields = [field for field in message.fields if field.name == "timestamp"]
    point_step = int(message.point_step)
    width = int(message.width)
    height = int(message.height)
    row_step = int(message.row_step)
    data = memoryview(message.data)
    header = message.header.stamp
    header_ns = int(header.sec) * 1_000_000_000 + int(header.nanosec)
    profile = {
        "encoding": "absolute_sensor_event_time_ns",
        "fieldOffset": None,
        "fieldDatatype": None,
        "fieldCount": None,
        "firstNs": None,
        "lastNs": None,
        "minimumNs": None,
        "maximumNs": None,
        "spanNs": None,
        "firstToHeaderDeltaNs": None,
        "nonFiniteCount": 0,
        "negativeCount": 0,
        "regressionCount": 0,
        "contractPassed": False,
    }
    if len(timestamp_fields) != 1 or width <= 0 or height <= 0:
        return profile
    field = timestamp_fields[0]
    field_offset = int(field.offset)
    field_datatype = int(field.datatype)
    field_count = int(field.count)
    profile.update(
        {
            "fieldOffset": field_offset,
            "fieldDatatype": field_datatype,
            "fieldCount": field_count,
        }
    )
    layout_valid = (
        not bool(message.is_bigendian)
        and point_step == 26
        and row_step == width * point_step
        and len(data) == row_step * height
        and field_offset == 18
        and field_datatype == 8  # sensor_msgs/PointField.FLOAT64
        and field_count == 1
        and field_offset + 8 <= point_step
    )
    if not layout_valid:
        return profile

    first_value = None
    last_value = None
    minimum = math.inf
    maximum = -math.inf
    previous = None
    for row in range(height):
        row_offset = row * row_step
        for column in range(width):
            offset = row_offset + column * point_step + field_offset
            value = float(struct.unpack_from("<d", data, offset)[0])
            if not math.isfinite(value):
                profile["nonFiniteCount"] += 1
                continue
            if value < 0.0:
                profile["negativeCount"] += 1
            if previous is not None and value + 1.0 < previous:
                profile["regressionCount"] += 1
            if first_value is None:
                first_value = value
            last_value = value
            minimum = min(minimum, value)
            maximum = max(maximum, value)
            previous = value

    if first_value is None or last_value is None:
        return profile
    span = maximum - minimum
    first_to_header_delta = abs(first_value - float(header_ns))
    profile.update(
        {
            "firstNs": first_value,
            "lastNs": last_value,
            "minimumNs": minimum,
            "maximumNs": maximum,
            "spanNs": span,
            "firstToHeaderDeltaNs": first_to_header_delta,
        }
    )
    profile["contractPassed"] = (
        profile["nonFiniteCount"] == 0
        and profile["negativeCount"] == 0
        and profile["regressionCount"] == 0
        and first_value > 0.0
        and first_to_header_delta <= 1.0e6
        and 1.0e6 <= span <= 200.0e6
        and last_value > first_value
    )
    return profile


def _sample(topic, message):
    if topic == "/livox/lidar":
        return {
            "stamp": _stamp(message),
            "frameId": _frame(message),
            "pointCount": int(getattr(message, "point_num", 0)),
        }
    if topic == "/mapping/livox/lidar":
        return {
            "stamp": _stamp(message),
            "frameId": _frame(message),
            "pointCount": int(message.width) * int(message.height),
            "fields": [str(field.name) for field in message.fields],
            "pointStep": int(message.point_step),
            "timestampProfile": _point_timestamp_profile(message),
        }
    if topic in {"/livox/imu", "/mapping/livox/imu"}:
        return {
            "stamp": _stamp(message),
            "frameId": _frame(message),
            "angularVelocity": _vector3(message.angular_velocity),
            "linearAcceleration": _vector3(message.linear_acceleration),
        }
    if topic == "/Odometry":
        pose = message.pose.pose
        twist = message.twist.twist
        return {
            "stamp": _stamp(message),
            "frameId": _frame(message),
            "childFrameId": str(message.child_frame_id),
            "position": _vector3(pose.position),
            "orientation": [
                float(pose.orientation.x),
                float(pose.orientation.y),
                float(pose.orientation.z),
                float(pose.orientation.w),
            ],
            "linearVelocity": _vector3(twist.linear),
            "angularVelocity": _vector3(twist.angular),
        }
    if topic in {"/cloud_registered_body", "/navigation/cloud_body"}:
        return {
            "stamp": _stamp(message),
            "frameId": _frame(message),
            "pointCount": int(message.width) * int(message.height),
            "fields": [str(field.name) for field in message.fields],
        }
    if topic == "/lf/sportmodestate":
        velocity = list(getattr(message, "velocity", []))
        return {
            "velocity": [float(value) for value in velocity[:3]],
            "errorCode": int(getattr(message, "error_code", -1)),
            "mode": int(getattr(message, "mode", -1)),
        }
    raise ValueError("unsupported topic: %s" % topic)


def _distance(first, last):
    if not first or not last:
        return None
    return math.sqrt(
        sum(
            (float(last["position"][index]) - float(first["position"][index])) ** 2
            for index in range(3)
        )
    )


def _canonical(payload):
    return (
        json.dumps(
            payload,
            ensure_ascii=False,
            sort_keys=True,
            indent=2,
            allow_nan=False,
        )
        + "\n"
    ).encode("utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration-s", type=float, default=6.0)
    parser.add_argument("--output", type=Path)
    source_group = parser.add_mutually_exclusive_group()
    source_group.add_argument(
        "--source-only",
        action="store_true",
        help="observe raw Livox and Unitree state without requiring LIO outputs",
    )
    source_group.add_argument(
        "--mapping-source-only",
        action="store_true",
        help="observe timestamped mapping PointCloud2 and Unitree state only",
    )
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration_s) or not 2.0 <= args.duration_s <= 30.0:
        parser.error("--duration-s must be between 2 and 30")

    import rclpy
    from livox_ros_driver2.msg import CustomMsg
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, PointCloud2
    from unitree_go.msg import SportModeState

    started_at = time.time()
    rclpy.init()
    node = Node("go2_read_only_sensor_probe")
    graph_types = {
        name: sorted(types) for name, types in node.get_topic_names_and_types()
    }
    source_only = args.source_only or args.mapping_source_only
    lidar_topic = (
        "/mapping/livox/lidar"
        if args.mapping_source_only
        else "/livox/lidar"
    )
    imu_topic = (
        "/mapping/livox/imu"
        if args.mapping_source_only
        else "/livox/imu"
    )
    source_specifications = {
        lidar_topic: PointCloud2 if args.mapping_source_only else CustomMsg,
        imu_topic: Imu,
        "/lf/sportmodestate": SportModeState,
    }
    cloud_topic = None
    specifications = dict(source_specifications)
    if not source_only:
        cloud_topic = (
            "/navigation/cloud_body"
            if "/navigation/cloud_body" in graph_types
            else "/cloud_registered_body"
        )
        specifications.update(
            {
                "/Odometry": Odometry,
                cloud_topic: PointCloud2,
            }
        )
    observations = {
        name: {
            "count": 0,
            "firstReceivedMonotonic": None,
            "lastReceivedMonotonic": None,
            "first": None,
            "last": None,
        }
        for name in specifications
    }
    sport_max_linear = 0.0
    sport_max_yaw = 0.0

    def callback_for(topic):
        def callback(message):
            nonlocal sport_max_linear, sport_max_yaw
            received = time.monotonic()
            received_epoch = time.time()
            value = _sample(topic, message)
            record = observations[topic]
            record["count"] += 1
            record["lastReceivedMonotonic"] = received
            record["last"] = value
            if record["first"] is None:
                record["firstReceivedMonotonic"] = received
                record["first"] = value
            stamp = value.get("stamp")
            if stamp is not None:
                age_ms = (received_epoch - float(stamp)) * 1000.0
                stamp_age = record.setdefault(
                    "sourceStampAgeMs",
                    {
                        "first": age_ms,
                        "last": age_ms,
                        "minimum": age_ms,
                        "maximum": age_ms,
                        "sum": 0.0,
                        "samples": 0,
                    },
                )
                stamp_age["last"] = age_ms
                stamp_age["minimum"] = min(stamp_age["minimum"], age_ms)
                stamp_age["maximum"] = max(stamp_age["maximum"], age_ms)
                stamp_age["sum"] += age_ms
                stamp_age["samples"] += 1
            if topic == "/mapping/livox/lidar":
                frame_passed = bool(value["timestampProfile"]["contractPassed"])
                record["timestampContractAllFramesPassed"] = (
                    record.get("timestampContractAllFramesPassed", True)
                    and frame_passed
                )
            if topic == "/lf/sportmodestate" and len(value["velocity"]) == 3:
                sport_max_linear = max(
                    sport_max_linear,
                    math.hypot(value["velocity"][0], value["velocity"][1]),
                )
                sport_max_yaw = max(sport_max_yaw, abs(value["velocity"][2]))
        return callback

    subscriptions = [
        node.create_subscription(kind, topic, callback_for(topic), qos_profile_sensor_data)
        for topic, kind in specifications.items()
    ]
    deadline = time.monotonic() + args.duration_s
    while rclpy.ok() and time.monotonic() < deadline:
        # spin_once dispatches at most one callback.  A 100 ms timeout would
        # throttle the combined 200 Hz IMU + LiDAR + odometry graph and make
        # the observer fabricate a low-rate failure.  A 1 ms ceiling keeps
        # the read-only probe ahead of the producer queues on Foxy and Humble.
        rclpy.spin_once(node, timeout_sec=min(0.001, deadline - time.monotonic()))

    def publishers_for(topic):
        publishers = []
        try:
            for endpoint in node.get_publishers_info_by_topic(topic):
                publishers.append(
                    {
                        "nodeName": str(endpoint.node_name),
                        "nodeNamespace": str(endpoint.node_namespace),
                        "topicType": str(endpoint.topic_type),
                    }
                )
        except (AttributeError, RuntimeError):
            publishers = [
                {"nodeName": "graph_query_unavailable", "nodeNamespace": "", "topicType": ""}
            ]
        return publishers

    command_publishers = {
        topic: publishers_for(topic) for topic in ("/cmd_vel", "/patrol_cmd")
    }
    # Unitree's own bare-DDS applications permanently expose request writers.
    # Record that background surface, but do not infer a sent command merely
    # from endpoint discovery.  This probe itself has no publisher or client.
    platform_command_endpoints = {
        "/api/sport/request": publishers_for("/api/sport/request")
    }

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    del subscriptions

    for record in observations.values():
        first_received = record.pop("firstReceivedMonotonic")
        last_received = record.pop("lastReceivedMonotonic")
        span = (
            float(last_received) - float(first_received)
            if first_received is not None and last_received is not None
            else 0.0
        )
        record["observerReceiveRateHz"] = (
            (int(record["count"]) - 1) / span
            if int(record["count"]) >= 2 and span > 0.0
            else 0.0
        )
        stamp_age = record.get("sourceStampAgeMs")
        if stamp_age is not None:
            samples = int(stamp_age.pop("samples"))
            total = float(stamp_age.pop("sum"))
            stamp_age["average"] = total / samples if samples else None
            stamp_age["drift"] = stamp_age["last"] - stamp_age["first"]

    # This Python observer deserializes the large Livox CustomMsg in the same
    # executor as all other topics, so its callback throughput is diagnostic
    # only and must never be advertised as the producer frequency.  C++ rosbag
    # counts or the driver's own timing report are the acceptance evidence for
    # source rates.  Here we prove liveness and monotonic source timestamps.
    liveness = all(
        int(observations[topic]["count"]) >= 2
        and observations[topic]["first"] is not None
        and observations[topic]["last"] is not None
        for topic in observations
    )
    stamped_topics = [lidar_topic, imu_topic]
    if not source_only:
        stamped_topics.extend(["/Odometry", cloud_topic])
    for topic in stamped_topics:
        first_stamp = observations[topic]["first"].get("stamp")
        last_stamp = observations[topic]["last"].get("stamp")
        liveness = liveness and first_stamp is not None and last_stamp > first_stamp
    odometry_drift = None
    if not source_only:
        odometry_drift = _distance(
            observations["/Odometry"]["first"],
            observations["/Odometry"]["last"],
        )
    stationary = (
        observations["/lf/sportmodestate"]["count"] >= 2
        and sport_max_linear <= 0.08
        and sport_max_yaw <= 0.12
        and (
            source_only
            or (odometry_drift is not None and odometry_drift <= 0.05)
        )
    )
    no_motion_publishers = not any(command_publishers.values())
    if source_only:
        lidar_last = observations[lidar_topic]["last"] or {}
        imu_last = observations[imu_topic]["last"] or {}
        mapping_fields = set(lidar_last.get("fields", []))
        mapping_timestamp_contract = bool(
            observations[lidar_topic].get(
                "timestampContractAllFramesPassed",
                False,
            )
        )
        coordinate_contract = (
            lidar_last.get("frameId") == "lidar_link"
            and int(lidar_last.get("pointCount", 0)) > 0
            and imu_last.get("frameId") == "lidar_imu"
            and (
                not args.mapping_source_only
                or {
                    "x",
                    "y",
                    "z",
                    "intensity",
                    "tag",
                    "line",
                    "timestamp",
                }.issubset(mapping_fields)
                and mapping_timestamp_contract
            )
        )
        coordinate_scope = (
            "mapping_pointcloud2_sensor_frames_and_fields"
            if args.mapping_source_only
            else "raw_sensor_frames_only"
        )
    else:
        odometry_last = observations["/Odometry"]["last"] or {}
        cloud_last = observations[cloud_topic]["last"] or {}
        coordinate_contract = (
            cloud_topic == "/navigation/cloud_body"
            and cloud_last.get("frameId") == "base_link"
            and odometry_last.get("frameId") == "odom"
            and odometry_last.get("childFrameId") == "base_link"
        )
        coordinate_scope = "full_lio_body_contract"
    passed = liveness and stationary and no_motion_publishers
    if source_only:
        passed = passed and coordinate_contract
    payload = {
        "schema": "go2.sensor_stack_probe.v1",
        "scope": (
            "mapping_source_only"
            if args.mapping_source_only
            else "source_only" if args.source_only else "full_stack"
        ),
        "startedAt": started_at,
        "completedAt": time.time(),
        "host": os.uname().nodename,
        "readOnlyObservation": True,
        "messagesPublished": False,
        "serviceCallsIssued": False,
        "topicTypes": graph_types,
        "commandPublishers": command_publishers,
        "platformCommandEndpoints": platform_command_endpoints,
        "observations": observations,
        "metrics": {
            "sportMaxLinearMps": sport_max_linear,
            "sportMaxYawRateRps": sport_max_yaw,
            "odometryDisplacementM": odometry_drift,
        },
        "evaluation": {
            "messageLivenessPassed": liveness,
            "producerRateVerified": False,
            "stationaryPassed": stationary,
            "motionPublisherIsolationPassed": no_motion_publishers,
            "platformEndpointsAffectIsolation": False,
            "coordinateScope": coordinate_scope,
            "bodyCoordinateContractEvaluated": not source_only,
            "targetCoordinateContractPassed": coordinate_contract,
            "passed": passed,
        },
    }
    data = _canonical(payload)
    digest = hashlib.sha256(data).hexdigest()
    if args.output is not None:
        output = args.output.resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        if output.exists() or output.is_symlink():
            raise RuntimeError("refusing to overwrite probe output")
        output.write_bytes(data)
        sidecar = output.with_name(output.name + ".sha256")
        sidecar.write_text("%s  %s\n" % (digest, output.name), encoding="ascii")
        output.chmod(0o444)
        sidecar.chmod(0o444)
    print(json.dumps({"sha256": digest, "receipt": payload}, ensure_ascii=False, allow_nan=False))
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
