#!/usr/bin/env python3
"""No-command graph probe for static and operator-moved calibration capture."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import statistics
import tempfile
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from unitree_go.msg import SportModeState


TRIAL_NODES = {
    "/livox_mount_calibration_source",
    "/mount_calibration_lidar_odometry",
    "/mount_calibration_recorder",
}
FORBIDDEN_TOPICS = {
    "/Odometry",
    "/path",
    "/navigation/cloud_lidar",
    "/navigation/cloud_body",
    "/cmd_vel",
    "/patrol_cmd",
    "/api/sport/request",
    "/nav2/raw_cmd_vel",
    "/nav2/smoothed_cmd_vel",
}
STABILITY_WARMUP_S = 2.0
END_STATIONARY_REQUIRED_S = 2.0
CAPTURE_SETTLE_TIMEOUT_S = 15.0
STATIONARY_LINEAR_SPEED_M_S = 0.08
STATIONARY_YAW_SPEED_RAD_S = 0.10
ALLOWED_BY_NODE = {
    "/livox_mount_calibration_source": {
        "/calibration/livox/lidar",
        "/calibration/livox/imu",
        "/parameter_events",
        "/rosout",
    },
    "/mount_calibration_lidar_odometry": {
        "/calibration/lidar_odometry",
        "/parameter_events",
        "/rosout",
    },
    "/mount_calibration_recorder": {
        "/parameter_events",
        "/rosout",
    },
}


def _canonical(payload: dict) -> bytes:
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


def _full_name(name: str, namespace: str) -> str:
    namespace = namespace.rstrip("/")
    return (namespace + "/" + name).replace("//", "/")


class Probe(Node):
    def __init__(self) -> None:
        super().__init__("mount_calibration_static_probe")
        self.lidar = []
        self.body = []
        self.create_subscription(
            Odometry,
            "/calibration/lidar_odometry",
            self._lidar,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            SportModeState,
            "/lf/sportmodestate",
            self._body,
            qos_profile_sensor_data,
        )

    def _lidar(self, message: Odometry) -> None:
        pose = message.pose.pose
        self.lidar.append(
            {
                "stampNs": int(message.header.stamp.sec) * 1_000_000_000
                + int(message.header.stamp.nanosec),
                "frameId": str(message.header.frame_id),
                "childFrameId": str(message.child_frame_id),
                "position": [
                    float(pose.position.x),
                    float(pose.position.y),
                    float(pose.position.z),
                ],
                "quaternion": [
                    float(pose.orientation.x),
                    float(pose.orientation.y),
                    float(pose.orientation.z),
                    float(pose.orientation.w),
                ],
            }
        )

    def _body(self, message: SportModeState) -> None:
        self.body.append(
            {
                "position": [float(value) for value in list(message.position)[:3]],
                "rpy": [float(value) for value in list(message.imu_state.rpy)[:3]],
                "velocity": [float(value) for value in list(message.velocity)[:3]],
                "yawSpeed": float(message.yaw_speed),
                "bodyHeight": float(message.body_height),
                "gaitType": int(message.gait_type),
                "progress": float(message.progress),
                "errorCode": int(message.error_code),
                "mode": int(message.mode),
                "receiveMonotonicS": time.monotonic(),
            }
        )


def _distance(first, last) -> float:
    return math.sqrt(
        sum((last[index] - first[index]) ** 2 for index in range(3))
    )


def _quaternion_distance_deg(first, last) -> float:
    dot = abs(sum(left * right for left, right in zip(first, last)))
    dot = max(-1.0, min(1.0, dot))
    return math.degrees(2.0 * math.acos(dot))


def _body_sample_stationary(item: dict) -> bool:
    return (
        len(item["velocity"]) == 3
        and max(abs(value) for value in item["velocity"])
        <= STATIONARY_LINEAR_SPEED_M_S
        and abs(item["yawSpeed"]) <= STATIONARY_YAW_SPEED_RAD_S
    )


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration-s", type=float, default=15.0)
    parser.add_argument("--mode", choices=("static", "capture"), default="static")
    parser.add_argument(
        "--require-standing",
        action="store_true",
        help="require a stationary, upright Go2 throughout a static readiness probe",
    )
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.require_standing and args.mode != "static":
        parser.error("--require-standing is only valid with --mode static")
    minimum_duration = (
        3.0 if args.require_standing else (10.0 if args.mode == "static" else 20.0)
    )
    maximum_duration = 30.0 if args.mode == "static" else 120.0
    if not minimum_duration <= args.duration_s <= maximum_duration:
        parser.error(
            "duration for %s mode must be between %.0f and %.0f seconds"
            % (args.mode, minimum_duration, maximum_duration)
        )
    output = args.output.resolve()
    if output.exists() or output.with_suffix(output.suffix + ".sha256").exists():
        parser.error("output and checksum must not already exist")

    rclpy.init(args=None)
    node = Probe()
    started = time.monotonic()
    settle_duration = 0.0
    end_stationary_duration = 0.0
    body_stopped_at_end = args.mode != "capture"
    try:
        deadline = started + args.duration_s
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if args.mode == "capture":
            # Network/chat latency must never decide whether the sealed file
            # ends while the robot is moving.  Keep the passive recorder armed
            # after the nominal movement window until fresh body state proves
            # two continuous seconds of rest, or reject after a bounded wait.
            settle_started = time.monotonic()
            settle_deadline = settle_started + CAPTURE_SETTLE_TIMEOUT_S
            stationary_since = None
            while time.monotonic() < settle_deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                now = time.monotonic()
                latest = node.body[-1] if node.body else None
                fresh = bool(
                    latest
                    and now - float(latest["receiveMonotonicS"]) <= 0.25
                )
                if fresh and _body_sample_stationary(latest):
                    if stationary_since is None:
                        stationary_since = now
                    end_stationary_duration = now - stationary_since
                    if end_stationary_duration >= END_STATIONARY_REQUIRED_S:
                        body_stopped_at_end = True
                        break
                else:
                    stationary_since = None
                    end_stationary_duration = 0.0
            settle_duration = time.monotonic() - settle_started
        graph_nodes = {
            _full_name(name, namespace): (name, namespace)
            for name, namespace in node.get_node_names_and_namespaces()
        }
        missing_nodes = sorted(TRIAL_NODES - set(graph_nodes))
        publications = {}
        unexpected = {}
        forbidden = {}
        for full_name in sorted(TRIAL_NODES & set(graph_nodes)):
            name, namespace = graph_nodes[full_name]
            published = {
                topic: sorted(types)
                for topic, types in node.get_publisher_names_and_types_by_node(
                    name, namespace
                )
            }
            publications[full_name] = published
            extra = sorted(set(published) - ALLOWED_BY_NODE[full_name])
            if extra:
                unexpected[full_name] = extra
            bad = sorted(set(published) & FORBIDDEN_TOPICS)
            if bad:
                forbidden[full_name] = bad

        lidar_frames_valid = bool(node.lidar) and all(
            item["frameId"] == "calibration_odom"
            and item["childFrameId"] == "lidar_link"
            and item["stampNs"] > 0
            and all(math.isfinite(value) for value in item["position"])
            and all(math.isfinite(value) for value in item["quaternion"])
            and abs(
                math.sqrt(sum(value * value for value in item["quaternion"])) - 1.0
            )
            <= 1.0e-3
            for item in node.lidar
        )
        body_stationary = bool(node.body) and all(
            _body_sample_stationary(item)
            for item in node.body
        )
        body_motion_observed = bool(node.body) and any(
            max(abs(value) for value in item["velocity"]) > 0.05
            or abs(item["yawSpeed"]) > 0.05
            for item in node.body
        )
        standing_samples = [
            item
            for item in node.body
            if 0.22 <= item["bodyHeight"] <= 0.42
            and 0.20 <= item["position"][2] <= 0.45
            and abs(item["rpy"][0]) <= math.radians(20.0)
            and abs(item["rpy"][1]) <= math.radians(20.0)
        ]
        standing_fraction = (
            len(standing_samples) / len(node.body) if node.body else 0.0
        )
        body_height_values = [item["bodyHeight"] for item in node.body]
        body_position_z_values = [item["position"][2] for item in node.body]
        body_height_span = (
            max(body_height_values) - min(body_height_values)
            if body_height_values
            else None
        )
        body_position_z_span = (
            max(body_position_z_values) - min(body_position_z_values)
            if body_position_z_values
            else None
        )
        body_standing_stable = bool(node.body) and (
            standing_fraction >= 0.95
            and body_height_span is not None
            and body_height_span <= 0.05
            and body_position_z_span is not None
            and body_position_z_span <= 0.05
            and body_stationary
        )
        lidar_displacement = (
            _distance(node.lidar[0]["position"], node.lidar[-1]["position"])
            if len(node.lidar) >= 2
            else None
        )
        lidar_rotation_drift = (
            _quaternion_distance_deg(
                node.lidar[0]["quaternion"],
                node.lidar[-1]["quaternion"],
            )
            if len(node.lidar) >= 2
            else None
        )
        stability_start = None
        if node.lidar:
            stability_start_ns = (
                node.lidar[0]["stampNs"] + int(STABILITY_WARMUP_S * 1e9)
            )
            stability_start = next(
                (
                    item
                    for item in node.lidar
                    if item["stampNs"] >= stability_start_ns
                ),
                None,
            )
        stable_lidar_count = (
            sum(
                item["stampNs"] >= stability_start["stampNs"]
                for item in node.lidar
            )
            if stability_start is not None
            else 0
        )
        # A final arm check intentionally lasts only three seconds because the
        # ten-second startup preflight has already proved long-term stability.
        # After the common two-second warmup, require at least 80% of the
        # expected 10 Hz frames, while retaining the historical 20-frame gate
        # for ordinary static trials.
        stable_lidar_required = max(
            8,
            min(
                20,
                int(max(0.0, args.duration_s - STABILITY_WARMUP_S) * 8.0),
            ),
        )
        stable_lidar_displacement = (
            _distance(stability_start["position"], node.lidar[-1]["position"])
            if stability_start is not None
            else None
        )
        stable_lidar_rotation_drift = (
            _quaternion_distance_deg(
                stability_start["quaternion"],
                node.lidar[-1]["quaternion"],
            )
            if stability_start is not None
            else None
        )
        checks = {
            "allTrialNodesPresent": not missing_nodes,
            "onlyAllowedPublications": not unexpected,
            "noMotionOrProductionPublications": not forbidden,
            "lidarOdometrySamples": len(node.lidar) >= 20,
            "lidarFramesAndValuesValid": lidar_frames_valid,
            "bodyStateSamples": len(node.body) >= 50,
        }
        if args.mode == "static":
            checks.update(
                {
                    "lidarStableWindowSamples": (
                        stable_lidar_count >= stable_lidar_required
                    ),
                    "lidarStaticTranslationStable": (
                        stable_lidar_displacement is not None
                        and stable_lidar_displacement <= 0.05
                    ),
                    "lidarStaticRotationStable": (
                        stable_lidar_rotation_drift is not None
                        and stable_lidar_rotation_drift <= 1.0
                    ),
                    "bodyStationary": body_stationary,
                }
            )
            if args.require_standing:
                checks["bodyStandingStable"] = body_standing_stable
        else:
            # This proves that an operator-moved session actually contained
            # motion.  It does not decide observability; the locked offline
            # solver performs that stronger gate from the sealed trajectories.
            checks["bodyMotionObserved"] = body_motion_observed
            checks["bodyStoppedAtEnd"] = body_stopped_at_end
        receipt = {
            "schema": (
                "go2.mount_calibration_static_trial.v2"
                if args.mode == "static"
                else "go2.mount_calibration_capture_trial.v1"
            ),
            "mode": args.mode,
            "standingRequired": bool(args.require_standing),
            "createdEpochNs": time.time_ns(),
            "durationS": time.monotonic() - started,
            "nominalDurationS": args.duration_s,
            "settleTimeoutS": (
                CAPTURE_SETTLE_TIMEOUT_S if args.mode == "capture" else 0.0
            ),
            "settleDurationS": settle_duration,
            "endStationaryRequiredS": (
                END_STATIONARY_REQUIRED_S if args.mode == "capture" else 0.0
            ),
            "endStationaryObservedS": end_stationary_duration,
            "passed": all(checks.values()),
            "checks": checks,
            "missingTrialNodes": missing_nodes,
            "unexpectedPublications": unexpected,
            "forbiddenPublications": forbidden,
            "trialNodePublications": publications,
            "samples": {
                "lidarOdometryCount": len(node.lidar),
                "bodyStateCount": len(node.body),
                "bodyStandingSampleFraction": standing_fraction,
                "bodyHeightMedianM": (
                    statistics.median(body_height_values)
                    if body_height_values
                    else None
                ),
                "bodyHeightSpanM": body_height_span,
                "bodyPositionZMedianM": (
                    statistics.median(body_position_z_values)
                    if body_position_z_values
                    else None
                ),
                "bodyPositionZSpanM": body_position_z_span,
                "lidarStabilityWarmupS": STABILITY_WARMUP_S,
                "lidarStableWindowCount": stable_lidar_count,
                "lidarStableWindowRequiredCount": stable_lidar_required,
                "lidarDisplacementM": lidar_displacement,
                "lidarRotationDriftDeg": lidar_rotation_drift,
                "lidarStableDisplacementM": stable_lidar_displacement,
                "lidarStableRotationDriftDeg": stable_lidar_rotation_drift,
                "firstLidar": node.lidar[0] if node.lidar else None,
                "lastLidar": node.lidar[-1] if node.lidar else None,
                "lastBody": node.body[-1] if node.body else None,
            },
        }
    finally:
        node.destroy_node()
        rclpy.shutdown()

    payload = _canonical(receipt)
    output.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=".%s." % output.name,
        dir=str(output.parent),
    )
    try:
        with os.fdopen(descriptor, "wb") as handle:
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary_name, output)
    finally:
        if os.path.exists(temporary_name):
            os.unlink(temporary_name)
    digest = hashlib.sha256(payload).hexdigest()
    checksum = output.with_suffix(output.suffix + ".sha256")
    checksum.write_text("%s  %s\n" % (digest, output.name), encoding="ascii")
    output.chmod(0o444)
    checksum.chmod(0o444)
    print(json.dumps(receipt, ensure_ascii=False, sort_keys=True, indent=2))
    return 0 if receipt["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
