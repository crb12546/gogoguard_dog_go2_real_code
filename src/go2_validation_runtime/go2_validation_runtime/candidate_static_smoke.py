#!/usr/bin/env python3
"""Publish an isolated synthetic sensor fixture and attest the candidate ROS graph."""

from __future__ import annotations

import hashlib
import json
import os
import time
import uuid
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String

from .candidate_static_smoke_core import (
    RECEIPT_SCHEMA,
    evaluate_observation,
    verify_manifest,
)


def _read_ascii_pcd(path: Path):
    lines = Path(path).read_text(encoding="ascii").splitlines()
    try:
        data_index = lines.index("DATA ascii")
    except ValueError as exc:
        raise RuntimeError("static smoke fixture requires an ASCII PCD") from exc
    points = []
    for line in lines[data_index + 1 :]:
        if not line.strip():
            continue
        values = line.split()
        if len(values) != 3:
            raise RuntimeError("static smoke PCD has a malformed point")
        points.append(tuple(float(value) for value in values))
    if len(points) < 500:
        raise RuntimeError("static smoke PCD needs at least 500 points")
    return tuple(points)


def _write_receipt(output_dir: Path, receipt):
    directory = Path(output_dir).absolute()
    if directory.is_symlink():
        raise RuntimeError("receipt output cannot be a symlink")
    directory.mkdir(parents=True, exist_ok=True)
    name = receipt["receiptId"] + ".json"
    payload = (
        json.dumps(receipt, ensure_ascii=False, sort_keys=True, indent=2) + "\n"
    ).encode("utf-8")
    digest = hashlib.sha256(payload).hexdigest()
    for path, content in (
        (directory / name, payload),
        (directory / (name + ".sha256"), (digest + "  " + name + "\n").encode("ascii")),
    ):
        descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        try:
            with os.fdopen(descriptor, "wb", closefd=False) as stream:
                stream.write(content)
                stream.flush()
                os.fsync(stream.fileno())
        finally:
            os.close(descriptor)
        path.chmod(0o444)
    return {"path": str(directory / name), "sha256": digest}


class CandidateStaticSmoke(Node):
    def __init__(self):
        super().__init__("candidate_static_smoke")
        if os.environ.get("GO2_STATIC_SMOKE_ISOLATED") != "1":
            raise RuntimeError("GO2_STATIC_SMOKE_ISOLATED=1 is required")
        if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
            raise RuntimeError("static smoke requires ROS_LOCALHOST_ONLY=1")
        try:
            domain_id = int(os.environ.get("ROS_DOMAIN_ID", ""))
        except ValueError as exc:
            raise RuntimeError("static smoke requires an isolated ROS domain") from exc
        if not 100 <= domain_id <= 232:
            raise RuntimeError("static smoke ROS_DOMAIN_ID must be within [100, 232]")

        self.declare_parameter("manifest_path", "")
        self.declare_parameter("output_dir", "")
        self.declare_parameter("timeout_s", 30.0)
        manifest_path = Path(str(self.get_parameter("manifest_path").value).strip())
        self.output_dir = Path(str(self.get_parameter("output_dir").value).strip())
        self.timeout_s = float(self.get_parameter("timeout_s").value)
        if not 10.0 <= self.timeout_s <= 60.0:
            raise RuntimeError("static smoke timeout must be within [10, 60] seconds")
        self.manifest = verify_manifest(manifest_path)
        self.points = _read_ascii_pcd(
            Path(self.manifest["resolved"]["localizationMap"])
        )
        self.started_at = time.time()
        self.started_mono = time.monotonic()
        self.exit_code = 2
        self.finished = False
        self.observation = {
            "runtimeStatus": [],
            "localizationStatus": [],
            "safetyStatus": [],
            "traceStatus": [],
            "motionAuthorization": [],
            "finalCommands": [],
        }

        reliable = QoSProfile(depth=10)
        reliable.reliability = ReliabilityPolicy.RELIABLE
        self.cloud_publisher = self.create_publisher(
            PointCloud2, "/navigation/cloud_body", reliable
        )
        self.odom_publisher = self.create_publisher(Odometry, "/Odometry", reliable)
        latched = QoSProfile(depth=10)
        latched.reliability = ReliabilityPolicy.RELIABLE
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            String, "/go2/runtime/status", self._json_callback("runtimeStatus"), latched
        )
        self.create_subscription(
            String, "/localization/status", self._json_callback("localizationStatus"), 10
        )
        self.create_subscription(
            String, "/go2/safety/status", self._json_callback("safetyStatus"), 10
        )
        self.create_subscription(
            String,
            "/go2/runtime/trace_status",
            self._json_callback("traceStatus"),
            10,
        )
        self.create_subscription(
            Bool, "/go2/runtime/motion_authorized", self._authorization, latched
        )
        self.create_subscription(Twist, "/cmd_vel", self._command, 10)
        self.publish_count = 0
        self.create_timer(0.05, self._publish_fixture)
        self.create_timer(0.20, self._evaluate)

    def _append(self, name, value):
        records = self.observation[name]
        if len(records) < 40:
            records.append(value)

    def _json_callback(self, name):
        def callback(message):
            try:
                value = json.loads(message.data)
            except (TypeError, ValueError):
                value = {"invalidJson": True}
            self._append(name, value)

        return callback

    def _authorization(self, message):
        self._append("motionAuthorization", message.data is True)

    def _command(self, message):
        self._append(
            "finalCommands",
            [float(message.linear.x), float(message.linear.y), float(message.angular.z)],
        )

    def _publish_fixture(self):
        stamp = self.get_clock().now().to_msg()
        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = "odom"
        odometry.child_frame_id = "base_link"
        odometry.pose.pose.orientation.w = 1.0
        self.odom_publisher.publish(odometry)
        if self.publish_count % 2 == 0:
            header = Header()
            header.stamp = stamp
            header.frame_id = "base_link"
            self.cloud_publisher.publish(
                point_cloud2.create_cloud_xyz32(header, self.points)
            )
        self.publish_count += 1

    def _graph_observation(self):
        topic_types = {
            name: types for name, types in self.get_topic_names_and_types()
        }
        service_types = {
            name: types for name, types in self.get_service_names_and_types()
        }
        sport_publishers = [
            {"node": info.node_name, "namespace": info.node_namespace}
            for info in self.get_publishers_info_by_topic("/api/sport/request")
        ]
        return {
            **self.observation,
            "nodeNames": sorted(set(self.get_node_names())),
            "topicTypes": topic_types,
            "serviceTypes": service_types,
            "sportRequestPublishers": sport_publishers,
        }

    def _finish(self, evaluation, observation):
        if self.finished:
            return
        self.finished = True
        receipt = {
            "schema": RECEIPT_SCHEMA,
            "receiptId": "candidate-static-smoke-" + uuid.uuid4().hex,
            "startedAt": self.started_at,
            "completedAt": time.time(),
            "isolatedRosDomain": int(os.environ["ROS_DOMAIN_ID"]),
            "localhostOnly": True,
            "networkMode": "none",
            "syntheticInputs": True,
            "hardwareOutputAllowed": False,
            "manifest": {
                "path": self.manifest["manifestPath"],
                "siteId": self.manifest["siteId"],
                "versionId": self.manifest["versionId"],
                "bindings": self.manifest["bindings"],
            },
            "observation": observation,
            "evaluation": evaluation,
            "outcome": "passed" if evaluation["passed"] else "failed",
        }
        artifact = _write_receipt(self.output_dir, receipt)
        print(
            json.dumps(
                {"receipt": receipt, "artifact": artifact},
                ensure_ascii=False,
                sort_keys=True,
            ),
            flush=True,
        )
        self.exit_code = 0 if evaluation["passed"] else 2

    def _evaluate(self):
        observation = self._graph_observation()
        evaluation = evaluate_observation(observation, self.manifest)
        if evaluation["passed"]:
            self._finish(evaluation, observation)
            return
        if time.monotonic() - self.started_mono >= self.timeout_s:
            self._finish(evaluation, observation)


def main(args=None):
    rclpy.init(args=args)
    node = CandidateStaticSmoke()
    try:
        # Calling rclpy.shutdown() from this Humble timer callback can wait on
        # the callback itself.  Let the callback set ``finished`` and unwind so
        # the observer process exits and the launch shutdown handler can fire.
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.20)
        return node.exit_code
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
