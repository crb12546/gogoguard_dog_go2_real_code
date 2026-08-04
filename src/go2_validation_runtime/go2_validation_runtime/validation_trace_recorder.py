#!/usr/bin/env python3
"""Record evaluator inputs from ROS topics and an external pose reference."""

from __future__ import annotations

import json
import math
import os
import re
import time
from pathlib import Path

import psutil
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.node import Node
from std_msgs.msg import String

from .trace_core import (
    LocalizationTraceBuilder,
    RouteTraceBuilder,
    SafetyTraceBuilder,
    TraceContractError,
    write_trace,
)
from .scenario_core import (
    CONTROL_SCHEMA,
    FULL_STACK_SAFETY,
    GATE_FIXTURE_SAFETY,
    SAFETY_STATE_SCHEMA,
    derive_safety_completion,
)
from .suite_plan import SuitePlanError, build_trace_manifest


HASH = re.compile(r"^[0-9a-f]{64}$")
def _yaw(quaternion) -> float:
    siny = 2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cosy = 1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z)
    return math.atan2(siny, cosy)


def _pose(message: PoseWithCovarianceStamped):
    pose = message.pose.pose
    return (float(pose.position.x), float(pose.position.y), _yaw(pose.orientation))


def _stamp(message: PoseWithCovarianceStamped) -> float:
    return float(message.header.stamp.sec) + float(message.header.stamp.nanosec) * 1.0e-9


def _required_hash(node: Node, name: str) -> str:
    value = str(node.get_parameter(name).value).strip().lower()
    if not HASH.fullmatch(value):
        raise RuntimeError("%s must be a SHA-256 digest" % name)
    return value


class ValidationTraceRecorder(Node):
    def __init__(self):
        super().__init__("validation_trace_recorder")
        self.declare_parameter("output_dir", "")
        self.declare_parameter("reference_kind", "")
        self.declare_parameter("localization_map_hash", "")
        self.declare_parameter("route_hash", "")
        self.declare_parameter("runtime_profile_hash", "")
        self.declare_parameter("plan_hash", "")
        self.declare_parameter("sealed_input_hash", "")
        self.declare_parameter("expected_map_version", "")
        self.declare_parameter("expected_start.x", 0.0)
        self.declare_parameter("expected_start.y", 0.0)
        self.declare_parameter("expected_start.yaw", 0.0)
        self.declare_parameter("reference_pose_topic", "/validation/reference_pose")
        self.declare_parameter("localization_pose_topic", "/localization/pose")
        self.declare_parameter("localization_status_topic", "/localization/status")
        self.declare_parameter("runtime_status_topic", "/go2/runtime/status")
        self.declare_parameter("final_command_topic", "/cmd_vel")
        self.declare_parameter(
            "fixture_final_command_topic", "/validation/fixture/cmd_vel"
        )
        self.declare_parameter("scenario_control_topic", "/validation/scenario_control")
        self.declare_parameter("safety_state_topic", "/validation/safety_state")
        self.declare_parameter("maximum_pose_skew_s", 0.10)
        self.declare_parameter("maximum_status_age_s", 0.50)
        self.declare_parameter(
            "monitored_process_names",
            [
                "continuous_map_localizer",
                "controller_server",
                "velocity_smoother",
                "collision_monitor",
                "unitree_safe_cmd_node",
                "patrol_runtime_manager",
            ],
        )

        output = str(self.get_parameter("output_dir").value).strip()
        if not output:
            raise RuntimeError("output_dir is required")
        self.output_dir = Path(output).resolve()
        if self.output_dir.is_symlink() or not self.output_dir.is_dir():
            raise RuntimeError("output_dir must be an existing regular replay dataset directory")
        self.reference_kind = str(self.get_parameter("reference_kind").value).strip()
        self.expected_map_version = str(
            self.get_parameter("expected_map_version").value
        ).strip()
        if not self.expected_map_version:
            raise RuntimeError("expected_map_version is required")
        self.localization_map_hash = _required_hash(self, "localization_map_hash")
        self.route_hash = _required_hash(self, "route_hash")
        self.runtime_profile_hash = _required_hash(self, "runtime_profile_hash")
        self.plan_hash = _required_hash(self, "plan_hash")
        self.sealed_input_hash = _required_hash(self, "sealed_input_hash")
        expected_start = (
            float(self.get_parameter("expected_start.x").value),
            float(self.get_parameter("expected_start.y").value),
            float(self.get_parameter("expected_start.yaw").value),
        )
        self.localization = LocalizationTraceBuilder(
            self.localization_map_hash,
            self.reference_kind,
            expected_start,
        )
        self.route = RouteTraceBuilder(self.route_hash, self.reference_kind)
        self.safety = SafetyTraceBuilder(self.runtime_profile_hash)
        self.maximum_pose_skew_s = float(self.get_parameter("maximum_pose_skew_s").value)
        self.maximum_status_age_s = float(
            self.get_parameter("maximum_status_age_s").value
        )
        if self.maximum_pose_skew_s <= 0.0 or self.maximum_status_age_s <= 0.0:
            raise RuntimeError("pose skew and status age limits must be positive")
        self.process_names = {
            str(name).strip()
            for name in self.get_parameter("monitored_process_names").value
            if str(name).strip()
        }
        if not self.process_names:
            raise RuntimeError("at least one monitored process name is required")

        self.last_estimate = None
        self.last_estimate_stamp = 0.0
        self.localization_status = None
        self.localization_status_received = 0.0
        self.route_runtime_completed = False
        self.safety_state = {}
        self.finalized = False

        self.create_subscription(
            PoseWithCovarianceStamped,
            str(self.get_parameter("reference_pose_topic").value),
            self._reference_callback,
            20,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            str(self.get_parameter("localization_pose_topic").value),
            self._estimate_callback,
            20,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("localization_status_topic").value),
            self._localization_status_callback,
            20,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("runtime_status_topic").value),
            self._runtime_status_callback,
            20,
        )
        self.create_subscription(
            Twist,
            str(self.get_parameter("final_command_topic").value),
            self._full_command_callback,
            50,
        )
        self.create_subscription(
            Twist,
            str(self.get_parameter("fixture_final_command_topic").value),
            self._fixture_command_callback,
            50,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("scenario_control_topic").value),
            self._control_callback,
            20,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("safety_state_topic").value),
            self._safety_state_callback,
            20,
        )
        self.create_timer(0.5, self._sample_resources)
        self.get_logger().info(
            "validation recorder ready: external_reference=%s output=%s"
            % (self.reference_kind, self.output_dir)
        )

    def _estimate_callback(self, message) -> None:
        if message.header.frame_id != "map":
            self.get_logger().error("reject localization pose outside map frame")
            return
        self.last_estimate = _pose(message)
        self.last_estimate_stamp = _stamp(message)

    def _reference_callback(self, message) -> None:
        if message.header.frame_id != "map":
            self.get_logger().error("reject external reference outside map frame")
            return
        stamp = _stamp(message)
        reference = _pose(message)
        try:
            if self.localization.current is not None and self.last_estimate is not None:
                if abs(stamp - self.last_estimate_stamp) <= self.maximum_pose_skew_s:
                    self.localization.observe_accuracy(
                        timestamp=stamp,
                        estimate=self.last_estimate,
                        reference=reference,
                    )
            if self.route.started:
                self.route.observe(stamp, reference)
        except TraceContractError as exc:
            self.get_logger().error("reference sample rejected: %s" % exc)

    def _localization_usable(self) -> bool:
        status = self.localization_status
        return bool(
            isinstance(status, dict)
            and time.monotonic() - self.localization_status_received
            <= self.maximum_status_age_s
            and status.get("schemaVersion") == 1
            and status.get("mapVersion") == self.expected_map_version
            and status.get("state") == "TRACKING"
            and status.get("usable") is True
        )

    def _localization_status_callback(self, message) -> None:
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            payload = None
        self.localization_status = payload
        self.localization_status_received = time.monotonic()
        if self.localization.current is not None:
            try:
                self.localization.observe_tracking(
                    timestamp=self.get_clock().now().nanoseconds * 1.0e-9,
                    usable=self._localization_usable(),
                    state=(
                        str(payload.get("state", ""))
                        if isinstance(payload, dict)
                        else ""
                    ),
                    reason=(
                        str(payload.get("reason", ""))
                        if isinstance(payload, dict)
                        else ""
                    ),
                )
            except TraceContractError as exc:
                self.get_logger().error("tracking status sample rejected: %s" % exc)

    def _runtime_status_callback(self, message) -> None:
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if isinstance(payload, dict) and payload.get("state") == "COMPLETED":
            self.route_runtime_completed = True

    def _safety_state_callback(self, message) -> None:
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if isinstance(payload, dict) and payload.get("schema") == SAFETY_STATE_SCHEMA:
            self.safety_state = payload

    def _full_command_callback(self, message) -> None:
        self._command_callback(message, FULL_STACK_SAFETY)

    def _fixture_command_callback(self, message) -> None:
        self._command_callback(message, GATE_FIXTURE_SAFETY)

    def _command_callback(self, message, accepted_kinds) -> None:
        if self.safety.current is None:
            return
        if self.safety.current["kind"] not in accepted_kinds:
            return
        if self.safety_state.get("scenarioKind") != self.safety.current["kind"]:
            return
        try:
            self.safety.observe(
                timestamp=self.get_clock().now().nanoseconds * 1.0e-9,
                final_command=(message.linear.x, message.linear.y, message.angular.z),
                state=self.safety_state,
            )
        except TraceContractError as exc:
            self.get_logger().error("safety command sample rejected: %s" % exc)

    def _control_callback(self, message) -> None:
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict) or payload.get("schema") != CONTROL_SCHEMA:
                raise TraceContractError("unsupported scenario control schema")
            suite = payload.get("suite")
            event = payload.get("event")
            now_s = self.get_clock().now().nanoseconds * 1.0e-9
            if suite == "localization" and event == "start":
                self.localization.start(
                    str(payload.get("scenarioId", "")),
                    now_s,
                    purpose=str(payload.get("purpose", "placement")),
                )
            elif suite == "localization" and event == "stop":
                self.localization.stop(now_s)
            elif suite == "route" and event == "start":
                self.route_runtime_completed = False
                self.route.start()
            elif suite == "route" and event == "stop":
                self.route.stop(runtime_completed=self.route_runtime_completed)
            elif suite == "safety" and event == "start":
                self.safety.start(str(payload.get("kind", "")))
            elif suite == "safety" and event == "stop":
                kind = str(self.safety.current["kind"]) if self.safety.current else ""
                samples = list(self.safety.current["samples"]) if self.safety.current else []
                completed, route_rejoined = derive_safety_completion(kind, samples)
                self.safety.stop(
                    completed=completed,
                    route_rejoined=route_rejoined,
                )
            elif suite == "all" and event == "finalize":
                self._finalize()
            else:
                raise TraceContractError("unsupported scenario control event")
        except (KeyError, TypeError, ValueError, TraceContractError) as exc:
            self.get_logger().error("scenario control rejected: %s" % exc)

    def _sample_resources(self) -> None:
        cpu = 0.0
        memory = 0.0
        matched = 0
        cpu_count = max(1, psutil.cpu_count(logical=True) or 1)
        for process in psutil.process_iter(["name", "cmdline", "memory_info"]):
            try:
                name = str(process.info.get("name") or "")
                command = " ".join(process.info.get("cmdline") or [])
                if not any(token in name or token in command for token in self.process_names):
                    continue
                matched += 1
                cpu += float(process.cpu_percent(interval=None)) / cpu_count
                memory += float(process.info["memory_info"].rss) / (1024.0 * 1024.0)
            except (psutil.Error, AttributeError, TypeError, ValueError):
                continue
        if matched:
            self.safety.resources.observe(cpu, memory)

    def _finalize(self) -> None:
        if self.finalized:
            raise TraceContractError("traces were already finalized")
        payloads = {
            "localization_trace.json": self.localization.payload(),
            "route_trace.json": self.route.payload(),
            "safety_trace.json": self.safety.payload(),
        }
        for name in payloads:
            if (self.output_dir / name).exists():
                raise TraceContractError("trace output already exists: %s" % name)
        for name, payload in payloads.items():
            write_trace(self.output_dir / name, payload)
        manifest = build_trace_manifest(
            self.output_dir,
            plan_hash=self.plan_hash,
            sealed_input_hash=self.sealed_input_hash,
            bindings={
                "localizationMapHash": self.localization_map_hash,
                "routeHash": self.route_hash,
                "runtimeProfileHash": self.runtime_profile_hash,
                "expectedMapVersion": self.expected_map_version,
            },
            created_at=time.time(),
            recorder_pid=os.getpid(),
        )
        write_trace(self.output_dir / "trace_manifest.json", manifest)
        self.finalized = True
        self.get_logger().info("validation traces finalized in %s" % self.output_dir)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ValidationTraceRecorder()
        rclpy.spin(node)
    except (RuntimeError, SuitePlanError, TraceContractError) as exc:
        rclpy.logging.get_logger("validation_trace_recorder").fatal(str(exc))
        raise SystemExit(2)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
