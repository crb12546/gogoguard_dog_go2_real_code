#!/usr/bin/env python3
"""Combine external obstacle-course truth with the real final safety gate."""

from __future__ import annotations

import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .scenario_core import (
    CONTROL_SCHEMA,
    FULL_STACK_SAFETY,
    GATE_FIXTURE_SAFETY,
    SAFETY_STATE_SCHEMA,
    SAFETY_STATUS_SCHEMA,
    SAFETY_TRUTH_SCHEMA,
    ScenarioContractError,
    merge_safety_evidence,
)


class ValidationSafetyAdapter(Node):
    def __init__(self):
        super().__init__("validation_safety_adapter")
        self.declare_parameter("expected_map_version", "")
        self.declare_parameter("scenario_control_topic", "/validation/scenario_control")
        self.declare_parameter("safety_status_topic", "/go2/safety/status")
        self.declare_parameter(
            "fixture_safety_status_topic", "/validation/fixture/safety/status"
        )
        self.declare_parameter("external_truth_topic", "/validation/safety_truth")
        self.declare_parameter("output_topic", "/validation/safety_state")
        self.declare_parameter("maximum_status_age_s", 0.25)
        self.declare_parameter("maximum_truth_age_s", 0.25)
        self.expected_map_version = str(
            self.get_parameter("expected_map_version").value
        ).strip()
        if not self.expected_map_version:
            raise RuntimeError("expected_map_version is required")
        self.maximum_status_age_s = float(
            self.get_parameter("maximum_status_age_s").value
        )
        self.maximum_truth_age_s = float(
            self.get_parameter("maximum_truth_age_s").value
        )
        if self.maximum_status_age_s <= 0.0 or self.maximum_truth_age_s <= 0.0:
            raise RuntimeError("adapter freshness limits must be positive")
        self.active_scenario = None
        self.safety_status = {"full_stack": None, "gate_fixture": None}
        self.safety_status_at = {"full_stack": 0.0, "gate_fixture": 0.0}
        self.external_truth = None
        self.external_truth_at = 0.0
        self.publisher = self.create_publisher(
            String, str(self.get_parameter("output_topic").value), 20
        )
        self.create_subscription(
            String,
            str(self.get_parameter("scenario_control_topic").value),
            self._control_callback,
            20,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("safety_status_topic").value),
            self._full_status_callback,
            50,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("fixture_safety_status_topic").value),
            self._fixture_status_callback,
            50,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("external_truth_topic").value),
            self._truth_callback,
            50,
        )

    @staticmethod
    def _json(message, schema):
        try:
            value = json.loads(message.data)
        except (TypeError, ValueError):
            return None
        return value if isinstance(value, dict) and value.get("schema") == schema else None

    def _control_callback(self, message) -> None:
        payload = self._json(message, CONTROL_SCHEMA)
        if payload is None or payload.get("suite") != "safety":
            return
        if payload.get("event") == "start":
            self.active_scenario = str(payload.get("kind", "")).strip()
            self.external_truth = None
            self.external_truth_at = 0.0
        elif payload.get("event") == "stop":
            self.active_scenario = None
            self.external_truth = None
            self.external_truth_at = 0.0

    def _full_status_callback(self, message) -> None:
        self._status_callback(message, "full_stack")

    def _fixture_status_callback(self, message) -> None:
        self._status_callback(message, "gate_fixture")

    def _status_callback(self, message, profile) -> None:
        payload = self._json(message, SAFETY_STATUS_SCHEMA)
        if payload is None:
            return
        self.safety_status[profile] = payload
        self.safety_status_at[profile] = time.monotonic()
        self._publish_if_ready()

    def _truth_callback(self, message) -> None:
        payload = self._json(message, SAFETY_TRUTH_SCHEMA)
        if payload is None:
            return
        self.external_truth = payload
        self.external_truth_at = time.monotonic()
        self._publish_if_ready()

    def _publish_if_ready(self) -> None:
        now = time.monotonic()
        if self.active_scenario in FULL_STACK_SAFETY:
            profile = "full_stack"
        elif self.active_scenario in GATE_FIXTURE_SAFETY:
            profile = "gate_fixture"
        else:
            return
        safety_status = self.safety_status[profile]
        safety_status_at = self.safety_status_at[profile]
        if (
            not self.active_scenario
            or safety_status is None
            or self.external_truth is None
            or now - safety_status_at > self.maximum_status_age_s
            or now - self.external_truth_at > self.maximum_truth_age_s
        ):
            return
        try:
            payload = merge_safety_evidence(
                scenario_kind=self.active_scenario,
                expected_map_version=self.expected_map_version,
                safety_status=safety_status,
                external_truth=self.external_truth,
            )
        except ScenarioContractError as exc:
            self.get_logger().error("safety evidence rejected: %s" % exc)
            return
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ValidationSafetyAdapter()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
