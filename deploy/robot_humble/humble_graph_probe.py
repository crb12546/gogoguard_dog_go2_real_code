#!/usr/bin/env python3
"""Read-only ROS graph probe for the isolated Humble-on-Focal feasibility test."""

from __future__ import annotations

import json
import os
import platform
import sys
import time

import rclpy


EXPECTED_TOPICS = {
    "/lf/sportmodestate": "unitree_go/msg/SportModeState",
}
OBSERVED_COMMAND_TOPICS = (
    "/api/sport/request",
    "/cmd_vel",
    "/navigation/cmd_vel",
    "/navigation/cmd_vel_safe",
    "/patrol_cmd",
)


def _publisher_identity(info: object) -> dict[str, str]:
    return {
        "name": str(getattr(info, "node_name", "")),
        "namespace": str(getattr(info, "node_namespace", "")),
    }


def main() -> int:
    rclpy.init(args=None)
    node = rclpy.create_node(
        "go2_humble_graph_probe",
        enable_rosout=False,
        start_parameter_services=False,
    )
    try:
        deadline = time.monotonic() + float(os.environ.get("GO2_GRAPH_WAIT_SECONDS", "12"))
        topic_map: dict[str, list[str]] = {}
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            topic_map = {
                str(name): sorted(str(value) for value in types)
                for name, types in node.get_topic_names_and_types(no_demangle=False)
            }
            if all(expected in topic_map.get(topic, []) for topic, expected in EXPECTED_TOPICS.items()):
                break

        expected = {
            topic: {
                "expectedType": expected_type,
                "observedTypes": topic_map.get(topic, []),
                "passed": expected_type in topic_map.get(topic, []),
            }
            for topic, expected_type in EXPECTED_TOPICS.items()
        }
        command_publishers = {
            topic: [_publisher_identity(info) for info in node.get_publishers_info_by_topic(topic)]
            for topic in OBSERVED_COMMAND_TOPICS
        }
        passed = all(item["passed"] for item in expected.values())
        receipt = {
            "schema": "go2.humble_container_graph_probe.v1",
            "passed": passed,
            "readOnlyGraphIntrospection": True,
            "messagesPublished": False,
            "subscriptionsCreated": False,
            "serviceCallsIssued": False,
            "hostKernel": platform.release(),
            "containerArchitecture": platform.machine(),
            "rosDistro": os.environ.get("ROS_DISTRO", ""),
            "rmwImplementation": os.environ.get("RMW_IMPLEMENTATION", ""),
            "expectedTopics": expected,
            "observedCommandPublishers": command_publishers,
            "topicCount": len(topic_map),
        }
        print(json.dumps(receipt, ensure_ascii=False, sort_keys=True, indent=2))
        return 0 if passed else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
