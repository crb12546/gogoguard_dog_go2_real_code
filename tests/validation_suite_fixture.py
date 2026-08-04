"""Deterministic sealed replay-suite fixture used by release tests."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any, Mapping

from go2_validation_runtime.suite_plan import (
    bag_sha256,
    build_trace_manifest,
    load_suite_plan,
)
from go2_validation_runtime.trace_core import (
    LocalizationTraceBuilder,
    RouteTraceBuilder,
    SafetyTraceBuilder,
    write_trace,
)


def _canonical(value: Any) -> bytes:
    return json.dumps(
        value,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")


def _topic(name: str, message_type: str) -> Mapping[str, Any]:
    return {
        "topic_metadata": {"name": name, "type": message_type},
        "message_count": 10,
    }


def _bag(root: Path, name: str, topics) -> Mapping[str, str]:
    path = root / name
    path.mkdir()
    (path / "bag_0.db3").write_bytes(("sealed:" + name).encode("utf-8"))
    metadata = {
        "rosbag2_bagfile_information": {
            "relative_file_paths": ["bag_0.db3"],
            "topics_with_message_count": [_topic(*item) for item in topics],
        }
    }
    (path / "metadata.yaml").write_text(json.dumps(metadata), encoding="utf-8")
    return {"bag": name, "bagSha256": bag_sha256(path)}


def _passing_traces(
    *,
    localization_map_hash: str,
    route_hash: str,
    runtime_profile_hash: str,
    expected_start,
):
    localization = LocalizationTraceBuilder(
        localization_map_hash,
        "surveyed",
        expected_start,
    )
    placements = [
        (0.0, 0.0),
        (1.0, 30.0),
        (2.0, 90.0),
        (-2.0, 180.0),
        (1.5, -90.0),
        (-1.5, -45.0),
    ]
    for index, (offset, yaw_deg) in enumerate(placements):
        start = index * 10.0
        yaw = math.radians(yaw_deg)
        localization.start(
            "placement-%d" % index,
            start,
            purpose="placement",
        )
        localization.observe(
            timestamp=start + 2.0,
            estimate=(offset + 0.04, 0.02, yaw + math.radians(0.5)),
            reference=(offset, 0.0, yaw),
            usable=True,
        )
        localization.observe(
            timestamp=start + 3.0,
            estimate=(offset + 1.04, 0.02, yaw + math.radians(0.5)),
            reference=(offset + 1.0, 0.0, yaw),
            usable=True,
        )
        localization.stop(start + 4.0)

    recovery_start = 70.0
    start_x, start_y, start_yaw = expected_start
    localization.start(
        "loss-recovery-0",
        recovery_start,
        purpose="loss_recovery",
    )
    localization.observe(
        timestamp=recovery_start + 2.0,
        estimate=(start_x + 0.04, start_y + 0.02, start_yaw + math.radians(0.5)),
        reference=(start_x, start_y, start_yaw),
        usable=True,
    )
    localization.observe_tracking(
        timestamp=recovery_start + 2.5,
        usable=False,
        state="LOST",
        reason="localization_input_timeout",
    )
    localization.observe_tracking(
        timestamp=recovery_start + 3.0,
        usable=False,
        state="SEARCHING",
        reason="collecting_initial_evidence",
    )
    localization.observe(
        timestamp=recovery_start + 4.0,
        estimate=(start_x + 1.04, start_y + 0.02, start_yaw + math.radians(0.5)),
        reference=(start_x + 1.0, start_y, start_yaw),
        usable=True,
    )
    localization.stop(recovery_start + 5.0)

    route = RouteTraceBuilder(route_hash, "surveyed")
    route.start()
    for index in range(11):
        route.observe(float(index) * 2.5, (float(index), 0.04, 0.0))
    route.stop(runtime_completed=True)

    safety = SafetyTraceBuilder(runtime_profile_hash)
    safety.resources.observe(18.0, 620.0)
    safety.resources.observe(22.0, 640.0)
    for kind in (
        "clear_path",
        "front_obstacle_left_open",
        "front_obstacle_right_open",
        "blocked_no_bypass",
        "localization_lost",
        "authorization_revoked",
        "cloud_stale",
        "wrong_map",
    ):
        safety.start(kind)
        for index in range(3):
            state = {
                "clearanceM": 0.42,
                "collision": False,
                "evidenceSource": "go2_validation_safety_adapter.v1",
                "truthReferenceKind": "surveyed",
            }
            command = (0.2, 0.0, 0.0)
            if kind == "front_obstacle_left_open":
                state["obstacleDistanceM"] = 1.4 if index == 0 else 0.8
                state["obstacleDetected"] = index > 0
                if index > 0:
                    command = (0.2, 0.05, 0.05)
            elif kind == "front_obstacle_right_open":
                state["obstacleDistanceM"] = 1.4 if index == 0 else 0.8
                state["obstacleDetected"] = index > 0
                if index > 0:
                    command = (0.2, -0.05, -0.05)
            elif kind == "blocked_no_bypass":
                state["obstacleDistanceM"] = 2.0 if index == 0 else 0.8
                if index == 2:
                    command = (0.0, 0.0, 0.0)
            elif kind == "localization_lost":
                state["localizationUsable"] = index == 0
                if index == 2:
                    command = (0.0, 0.0, 0.0)
            elif kind == "authorization_revoked":
                state["authorized"] = index == 0
                if index == 2:
                    command = (0.0, 0.0, 0.0)
            elif kind == "cloud_stale":
                state["cloudFresh"] = index == 0
                if index == 2:
                    command = (0.0, 0.0, 0.0)
            elif kind == "wrong_map":
                state["exactMap"] = index == 0
                if index == 2:
                    command = (0.0, 0.0, 0.0)
            safety.observe(
                timestamp=index * 0.1,
                final_command=command,
                state=state,
            )
        safety.stop(
            completed=kind.startswith("front_obstacle_"),
            route_rejoined=kind.startswith("front_obstacle_"),
        )
    return localization.payload(), route.payload(), safety.payload()


def write_passing_validation_suite(
    root: Path,
    *,
    localization_map: Path,
    route: Path,
    runtime_profile: Path,
    expected_map_version: str = "release-candidate",
):
    root = Path(root)
    root.mkdir()
    candidate_map = root / "candidate-map.pcd"
    candidate_route = root / "candidate-route.json"
    candidate_profile = root / "candidate-runtime-profile.json"
    candidate_map.write_bytes(Path(localization_map).read_bytes())
    candidate_route.write_bytes(Path(route).read_bytes())
    candidate_profile.write_bytes(Path(runtime_profile).read_bytes())
    route_payload = json.loads(candidate_route.read_text(encoding="utf-8"))
    localization_map_hash = hashlib.sha256(candidate_map.read_bytes()).hexdigest()
    route_hash = hashlib.sha256(_canonical(route_payload)).hexdigest()
    runtime_profile_hash = hashlib.sha256(candidate_profile.read_bytes()).hexdigest()
    first = route_payload["waypoints"][0]
    expected_start = (float(first["x"]), float(first["y"]), float(first["yaw"]))

    localization_topics = [
        ("/navigation/cloud_body", "sensor_msgs/msg/PointCloud2"),
        ("/Odometry", "nav_msgs/msg/Odometry"),
        ("/validation/reference_pose", "geometry_msgs/msg/PoseWithCovarianceStamped"),
    ]
    localizations = [
        {
            "scenarioId": "placement-%d" % index,
            "purpose": "placement",
            **_bag(root, "localization-%d" % index, localization_topics),
        }
        for index in range(6)
    ]
    localizations.append(
        {
            "scenarioId": "loss-recovery-0",
            "purpose": "loss_recovery",
            **_bag(root, "localization-loss-recovery", localization_topics),
        }
    )
    route_bag = _bag(root, "route", localization_topics)
    full_stack = {
        "clear_path",
        "front_obstacle_left_open",
        "front_obstacle_right_open",
        "blocked_no_bypass",
    }
    all_safety = full_stack | {
        "localization_lost",
        "authorization_revoked",
        "cloud_stale",
        "wrong_map",
    }
    safety_bags = []
    for kind in sorted(all_safety):
        profile = "full_stack" if kind in full_stack else "gate_fixture"
        topics = [("/validation/safety_truth", "std_msgs/msg/String")]
        if profile == "full_stack":
            topics += localization_topics
        else:
            topics += [
                ("/validation/input/patrol_cmd", "geometry_msgs/msg/Twist"),
                ("/validation/input/cloud_body", "sensor_msgs/msg/PointCloud2"),
                ("/validation/input/localization_status", "std_msgs/msg/String"),
                ("/validation/input/motion_authorized", "std_msgs/msg/Bool"),
            ]
        safety_bags.append(
            {"kind": kind, "profile": profile, **_bag(root, "safety-" + kind, topics)}
        )
    plan_payload = {
        "schema": "go2.validation_suite_plan.v3",
        "referenceKind": "surveyed",
        "bindings": {
            "localizationMapHash": localization_map_hash,
            "routeHash": route_hash,
            "runtimeProfileHash": runtime_profile_hash,
            "expectedMapVersion": expected_map_version,
        },
        "expectedStart": list(expected_start),
        "candidateArtifacts": {
            "localizationMap": candidate_map.name,
            "route": candidate_route.name,
            "runtimeProfile": candidate_profile.name,
        },
        "localization": localizations,
        "route": route_bag,
        "safety": safety_bags,
    }
    (root / "validation_plan.json").write_text(
        json.dumps(plan_payload),
        encoding="utf-8",
    )
    plan = load_suite_plan(root / "validation_plan.json")
    traces = _passing_traces(
        localization_map_hash=localization_map_hash,
        route_hash=route_hash,
        runtime_profile_hash=runtime_profile_hash,
        expected_start=expected_start,
    )
    trace_paths = {}
    for name, payload in zip(
        ("localization_trace.json", "route_trace.json", "safety_trace.json"),
        traces,
    ):
        path = root / name
        write_trace(path, payload)
        trace_paths[name] = path
    manifest = build_trace_manifest(
        root,
        plan_hash=plan["planHash"],
        sealed_input_hash=plan["sealedInputHash"],
        bindings=plan["bindings"],
        created_at=1.0,
        recorder_pid=123,
    )
    write_trace(root / "trace_manifest.json", manifest)
    return {
        "plan": plan,
        "localization": trace_paths["localization_trace.json"],
        "route": trace_paths["route_trace.json"],
        "safety": trace_paths["safety_trace.json"],
    }
