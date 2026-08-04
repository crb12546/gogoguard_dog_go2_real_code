"""Shared exact raw evidence for static-runtime receipt tests."""

from go2_site_ops.static_runtime_core import REQUIRED_SERVICES, REQUIRED_TOPICS


def valid_static_evidence(
    *,
    version_id: str,
    manifest_hash: str,
    runtime_instance_id: str,
    runtime_state: str = "POSITIONING",
):
    runtime = []
    localization = []
    safety = []
    trace_status = []
    for sequence in (10, 11):
        runtime.append(
            {
                "schema": "go2.runtime_status.v1",
                "runtimeInstanceId": runtime_instance_id,
                "statusSequence": sequence,
                "mapVersion": version_id,
                "manifestHash": manifest_hash,
                "state": runtime_state,
                "motionAuthorized": False,
            }
        )
        localization.append(
            {
                "schemaVersion": 1,
                "mapVersion": version_id,
                "state": "SEARCHING",
                "usable": False,
            }
        )
        safety.append(
            {
                "schema": "go2.safety_status.v1",
                "expectedMapVersion": version_id,
                "exactMap": True,
                "authorized": False,
                "cloudFresh": True,
                "stopReason": "runtime_motion_not_authorized",
            }
        )
        trace_status.append(
            {
                "schema": "go2.runtime_trace_status.v1",
                "writable": True,
                "path": "/data/go2/runtime_logs/runtime-test.jsonl",
                "recordsWritten": sequence,
                "lastFsyncAt": float(sequence),
                "lastFsyncAgeS": 0.1,
                "binding": {
                    "mapVersion": version_id,
                    "manifestHash": manifest_hash,
                },
            }
        )
    return {
        "topicTypes": {name: [kind] for name, kind in REQUIRED_TOPICS.items()},
        "serviceTypes": {
            name: [kind] for name, kind in REQUIRED_SERVICES.items()
        },
        "samples": {
            "/go2/runtime/status": runtime,
            "/localization/status": localization,
            "/go2/safety/status": safety,
            "/go2/runtime/trace_status": trace_status,
            "/go2/runtime/motion_authorized": [False, False],
            "/cmd_vel": [
                {"values": [0.0, 0.0, 0.0]},
                {"values": [0.0, 0.0, 0.0]},
            ],
            "/navigation/cloud_body": [
                {"frameId": "base_link"},
                {"frameId": "base_link"},
            ],
            "/Odometry": [
                {"frameId": "odom", "childFrameId": "base_link"},
                {"frameId": "odom", "childFrameId": "base_link"},
            ],
            "/lf/sportmodestate": [
                {"errorCode": 1001, "mode": 1, "progress": 0.0, "gaitType": 0, "velocity": [0.0, 0.0, 0.0]},
                {"errorCode": 1001, "mode": 1, "progress": 0.0, "gaitType": 0, "velocity": [0.0, 0.0, 0.0]},
            ],
        },
        "runtimeFiles": {
            "performance": {
                "size": 100,
                "mtimeAgeS": 0.2,
                "latestSample": {"monotonic_s": 10.0},
            },
            "sdkEvents": {
                "size": 100,
                "mtimeAgeS": 0.2,
                "startupStop": {
                    "schema": "go2.sdk_motion_event.v1",
                    "event": "startup_stop",
                    "returnCode": 0,
                },
                "latestEvent": {
                    "schema": "go2.sdk_motion_event.v1",
                    "event": "timing",
                },
            },
        },
    }
