#!/usr/bin/env python3
"""Safely commission the robot's mapping source without commanding motion.

The default invocation only prints a plan.  ``--execute`` performs one
guarded daily-runtime -> mapping -> daily-runtime transaction and writes a
read-only JSON receipt.  It never calls patrol, posture, Sport API, or cmd_vel.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import time
import uuid
from pathlib import Path
from typing import Any, Dict


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = REPOSITORY_ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = REPOSITORY_ROOT / "src" / "go2_site_ops"
for dependency_root in (SITE_OPS_ROOT, PIPELINE_ROOT):
    if str(dependency_root) not in sys.path:
        sys.path.insert(0, str(dependency_root))

from go2_mapping_pipeline.mapping_mode import (  # noqa: E402
    REQUIRED_MAPPING_TOPICS,
    SshRobotMappingModeController,
    validate_mapping_source_readiness,
)


RECEIPT_SCHEMA = "go2.mapping_source_commissioning.v1"


def commissioning_plan(*, robot_host: str, robot_user: str, operator: str) -> Dict[str, Any]:
    return {
        "schema": "go2.mapping_source_commissioning_plan.v1",
        "robot": "%s@%s" % (robot_user, robot_host),
        "operator": operator,
        "motionCommandsAllowed": False,
        "steps": [
            "read_initial_mode",
            "enter_exclusive_mapping_mode",
            "verify_exact_topic_types",
            "observe_two_live_samples_from_every_required_topic",
            "verify_frames_and_livox_acceleration_unit",
            "restore_daily_runtime_even_after_failure",
        ],
        "requiredTopics": dict(REQUIRED_MAPPING_TOPICS),
    }


def run_mapping_source_commissioning(
    controller: Any,
    *,
    robot_host: str,
    robot_user: str,
    operator: str,
) -> Dict[str, Any]:
    """Execute the no-motion transaction and always attempt safe restoration."""

    started_at = time.time()
    result: Dict[str, Any] = {
        "schema": RECEIPT_SCHEMA,
        "receiptId": "mapping-source-" + uuid.uuid4().hex,
        "robot": "%s@%s" % (robot_user, robot_host),
        "operator": operator,
        "startedAt": started_at,
        "motionCommandsIssued": False,
        "initialStatus": None,
        "mappingReadiness": None,
        "dailyRuntimeRestoration": None,
        "errors": [],
        "outcome": "failed",
    }
    mapping_ready = False
    restored = False
    try:
        result["initialStatus"] = controller.status()
        result["mappingReadiness"] = validate_mapping_source_readiness(
            controller.enter()
        )
        mapping_ready = True
    except Exception as exc:
        result["errors"].append(
            {"phase": "mapping_readiness", "message": str(exc)[:2000]}
        )
    finally:
        # Restoration is unconditional.  Even a failed topic check may have
        # switched systemd into mapping mode before the failure was observed.
        try:
            result["dailyRuntimeRestoration"] = controller.exit()
            restored = True
        except Exception as exc:
            result["errors"].append(
                {"phase": "daily_runtime_restoration", "message": str(exc)[:2000]}
            )
    result["completedAt"] = time.time()
    result["durationS"] = result["completedAt"] - started_at
    if mapping_ready and restored:
        result["outcome"] = "passed"
    return result


def write_read_only_receipt(evidence_dir: Path, receipt: Dict[str, Any]) -> Dict[str, str]:
    directory = Path(evidence_dir).expanduser()
    directory.mkdir(parents=True, exist_ok=True)
    if directory.is_symlink() or not directory.is_dir():
        raise RuntimeError("evidence directory must be a real directory")
    receipt_id = str(receipt.get("receiptId", "")).strip()
    if not receipt_id or any(character not in "abcdefghijklmnopqrstuvwxyz0123456789-" for character in receipt_id):
        raise RuntimeError("receipt id is invalid")
    payload = (
        json.dumps(receipt, ensure_ascii=False, sort_keys=True, indent=2) + "\n"
    ).encode("utf-8")
    digest = hashlib.sha256(payload).hexdigest()
    receipt_path = directory / (receipt_id + ".json")
    digest_path = directory / (receipt_id + ".json.sha256")
    for path, content in (
        (receipt_path, payload),
        (digest_path, (digest + "  " + receipt_path.name + "\n").encode("ascii")),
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
    return {
        "receiptPath": str(receipt_path.resolve()),
        "sha256Path": str(digest_path.resolve()),
        "sha256": digest,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-host", required=True)
    parser.add_argument("--robot-user", default="unitree")
    parser.add_argument("--ssh-port", type=int, default=22)
    parser.add_argument(
        "--robot-command",
        default="/home/unitree/go2_fastlio_ws/scripts/control_mapping_mode.sh",
    )
    parser.add_argument("--ros2-executable", default="/opt/ros/humble/bin/ros2")
    parser.add_argument("--ready-timeout-s", type=float, default=90.0)
    parser.add_argument("--operator", required=True)
    parser.add_argument(
        "--evidence-dir", type=Path, default=Path("/data/go2/acceptance")
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="perform the no-motion mode transaction; otherwise print the plan only",
    )
    args = parser.parse_args(argv)

    plan = commissioning_plan(
        robot_host=args.robot_host,
        robot_user=args.robot_user,
        operator=args.operator,
    )
    if not args.execute:
        print(json.dumps(plan, ensure_ascii=False, sort_keys=True, indent=2))
        return 0

    controller = SshRobotMappingModeController(
        robot_host=args.robot_host,
        robot_user=args.robot_user,
        ssh_port=args.ssh_port,
        robot_command=args.robot_command,
        ros2_executable=args.ros2_executable,
        ready_timeout_s=args.ready_timeout_s,
    )
    receipt = run_mapping_source_commissioning(
        controller,
        robot_host=args.robot_host,
        robot_user=args.robot_user,
        operator=args.operator,
    )
    artifact = write_read_only_receipt(args.evidence_dir, receipt)
    print(
        json.dumps(
            {"plan": plan, "receipt": receipt, "artifact": artifact},
            ensure_ascii=False,
            sort_keys=True,
            indent=2,
        )
    )
    return 0 if receipt["outcome"] == "passed" else 2


if __name__ == "__main__":
    raise SystemExit(main())
