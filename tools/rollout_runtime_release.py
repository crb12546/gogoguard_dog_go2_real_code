#!/usr/bin/env python3
"""Transfer one published release to a robot and record its exact receipt."""

from __future__ import annotations

import argparse
import json
import re
import shlex
import shutil
import subprocess
import sys
import uuid
from pathlib import Path, PurePosixPath


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
for dependency in (
    REPOSITORY_ROOT / "src" / "go2_site_ops",
    REPOSITORY_ROOT / "services" / "go2_mapping_pipeline",
):
    if str(dependency) not in sys.path:
        sys.path.insert(0, str(dependency))

from go2_mapping_pipeline.release import ReleasePipeline  # noqa: E402
from go2_site_ops.map_store import MapVersionStore  # noqa: E402


REMOTE_IDENTITY = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:-]{0,254}$")
SSH_TRANSPORT_OPTIONS = (
    "-F",
    "/dev/null",
    "-o",
    "BatchMode=yes",
    "-o",
    "StrictHostKeyChecking=yes",
    "-o",
    "PasswordAuthentication=no",
    "-o",
    "KbdInteractiveAuthentication=no",
    "-o",
    "NumberOfPasswordPrompts=0",
    "-o",
    "IdentitiesOnly=yes",
    "-o",
    "ConnectTimeout=8",
    "-o",
    "ServerAliveInterval=5",
    "-o",
    "ServerAliveCountMax=3",
)


def _remote_identity(value: str, label: str) -> str:
    value = str(value).strip()
    if not REMOTE_IDENTITY.fullmatch(value):
        raise ValueError("invalid %s" % label)
    return value


def _absolute_remote_path(value: str, label: str) -> str:
    path = PurePosixPath(str(value))
    if not path.is_absolute() or ".." in path.parts or any(
        character.isspace() for character in str(path)
    ):
        raise ValueError("%s must be one absolute remote path without whitespace" % label)
    return str(path)


def _run(command, *, timeout: float) -> subprocess.CompletedProcess:
    try:
        return subprocess.run(
            command,
            check=True,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=timeout,
        )
    except subprocess.CalledProcessError as exc:
        detail = (exc.stderr or exc.stdout or str(exc)).strip()
        raise RuntimeError("deployment command failed: %s" % detail) from exc


def _receipt_from_output(output: str) -> dict:
    for line in reversed(output.splitlines()):
        line = line.strip()
        if not line.startswith("{"):
            continue
        try:
            value = json.loads(line)
        except ValueError:
            continue
        if isinstance(value, dict) and value.get("schema") == "go2.robot_release_install.v1":
            return value
    raise RuntimeError("robot did not return a release installation receipt")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-root", type=Path, required=True)
    parser.add_argument("--release-root", type=Path, required=True)
    parser.add_argument("--job-id", required=True)
    parser.add_argument("--approved-by", required=True)
    parser.add_argument("--robot-host", required=True)
    parser.add_argument("--robot-user", default="unitree")
    parser.add_argument("--ssh-port", type=int, default=22)
    parser.add_argument("--robot-map-root", default="/data/go2/maps")
    parser.add_argument("--robot-workspace", default="/home/unitree/go2_fastlio_ws")
    parser.add_argument("--transfer-timeout-s", type=float, default=1800.0)
    parser.add_argument("--runtime-ready-timeout-s", type=float, default=180.0)
    parser.add_argument(
        "--static-commissioning-timeout-s", type=float, default=30.0
    )
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)

    if not 1 <= args.ssh_port <= 65535:
        parser.error("ssh port must be between 1 and 65535")
    if args.transfer_timeout_s < 30.0:
        parser.error("transfer timeout must be at least 30 seconds")
    if not 10.0 <= args.runtime_ready_timeout_s <= 900.0:
        parser.error("runtime ready timeout must be between 10 and 900 seconds")
    if not 10.0 <= args.static_commissioning_timeout_s <= 120.0:
        parser.error("static commissioning timeout must be between 10 and 120 seconds")
    try:
        robot_host = _remote_identity(args.robot_host, "robot_host")
        robot_user = _remote_identity(args.robot_user, "robot_user")
        robot_map_root = _absolute_remote_path(args.robot_map_root, "robot_map_root")
        robot_workspace = _absolute_remote_path(args.robot_workspace, "robot_workspace")
    except ValueError as exc:
        parser.error(str(exc))

    store = MapVersionStore(args.map_root)
    pipeline = ReleasePipeline(args.release_root, store)
    job = pipeline.status(args.job_id)
    if job.get("state") != "published":
        parser.error("release job must be published before robot rollout")
    version_id = str(job.get("releaseVersionId", ""))
    manifest_hash = str(job.get("releaseManifestHash", ""))
    site_id = str(job.get("siteId", ""))
    release = store.verify(version_id)
    if (
        release.get("purpose") != "release"
        or release.get("siteId") != site_id
        or release.get("manifestHash") != manifest_hash
    ):
        parser.error("published job no longer matches its immutable release")
    source = store.versions_root / version_id
    token = uuid.uuid4().hex[:12]
    incoming_root = str(PurePosixPath(robot_map_root) / ".incoming")
    remote_stage = str(PurePosixPath(incoming_root) / (version_id + "." + token))
    target = "%s@%s" % (robot_user, robot_host)

    plan = {
        "schema": "go2.runtime_rollout_plan.v1",
        "siteId": site_id,
        "versionId": version_id,
        "manifestHash": manifest_hash,
        "source": str(source),
        "robot": target,
        "remoteStage": remote_stage,
        "robotMapRoot": robot_map_root,
    }
    if args.dry_run:
        print(json.dumps(plan, ensure_ascii=False, sort_keys=True, indent=2))
        return 0

    missing = [name for name in ("ssh", "rsync") if shutil.which(name) is None]
    if missing:
        parser.error("required deployment commands are missing: %s" % ", ".join(missing))

    # Rollout must not inherit a permissive user SSH configuration.  The same
    # fail-closed options protect both control commands and rsync's transport,
    # so an unknown/replaced robot host key cannot receive a production map.
    ssh_base = [
        "ssh",
        "-p",
        str(args.ssh_port),
        *SSH_TRANSPORT_OPTIONS,
        target,
    ]
    create_stage = "install -d -m 0755 %s %s" % (
        shlex.quote(incoming_root),
        shlex.quote(remote_stage),
    )
    _run(ssh_base + [create_stage], timeout=30.0)

    rsync_transport = shlex.join(
        ["ssh", "-p", str(args.ssh_port), *SSH_TRANSPORT_OPTIONS]
    )
    _run(
        [
            "rsync",
            "-a",
            "--checksum",
            "-e",
            rsync_transport,
            str(source) + "/",
            target + ":" + remote_stage + "/",
        ],
        timeout=args.transfer_timeout_s,
    )

    installer = " && ".join(
        [
            "source /home/unitree/.config/go2_runtime.env",
            "source %s/scripts/env_common.sh" % shlex.quote(robot_workspace),
            "ros2 run go2_site_ops install_runtime_release "
            "--source %s --map-root %s --site-id %s --version-id %s "
            "--manifest-hash %s --approved-by %s --consume-source "
            "--runtime-ready-timeout-s %s"
            " --static-commissioning-timeout-s %s"
            % tuple(
                shlex.quote(value)
                for value in (
                    remote_stage,
                    robot_map_root,
                    site_id,
                    version_id,
                    manifest_hash,
                    args.approved_by,
                    str(args.runtime_ready_timeout_s),
                    str(args.static_commissioning_timeout_s),
                )
            ),
        ]
    )
    installed = _run(
        ssh_base + ["bash -lc %s" % shlex.quote(installer)],
        # A rejected generation may consume one readiness window and the
        # restored generation another.  Keep transport timeout outside both.
        timeout=(
            args.runtime_ready_timeout_s * 2.0
            + args.static_commissioning_timeout_s
            + 90.0
        ),
    )
    receipt = _receipt_from_output(installed.stdout)
    if (
        receipt.get("siteId") != site_id
        or receipt.get("versionId") != version_id
        or receipt.get("manifestHash") != manifest_hash
        or not isinstance(receipt.get("staticCommissioning"), dict)
        or receipt["staticCommissioning"].get("passed") is not True
    ):
        raise RuntimeError(
            "robot receipt identifies a different or uncommissioned release"
        )
    activation = pipeline.activate(
        args.job_id,
        approved_by=args.approved_by,
        robot_receipt=receipt,
    )
    print(
        json.dumps(
            {
                "schema": "go2.runtime_rollout_result.v1",
                "plan": plan,
                "robotReceipt": receipt,
                "releaseState": "active",
                "activation": activation,
            },
            ensure_ascii=False,
            sort_keys=True,
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
