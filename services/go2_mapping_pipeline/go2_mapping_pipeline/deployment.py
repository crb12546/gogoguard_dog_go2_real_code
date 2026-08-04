"""Durable, non-retrying robot rollout worker for published releases."""

from __future__ import annotations

import fcntl
import hashlib
import json
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Dict

from .release import (
    ROBOT_ROLLOUT_REQUEST_SCHEMA,
    ReleaseError,
    ReleasePipeline,
    _atomic_json,
    _read_json,
)


REMOTE_IDENTITY = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:-]{0,254}$")


class RobotRolloutWorker:
    """Consume explicit rollout requests one at a time without guessing retries."""

    def __init__(
        self,
        pipeline: ReleasePipeline,
        *,
        rollout_tool: Path,
        robot_host: str,
        robot_user: str = "unitree",
        ssh_port: int = 22,
        robot_map_root: str = "/data/go2/maps",
        robot_workspace: str = "/home/unitree/go2_fastlio_ws",
        timeout_s: float = 2100.0,
    ):
        self.pipeline = pipeline
        rollout_tool = Path(rollout_tool)
        if rollout_tool.is_symlink() or not rollout_tool.is_file():
            raise ReleaseError("rollout tool must be a regular file")
        self.rollout_tool = rollout_tool.resolve()
        self.robot_host = str(robot_host).strip()
        self.robot_user = str(robot_user).strip()
        if not REMOTE_IDENTITY.fullmatch(self.robot_host) or not REMOTE_IDENTITY.fullmatch(
            self.robot_user
        ):
            raise ReleaseError("robot SSH identity is invalid")
        if not 1 <= int(ssh_port) <= 65535:
            raise ReleaseError("robot SSH port is invalid")
        self.ssh_port = int(ssh_port)
        self.robot_map_root = str(robot_map_root)
        self.robot_workspace = str(robot_workspace)
        self.timeout_s = float(timeout_s)
        if self.timeout_s < 60.0:
            raise ReleaseError("robot rollout timeout must be at least 60 seconds")
        self.lock_path = self.pipeline.root / "robot-rollout-worker.lock"

    def run_once(self) -> Dict[str, Any]:
        with self.lock_path.open("a+", encoding="utf-8") as lock:
            try:
                fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return {
                    "schema": "go2.robot_rollout_worker_run.v1",
                    "busy": True,
                    "jobs": [],
                }
            results = []
            for job_root in sorted(self.pipeline.jobs_root.iterdir()):
                if job_root.is_symlink() or not job_root.is_dir():
                    continue
                request_path = job_root / "robot_rollout.json"
                if request_path.is_file() and not request_path.is_symlink():
                    results.append(self._advance(job_root.name, request_path))
            return {
                "schema": "go2.robot_rollout_worker_run.v1",
                "busy": False,
                "completedAt": time.time(),
                "jobs": results,
            }

    def _advance(self, job_id: str, request_path: Path) -> Dict[str, Any]:
        job = self.pipeline.status(job_id)
        request = _read_json(request_path, ROBOT_ROLLOUT_REQUEST_SCHEMA)
        state = str(request.get("state"))
        if state in {"completed", "failed"}:
            return {"jobId": job_id, "state": state, "action": "none"}
        if job.get("state") == "active":
            request["state"] = "completed"
            request["finishedAt"] = time.time()
            request["reconciledAfterWorkerRestart"] = state == "running"
            request["robotActivationReceiptHash"] = job.get(
                "robotActivationReceiptHash"
            )
            _atomic_json(request_path, request)
            return {"jobId": job_id, "state": "completed", "action": "reconciled"}
        if state == "running":
            request["state"] = "failed"
            request["finishedAt"] = time.time()
            request["failure"] = "interrupted_rollout_requires_operator_retry"
            _atomic_json(request_path, request)
            return {"jobId": job_id, "state": "failed", "action": "interrupted"}
        if state != "queued" or job.get("state") != "published":
            request["state"] = "failed"
            request["finishedAt"] = time.time()
            request["failure"] = "release_is_no_longer_publishable"
            _atomic_json(request_path, request)
            return {"jobId": job_id, "state": "failed", "action": "rejected"}

        # Re-read through the pipeline before starting so changed request
        # bindings are rejected by one shared validator.
        self.pipeline.robot_rollout_status(job_id)
        request["state"] = "running"
        request["startedAt"] = time.time()
        _atomic_json(request_path, request)
        command = [
            sys.executable,
            str(self.rollout_tool),
            "--map-root",
            str(self.pipeline.map_store.root),
            "--release-root",
            str(self.pipeline.root),
            "--job-id",
            job_id,
            "--approved-by",
            str(request["requestedBy"]),
            "--robot-host",
            self.robot_host,
            "--robot-user",
            self.robot_user,
            "--ssh-port",
            str(self.ssh_port),
            "--robot-map-root",
            self.robot_map_root,
            "--robot-workspace",
            self.robot_workspace,
        ]
        try:
            completed = subprocess.run(
                command,
                check=True,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=self.timeout_s,
            )
            result = json.loads(completed.stdout)
            if (
                not isinstance(result, dict)
                or result.get("schema") != "go2.runtime_rollout_result.v1"
                or self.pipeline.status(job_id).get("state") != "active"
            ):
                raise ReleaseError("rollout tool did not activate the exact release")
            request["state"] = "completed"
            request["finishedAt"] = time.time()
            request["resultHash"] = hashlib.sha256(
                completed.stdout.encode("utf-8")
            ).hexdigest()
            request["robotActivationReceiptHash"] = self.pipeline.status(job_id).get(
                "robotActivationReceiptHash"
            )
            _atomic_json(request_path, request)
            return {"jobId": job_id, "state": "completed", "action": "activated"}
        except Exception as exc:
            request["state"] = "failed"
            request["finishedAt"] = time.time()
            if isinstance(exc, subprocess.CalledProcessError):
                detail = (exc.stderr or exc.stdout or str(exc)).strip()
            else:
                detail = str(exc)
            request["failure"] = detail[-4000:] or "robot rollout failed"
            _atomic_json(request_path, request)
            return {
                "jobId": job_id,
                "state": "failed",
                "action": "failed",
                "error": request["failure"],
            }
