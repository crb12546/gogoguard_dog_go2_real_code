"""SSH control and resumable transfer for the robot-side capture authority."""

from __future__ import annotations

import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import time
from pathlib import Path, PurePosixPath
from typing import Any, Dict, Mapping, Optional, Sequence


SESSION_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
REMOTE_IDENTITY = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:-]{0,254}$")
RECEIPT_SCHEMA = "go2.robot_capture_control.v1"
SEAL_SCHEMA = "go2.robot_capture_seal.v1"


class RemoteRecorderError(RuntimeError):
    pass


def _canonical(value: Mapping[str, Any]) -> bytes:
    return json.dumps(
        value, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _identity(value: str, label: str) -> str:
    value = str(value).strip()
    if not REMOTE_IDENTITY.fullmatch(value):
        raise RemoteRecorderError("invalid %s" % label)
    return value


def _remote_path(value: str, label: str) -> str:
    path = PurePosixPath(str(value))
    if (
        not path.is_absolute()
        or path == PurePosixPath("/")
        or ".." in path.parts
        or any(character.isspace() for character in str(path))
    ):
        raise RemoteRecorderError("invalid %s" % label)
    return str(path)


def _session(value: str) -> str:
    value = str(value).strip()
    if not SESSION_ID.fullmatch(value):
        raise RemoteRecorderError("invalid capture session id")
    return value


class SshRobotRecorderBackend:
    """Start/stop on the robot; retrieve exact sealed bytes with rsync."""

    robot_authoritative = True

    def __init__(
        self,
        *,
        robot_host: str,
        robot_user: str = "unitree",
        ssh_port: int = 22,
        robot_command: str = (
            "/home/unitree/go2_fastlio_ws/scripts/control_mapping_recording.sh"
        ),
        remote_capture_root: str = "/data/go2/mapping-captures",
        command_runner: Optional[Any] = None,
    ):
        self.robot_host = _identity(robot_host, "robot host")
        self.robot_user = _identity(robot_user, "robot user")
        if not 1 <= int(ssh_port) <= 65535:
            raise RemoteRecorderError("robot SSH port is invalid")
        self.ssh_port = int(ssh_port)
        self.robot_command = _remote_path(robot_command, "robot recorder command")
        self.remote_capture_root = _remote_path(
            remote_capture_root, "robot capture root"
        )
        self._run = command_runner or subprocess.run
        if command_runner is None:
            missing = [name for name in ("ssh", "rsync") if shutil.which(name) is None]
            if missing:
                raise RemoteRecorderError(
                    "remote recorder tools are unavailable: %s" % missing
                )

    def _ssh_options(self) -> list[str]:
        return [
            "-F",
            "/dev/null",
            "-p",
            str(self.ssh_port),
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
        ]

    def _target(self) -> str:
        return "%s@%s" % (self.robot_user, self.robot_host)

    @staticmethod
    def _append_log(path: Path, event: Mapping[str, Any]) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(event, ensure_ascii=False, sort_keys=True) + "\n")
            stream.flush()
            os.fsync(stream.fileno())

    @staticmethod
    def _receipt(output: str, action: str, session_id: str) -> Dict[str, Any]:
        for line in reversed(str(output).splitlines()):
            line = line.strip()
            if not line.startswith("{"):
                continue
            try:
                value = json.loads(line)
            except ValueError:
                continue
            if (
                isinstance(value, dict)
                and value.get("schema") == RECEIPT_SCHEMA
                and value.get("action") == action
                and value.get("sessionId") == session_id
            ):
                return value
        raise RemoteRecorderError("robot returned no valid recorder receipt")

    def _control(
        self,
        action: str,
        session_id: str,
        *,
        log_path: Path,
        timeout_s: float,
    ) -> Dict[str, Any]:
        session_id = _session(session_id)
        remote = " ".join(
            shlex.quote(value)
            for value in (self.robot_command, action, session_id)
        )
        command = ["ssh", *self._ssh_options(), self._target(), remote]
        started = time.time()
        event: Dict[str, Any] = {
            "schema": "go2.capture_transport_event.v1",
            "stage": "remote_%s" % action,
            "state": "started",
            "sessionId": session_id,
            "startedAt": started,
            "command": command[:-1] + ["<fixed-remote-recorder-command>"],
        }
        self._append_log(log_path, event)
        try:
            completed = self._run(
                command,
                check=False,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=timeout_s,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            self._append_log(
                log_path,
                {
                    **event,
                    "state": "unavailable",
                    "completedAt": time.time(),
                    "error": str(exc),
                },
            )
            raise RemoteRecorderError("robot recorder command unavailable: %s" % exc)
        if completed.returncode != 0:
            detail = (completed.stderr or completed.stdout or "").strip()[-4000:]
            self._append_log(
                log_path,
                {
                    **event,
                    "state": "failed",
                    "completedAt": time.time(),
                    "returnCode": completed.returncode,
                    "detail": detail,
                },
            )
            raise RemoteRecorderError("robot recorder command failed: %s" % detail)
        receipt = self._receipt(completed.stdout, action, session_id)
        self._append_log(
            log_path,
            {
                **event,
                "state": "complete",
                "completedAt": time.time(),
                "returnCode": completed.returncode,
                "receipt": receipt,
            },
        )
        return receipt

    def start(
        self,
        command: Sequence[str],
        *,
        cwd: Path,
        log_path: Path,
    ) -> Dict[str, Any]:
        if len(command) != 2:
            raise RemoteRecorderError("remote recorder needs one local destination")
        destination = Path(command[1]).resolve()
        session_id = _session(destination.name)
        if destination.exists() or destination.is_symlink():
            raise RemoteRecorderError("local capture destination already exists")
        destination.mkdir(parents=True)
        try:
            receipt = self._control(
                "start",
                session_id,
                log_path=log_path,
                timeout_s=45.0,
            )
        except Exception:
            destination.rmdir()
            raise
        return {
            "backend": "robot_authoritative_rsync_v1",
            "sessionId": session_id,
            "localBagPath": str(destination),
            "remoteBagPath": "%s/%s/bag"
            % (self.remote_capture_root, session_id),
            "transportLogPath": str(log_path),
            "startReceipt": receipt,
            "lastRemoteContactAt": time.time(),
            "networkFailureCount": 0,
            "stopReceipt": None,
            "transferReceipt": None,
        }

    def running(self, record: Mapping[str, Any]) -> bool:
        mutable = record if isinstance(record, dict) else None
        try:
            receipt = self._control(
                "status",
                _session(record["sessionId"]),
                log_path=Path(record["transportLogPath"]),
                timeout_s=20.0,
            )
        except Exception as exc:
            if mutable is not None:
                mutable["networkFailureCount"] = int(
                    mutable.get("networkFailureCount", 0)
                ) + 1
                mutable["lastTransportError"] = str(exc)
                mutable["lastTransportErrorAt"] = time.time()
            # Loss of the control link is not evidence that robot recording
            # stopped.  systemd remains authoritative until it answers again.
            return True
        if mutable is not None:
            mutable["lastRemoteContactAt"] = time.time()
            mutable["lastStatusReceipt"] = receipt
            mutable["lastTransportError"] = None
        state = receipt.get("state", {}).get("state")
        return state in {"recording", "stopping", "finalizing"}

    def stop(self, record: Mapping[str, Any], *, timeout_s: float) -> int:
        receipt = self._control(
            "stop",
            _session(record["sessionId"]),
            log_path=Path(record["transportLogPath"]),
            timeout_s=max(960.0, float(timeout_s)),
        )
        if isinstance(record, dict):
            record["stopReceipt"] = receipt
            record["lastRemoteContactAt"] = time.time()
        state = receipt.get("state", {})
        if state.get("state") not in {"sealed", "failed"}:
            raise RemoteRecorderError("robot capture did not reach a terminal state")
        # Transfer failed evidence too; production eligibility is checked only
        # after every diagnostic byte is local and hash-verified.
        return 0

    def fetch(self, record: Mapping[str, Any], destination: Path) -> Dict[str, Any]:
        session_id = _session(record["sessionId"])
        destination = Path(destination).resolve()
        if str(destination) != str(Path(record["localBagPath"]).resolve()):
            raise RemoteRecorderError("capture transfer destination changed")
        if destination.is_symlink() or not destination.is_dir():
            raise RemoteRecorderError("capture transfer destination is unsafe")
        transport = shlex.join(["ssh", *self._ssh_options()])
        remote_source = "%s:%s/%s/bag/" % (
            self._target(),
            self.remote_capture_root,
            session_id,
        )
        command = [
            "rsync",
            "-a",
            "--partial",
            "--partial-dir=.rsync-partial",
            "--checksum",
            "--protect-args",
            "-e",
            transport,
            remote_source,
            str(destination) + "/",
        ]
        log_path = Path(record["transportLogPath"])
        started = time.time()
        self._append_log(
            log_path,
            {
                "schema": "go2.capture_transport_event.v1",
                "stage": "rsync_fetch",
                "state": "started",
                "sessionId": session_id,
                "startedAt": started,
                "destination": str(destination),
            },
        )
        try:
            completed = self._run(
                command,
                check=False,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=3600.0,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise RemoteRecorderError("capture rsync unavailable: %s" % exc)
        if completed.returncode != 0:
            stop_state = record.get("stopReceipt", {}).get("state", {}).get("state")
            if stop_state == "failed":
                failure_destination = destination / "diagnostics" / "remote_failure"
                failure_destination.mkdir(parents=True, exist_ok=True)
                failure_source = "%s:%s/%s/" % (
                    self._target(),
                    self.remote_capture_root,
                    session_id,
                )
                failure_command = [
                    "rsync",
                    "-a",
                    "--partial",
                    "--include=*.json",
                    "--include=*.jsonl",
                    "--include=*.log",
                    "--exclude=*",
                    "-e",
                    transport,
                    failure_source,
                    str(failure_destination) + "/",
                ]
                fallback = self._run(
                    failure_command,
                    check=False,
                    text=True,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    timeout=300.0,
                )
                if fallback.returncode == 0 and any(failure_destination.rglob("*")):
                    return {
                        "schema": "go2.capture_transfer_receipt.v1",
                        "sessionId": session_id,
                        "productionCaptureHealthy": False,
                        "remoteState": "failed",
                        "failureEvidenceOnly": True,
                        "startedAt": started,
                        "completedAt": time.time(),
                    }
            raise RemoteRecorderError(
                "capture rsync failed: %s"
                % (completed.stderr or completed.stdout or "")[-4000:]
            )
        receipt = self._verify_transfer(destination, session_id)
        receipt["startedAt"] = started
        receipt["completedAt"] = time.time()
        if isinstance(record, dict):
            record["transferReceipt"] = receipt
        self._append_log(
            log_path,
            {
                "schema": "go2.capture_transport_event.v1",
                "stage": "rsync_fetch",
                "state": "complete",
                "sessionId": session_id,
                **receipt,
            },
        )
        return receipt

    @staticmethod
    def _verify_transfer(destination: Path, session_id: str) -> Dict[str, Any]:
        seal_path = destination / "remote_seal.json"
        if seal_path.is_symlink() or not seal_path.is_file():
            raise RemoteRecorderError("transferred capture has no remote seal")
        try:
            seal = json.loads(seal_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise RemoteRecorderError("invalid transferred capture seal: %s" % exc)
        if (
            not isinstance(seal, dict)
            or seal.get("schema") != SEAL_SCHEMA
            or seal.get("sessionId") != session_id
            or seal.get("state") not in {"sealed", "failed"}
        ):
            raise RemoteRecorderError("transferred capture seal is not terminal")
        supplied_seal_hash = str(seal.get("sealSha256", ""))
        unsigned = dict(seal)
        unsigned.pop("sealSha256", None)
        if supplied_seal_hash != hashlib.sha256(_canonical(unsigned)).hexdigest():
            raise RemoteRecorderError("transferred capture seal hash mismatch")
        records = seal.get("files")
        if not isinstance(records, list) or not records:
            raise RemoteRecorderError("transferred capture seal has no file index")
        expected_paths = set()
        for record in records:
            if not isinstance(record, dict):
                raise RemoteRecorderError("transferred capture file index is invalid")
            relative = PurePosixPath(str(record.get("path", "")))
            if relative.is_absolute() or ".." in relative.parts or not relative.parts:
                raise RemoteRecorderError("transferred capture file path is unsafe")
            candidate = destination.joinpath(*relative.parts)
            if candidate.is_symlink() or not candidate.is_file():
                raise RemoteRecorderError("transferred capture file is missing: %s" % relative)
            if candidate.stat().st_size != int(record.get("size", -1)):
                raise RemoteRecorderError("transferred capture file size mismatch: %s" % relative)
            if _sha256_file(candidate) != record.get("sha256"):
                raise RemoteRecorderError("transferred capture file hash mismatch: %s" % relative)
            expected_paths.add(relative.as_posix())
        actual_paths = {
            path.relative_to(destination).as_posix()
            for path in destination.rglob("*")
            if path.is_file() and path != seal_path
        }
        if actual_paths != expected_paths:
            raise RemoteRecorderError("transferred capture file set differs from seal")
        expected_set_hash = hashlib.sha256(_canonical({"files": records})).hexdigest()
        if seal.get("fileSetHash") != expected_set_hash:
            raise RemoteRecorderError("transferred capture file-set hash mismatch")
        return {
            "schema": "go2.capture_transfer_receipt.v1",
            "sessionId": session_id,
            "sealSha256": supplied_seal_hash,
            "fileSetHash": expected_set_hash,
            "fileCount": len(records) + 1,
            "productionCaptureHealthy": seal.get("productionCaptureHealthy") is True,
            "remoteState": seal.get("state"),
            "bytes": sum(int(record["size"]) for record in records)
            + seal_path.stat().st_size,
        }
