"""Recoverable capture-to-GLIM worker for the field mapping computer.

The browser writes only the delivery-session state.  This worker owns the
long-running rosbag and mapping processes, seals the exact capture evidence,
and advances one durable state at a time.  It never runs on the robot motion
controller and it never invents progress from the UI state alone.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import signal
import subprocess
import tarfile
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Sequence

from .core import BagIdentity, MappingPipeline, PipelineError, SensorInternalCalibration
from .mapping_mode import validate_mapping_source_readiness


JOB_SCHEMA = "go2.mapping_intake_job.v1"
CAPTURE_SCHEMA = "go2.mapping_capture_manifest.v2"
CAPTURE_CLASS = "production_field_mapping"
DELIVERY_SCHEMA = "go2.delivery_session.v1"
PREPARATION_REQUEST_SCHEMA = "go2.capture_preparation_request.v1"
PREFLIGHT_SCHEMA = "go2.mapping_capture_preflight.v1"
SAFE_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
ACTIVE_DELIVERY_STATES = {"capturing", "paused", "capture_review"}
TERMINAL_JOB_STATES = {"review_version_published", "failed"}


class AcquisitionError(ValueError):
    pass


def _canonical_bytes(value: Any) -> bytes:
    return json.dumps(
        value,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")


def _sha256(value: Any) -> str:
    return hashlib.sha256(_canonical_bytes(value)).hexdigest()


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _atomic_json(path: Path, value: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(
        prefix=".%s." % path.name,
        dir=str(path.parent),
    )
    temporary_path = Path(temporary)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
            json.dump(value, handle, ensure_ascii=False, sort_keys=True, indent=2)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(str(temporary_path), str(path))
    finally:
        if temporary_path.exists():
            temporary_path.unlink()


def _read_object(path: Path, schema: str) -> Dict[str, Any]:
    if path.is_symlink() or not path.is_file():
        raise AcquisitionError("required state file is unavailable: %s" % path)
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise AcquisitionError("invalid state file %s: %s" % (path, exc))
    if not isinstance(value, dict) or value.get("schema") != schema:
        raise AcquisitionError("unsupported state schema in %s" % path)
    return value


def _identifier(value: Any, label: str) -> str:
    normalized = str(value).strip()
    if not SAFE_ID.fullmatch(normalized):
        raise AcquisitionError("invalid %s" % label)
    return normalized


def _mapping_attempt_id(session_id: str, attempt: int) -> str:
    suffix = "-glim-%02d" % attempt
    candidate = session_id + suffix
    if len(candidate) <= 128:
        return candidate
    digest = hashlib.sha256(session_id.encode("utf-8")).hexdigest()[:24]
    return "capture-%s%s" % (digest, suffix)


def _build_attempt_id(session_id: str, attempt: int) -> str:
    suffix = "-review-%02d" % attempt
    candidate = session_id + suffix
    if len(candidate) <= 128:
        return candidate
    digest = hashlib.sha256(session_id.encode("utf-8")).hexdigest()[:24]
    return "build-%s%s" % (digest, suffix)


def _process_start_ticks(pid: int) -> str:
    stat_path = Path("/proc") / str(int(pid)) / "stat"
    try:
        # Field 22 is process start time. The executable name in parentheses
        # may contain spaces, so split only after the final ')'.
        suffix = stat_path.read_text(encoding="utf-8").rsplit(")", 1)[1].split()
        return suffix[19]
    except (OSError, IndexError, ValueError) as exc:
        raise AcquisitionError("cannot identify recorder process: %s" % exc)


def _process_command(pid: int) -> Sequence[str]:
    try:
        raw = (Path("/proc") / str(int(pid)) / "cmdline").read_bytes()
    except OSError as exc:
        raise AcquisitionError("cannot inspect recorder command: %s" % exc)
    return [part.decode("utf-8", errors="strict") for part in raw.split(b"\0") if part]


class SubprocessRecorderBackend:
    """Own or safely re-adopt one rosbag recorder process on Linux."""

    def __init__(self):
        self._children: Dict[int, subprocess.Popen] = {}
        self._logs: Dict[int, Any] = {}

    def start(
        self,
        command: Sequence[str],
        *,
        cwd: Path,
        log_path: Path,
    ) -> Dict[str, Any]:
        log_path.parent.mkdir(parents=True, exist_ok=True)
        log = log_path.open("ab", buffering=0)
        try:
            process = subprocess.Popen(
                [str(value) for value in command],
                cwd=str(cwd),
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        except Exception:
            log.close()
            raise
        self._children[process.pid] = process
        self._logs[process.pid] = log
        return {
            "pid": process.pid,
            "processStartTicks": _process_start_ticks(process.pid),
            # A shebang may replace argv[0] with its interpreter. Persist the
            # kernel-visible argv so PID reuse or an unrelated process can
            # never be mistaken for this recorder after a worker restart.
            "command": list(_process_command(process.pid)),
            "requestedCommand": [str(value) for value in command],
            "logPath": str(log_path),
        }

    @staticmethod
    def _matches(record: Mapping[str, Any]) -> bool:
        try:
            pid = int(record["pid"])
            expected_ticks = str(record["processStartTicks"])
            expected_command = [str(value) for value in record["command"]]
            return (
                _process_start_ticks(pid) == expected_ticks
                and list(_process_command(pid)) == expected_command
            )
        except (KeyError, TypeError, ValueError, AcquisitionError):
            return False

    def running(self, record: Mapping[str, Any]) -> bool:
        pid = int(record.get("pid", -1))
        child = self._children.get(pid)
        if child is not None:
            return child.poll() is None
        return self._matches(record)

    @staticmethod
    def fetch(record: Mapping[str, Any], destination: Path) -> Dict[str, Any]:
        destination = Path(destination)
        if destination.is_symlink() or not destination.is_dir():
            raise AcquisitionError("local recorder capture is unavailable")
        return {
            "schema": "go2.capture_transfer_receipt.v1",
            "backend": "local_process",
            "sessionId": destination.name,
            "completedAt": time.time(),
        }

    def stop(self, record: Mapping[str, Any], *, timeout_s: float) -> int:
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise AcquisitionError("recorder stop timeout must be positive")
        if not self._matches(record):
            raise AcquisitionError("recorder process identity changed before stop")
        pid = int(record["pid"])
        child = self._children.get(pid)
        os.killpg(pid, signal.SIGINT)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if child is not None:
                code = child.poll()
                if code is not None:
                    self._close(pid)
                    return int(code)
            elif not self._matches(record):
                return 0
            time.sleep(0.1)
        if self._matches(record):
            os.killpg(pid, signal.SIGTERM)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if child is not None:
                code = child.poll()
                if code is not None:
                    self._close(pid)
                    return int(code)
            elif not self._matches(record):
                return 0
            time.sleep(0.1)
        if self._matches(record):
            os.killpg(pid, signal.SIGKILL)
        if child is not None:
            code = child.wait(timeout=5.0)
            self._close(pid)
            return int(code)
        return -int(signal.SIGKILL)

    def _close(self, pid: int) -> None:
        self._children.pop(pid, None)
        log = self._logs.pop(pid, None)
        if log is not None:
            log.close()


class MappingAcquisitionWorker:
    """Advance one field session from rosbag recording to review geometry."""

    def __init__(
        self,
        *,
        state_path: Path,
        intake_root: Path,
        capture_root: Path,
        recorder_script: Path,
        pipeline: MappingPipeline,
        calibration: SensorInternalCalibration,
        mapping_mode_controller: Any,
        recorder_backend: Optional[Any] = None,
        map_store: Optional[Any] = None,
        coordinate_contract_hash: Optional[str] = None,
        finalize_timeout_s: float = 45.0,
        maximum_glim_attempts: int = 2,
        mount_calibration: Optional[Any] = None,
        require_robot_authoritative: bool = True,
        preflight_lease_s: float = 900.0,
        glim_compute_profile: str = "cpu",
    ):
        self.state_path = Path(state_path).resolve()
        self.intake_root = Path(intake_root).resolve()
        self.capture_root = Path(capture_root).resolve()
        self.recorder_script = Path(recorder_script).resolve()
        self.pipeline = pipeline
        self.calibration = calibration
        self.mapping_mode = mapping_mode_controller
        self.recorder = recorder_backend or SubprocessRecorderBackend()
        self.map_store = map_store
        self.coordinate_contract_hash = (
            str(coordinate_contract_hash).strip().lower()
            if coordinate_contract_hash is not None
            else None
        )
        self.finalize_timeout_s = float(finalize_timeout_s)
        self.maximum_glim_attempts = int(maximum_glim_attempts)
        self.mount_calibration = mount_calibration
        self.require_robot_authoritative = bool(require_robot_authoritative)
        self.preflight_lease_s = float(preflight_lease_s)
        self.glim_compute_profile = str(glim_compute_profile).strip()
        if self.mapping_mode is None:
            raise AcquisitionError("mapping_mode_controller is required")
        if self.recorder_script.is_symlink() or not self.recorder_script.is_file():
            raise AcquisitionError("recorder script must be a regular file")
        if not os.access(str(self.recorder_script), os.X_OK):
            raise AcquisitionError("recorder script is not executable")
        if not math.isfinite(self.finalize_timeout_s) or self.finalize_timeout_s < 5.0:
            raise AcquisitionError("finalize timeout must be at least 5 seconds")
        if self.maximum_glim_attempts < 1 or self.maximum_glim_attempts > 5:
            raise AcquisitionError("maximum_glim_attempts must be within [1, 5]")
        if self.glim_compute_profile not in {"cpu", "gpu"}:
            raise AcquisitionError("GLIM compute profile must be cpu or gpu")
        if (
            not math.isfinite(self.preflight_lease_s)
            or self.preflight_lease_s < 60.0
            or self.preflight_lease_s > 3600.0
        ):
            raise AcquisitionError("preflight lease must be within [60, 3600] seconds")
        if (self.map_store is None) != (self.coordinate_contract_hash is None):
            raise AcquisitionError(
                "map_store and coordinate_contract_hash must be configured together"
            )
        if self.coordinate_contract_hash is not None and not re.fullmatch(
            r"[0-9a-f]{64}", self.coordinate_contract_hash
        ):
            raise AcquisitionError("coordinate_contract_hash must be SHA-256")
        if self.coordinate_contract_hash is None:
            raise AcquisitionError(
                "formal acquisition requires a coordinate contract hash"
            )
        if self.mount_calibration is None:
            raise AcquisitionError(
                "formal acquisition requires a validated mount calibration"
            )
        if self.require_robot_authoritative and not bool(
            getattr(self.recorder, "robot_authoritative", False)
        ):
            raise AcquisitionError(
                "formal acquisition requires the robot-authoritative recorder"
            )
        self._calibration_binding()
        self.intake_root.mkdir(parents=True, exist_ok=True)
        self.capture_root.mkdir(parents=True, exist_ok=True)

    def _calibration_binding(self) -> Dict[str, Any]:
        mount = self.mount_calibration
        try:
            mount.validate(require_validated=True)
            raw = mount.raw
            binding = {
                "robotId": str(raw["robot_id"]).strip(),
                "sensorId": str(raw["sensor_id"]).strip(),
                "coordinateContractId": str(raw["coordinate_contract_id"]).strip(),
                "coordinateContractSha256": str(
                    raw["coordinate_contract_sha256"]
                ).strip().lower(),
                "mountCalibrationId": str(mount.calibration_id).strip(),
                "mountCalibrationSha256": str(mount.digest).strip().lower(),
                "sensorInternalCalibrationId": str(
                    self.calibration.calibration_id
                ).strip(),
                "sensorInternalCalibrationSha256": str(
                    self.calibration.sha256
                ).strip().lower(),
            }
        except (AttributeError, KeyError, TypeError, ValueError) as exc:
            raise AcquisitionError("invalid mount calibration binding: %s" % exc)
        for name in ("robotId", "sensorId", "coordinateContractId", "mountCalibrationId"):
            if not binding[name]:
                raise AcquisitionError("calibration binding has no %s" % name)
        for name in (
            "coordinateContractSha256",
            "mountCalibrationSha256",
            "sensorInternalCalibrationSha256",
        ):
            if not re.fullmatch(r"[0-9a-f]{64}", binding[name]):
                raise AcquisitionError("calibration binding %s is not SHA-256" % name)
        if binding["coordinateContractSha256"] != self.coordinate_contract_hash:
            raise AcquisitionError(
                "mount calibration uses a different coordinate contract"
            )
        return binding

    def _capture_authority(self, job: Mapping[str, Any]) -> Dict[str, Any]:
        recorder = job.get("recorder")
        if not isinstance(recorder, dict):
            raise AcquisitionError("capture has no recorder evidence")
        if recorder.get("backend") != "robot_authoritative_rsync_v1":
            if self.require_robot_authoritative:
                raise AcquisitionError("capture was not recorded authoritatively on the robot")
            return {
                "kind": "test_local_override",
                "productionEligible": True,
            }
        bag_root = Path(str(job["bagPath"]))
        seal_path = bag_root / "remote_seal.json"
        integrity_path = bag_root / "diagnostics" / "capture_integrity.json"
        try:
            seal = json.loads(seal_path.read_text(encoding="utf-8"))
            integrity = json.loads(integrity_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise AcquisitionError("robot capture diagnostics are unavailable: %s" % exc)
        if (
            not isinstance(seal, dict)
            or seal.get("schema") != "go2.robot_capture_seal.v1"
            or seal.get("sessionId") != job.get("sessionId")
            or seal.get("state") != "sealed"
            or seal.get("productionCaptureHealthy") is not True
            or not isinstance(integrity, dict)
            or integrity.get("schema") != "go2.robot_capture_bag_diagnostics.v1"
            or integrity.get("health", {}).get("passed") is not True
        ):
            raise AcquisitionError("robot capture diagnostics rejected this run")
        transfer = job.get("transfer", {}).get("receipt")
        if (
            not isinstance(transfer, dict)
            or transfer.get("schema") != "go2.capture_transfer_receipt.v1"
            or transfer.get("sealSha256") != seal.get("sealSha256")
        ):
            raise AcquisitionError("robot capture transfer receipt does not match seal")
        return {
            "kind": "robot_local_persistent",
            "productionEligible": True,
            "robotSealSha256": _sha256_file(seal_path),
            "robotDeclaredSealSha256": str(seal["sealSha256"]),
            "robotFileSetHash": str(seal["fileSetHash"]),
            "diagnosticsSha256": _sha256_file(integrity_path),
            "transport": dict(transfer),
            "topicDiagnostics": dict(integrity.get("topics", {})),
            "systemDiagnostics": dict(integrity.get("system", {})),
        }

    def run_once(self) -> Dict[str, Any]:
        if not self.state_path.exists():
            return {
                "schema": "go2.mapping_acquisition_run.v1",
                "sessionId": None,
                "action": "waiting_for_delivery_session",
                "job": None,
            }
        snapshot = _read_object(self.state_path, DELIVERY_SCHEMA)
        session_id = _identifier(snapshot.get("sessionId"), "delivery session id")
        job_path = self.intake_root / session_id / "job.json"
        if not job_path.exists():
            if snapshot.get("state") == "new":
                return self._advance_preflight(
                    snapshot,
                    self.intake_root / session_id / "preflight.json",
                )
            if snapshot.get("state") != "capturing":
                return {
                    "schema": "go2.mapping_acquisition_run.v1",
                    "sessionId": session_id,
                    "action": "waiting_for_capture_start",
                    "job": None,
                }
            try:
                job = self._start_capture(snapshot, job_path)
                return self._result("recording_started", job)
            except Exception as exc:
                now = time.time()
                failed = {
                    "schema": JOB_SCHEMA,
                    "sessionId": session_id,
                    "siteId": str(snapshot.get("siteId", "")),
                    "operator": str(snapshot.get("operator", "")),
                    "state": "failed",
                    "createdAt": now,
                    "updatedAt": now,
                    "bagPath": str(self.capture_root / session_id),
                    "history": [],
                    "mappingModeRecovery": {
                        "state": "pending",
                        "attempts": 0,
                        "nextAttemptAt": 0.0,
                        "lastError": None,
                    },
                    "failure": {
                        "stage": "starting_recorder",
                        "message": str(exc),
                        "at": now,
                    },
                }
                _atomic_json(job_path, failed)
                failed, _ = self._attempt_failed_mapping_mode_recovery(
                    failed, job_path
                )
                return self._result("failed", failed)

        job = _read_object(job_path, JOB_SCHEMA)
        self._validate_binding(job, snapshot)
        state = str(job.get("state"))
        if state in TERMINAL_JOB_STATES:
            if state == "failed" and isinstance(
                job.get("mappingModeRecovery"), dict
            ) and job["mappingModeRecovery"].get("state") == "pending":
                job, action = self._attempt_failed_mapping_mode_recovery(
                    job, job_path
                )
                return self._result(action, job)
            return self._result("idle", job)
        try:
            if state == "recording":
                job, action = self._advance_recording(job, job_path, snapshot)
            elif state == "sealing":
                job = self._seal_capture(job, job_path, snapshot)
                action = "capture_sealed_after_restart"
            elif state == "remote_stop_pending":
                job, action = self._attempt_recorder_stop(job, job_path)
            elif state == "transfer_pending":
                job, action = self._attempt_capture_transfer(job, job_path, snapshot)
            elif state == "mapping_mode_exit_pending":
                job, action = self._attempt_mapping_mode_exit(job, job_path)
            elif state == "sealed":
                job = self._prepare_glim(job, job_path)
                action = "glim_prepared"
            elif state == "glim_prepared":
                job = self._run_glim(job, job_path)
                action = "glim_completed"
            elif state == "glim_running":
                job = self._recover_interrupted_glim(job, job_path)
                action = "interrupted_glim_recovered"
            elif state == "glim_complete":
                if job.get("referenceRouteRequired") is True:
                    job = self._register_reference_route(job, job_path)
                    action = "reference_route_registered"
                else:
                    job = self._create_build(job, job_path)
                    action = "review_build_created"
            elif state == "reference_route_ready":
                job = self._create_build(job, job_path)
                action = "review_build_created"
            elif state == "review_build_ready":
                job = self._produce_review_artifacts(job, job_path)
                action = "review_artifacts_created"
            elif state == "building_review_artifacts":
                job = self._recover_review_artifacts(job, job_path)
                action = "review_artifact_interruption_recovered"
            elif state == "review_artifacts_ready":
                job = self._extract_stability(job, job_path)
                action = "stability_observations_created"
            elif state == "extracting_stability":
                job = self._recover_stability(job, job_path)
                action = "stability_extraction_interruption_recovered"
            elif state == "stability_observations_ready":
                job = self._generate_review_tasks(job, job_path)
                action = "review_tasks_created"
            elif state == "review_tasks_ready":
                if self.map_store is None:
                    action = "awaiting_review_publication_service"
                else:
                    job = self._publish_review_version(job, job_path)
                    action = "review_version_published"
            else:
                raise AcquisitionError("unsupported intake state: %s" % state)
            return self._result(action, job)
        except Exception as exc:
            failed = self._fail(job, job_path, state, exc)
            if state in {"recording", "sealing", "remote_stop_pending", "transfer_pending"}:
                failed["mappingModeRecovery"] = {
                    "state": "pending",
                    "attempts": 0,
                    "nextAttemptAt": 0.0,
                    "lastError": None,
                }
                _atomic_json(job_path, failed)
                failed, _ = self._attempt_failed_mapping_mode_recovery(
                    failed, job_path
                )
            return self._result("failed", failed)

    def _result(self, action: str, job: Dict[str, Any]) -> Dict[str, Any]:
        session_id = str(job.get("sessionId", "")).strip()
        if session_id:
            event_path = self.intake_root / session_id / "logs" / "events.jsonl"
            event_path.parent.mkdir(parents=True, exist_ok=True)
            event = {
                "schema": "go2.mapping_acquisition_event.v1",
                "occurredAt": time.time(),
                "monotonicTime": time.monotonic(),
                "sessionId": session_id,
                "action": action,
                "state": job.get("state"),
                "deliveryState": job.get("deliveryState"),
                "mappingSessionId": job.get("mappingSessionId"),
                "reviewBuildId": job.get("reviewBuildId"),
                "failure": job.get("failure"),
                "recorder": job.get("recorder"),
            }
            with event_path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(event, ensure_ascii=False, sort_keys=True) + "\n")
                stream.flush()
                os.fsync(stream.fileno())
            if action not in {
                "recording_continues",
                "robot_capture_stop_waiting",
                "capture_transfer_waiting",
                "mapping_mode_exit_waiting",
            }:
                try:
                    self._write_diagnostic_bundle(job)
                except Exception as exc:
                    with event_path.open("a", encoding="utf-8") as stream:
                        stream.write(
                            json.dumps(
                                {
                                    "schema": "go2.mapping_acquisition_event.v1",
                                    "occurredAt": time.time(),
                                    "monotonicTime": time.monotonic(),
                                    "sessionId": session_id,
                                    "action": "diagnostic_bundle_failed",
                                    "state": job.get("state"),
                                    "error": str(exc),
                                },
                                ensure_ascii=False,
                                sort_keys=True,
                            )
                            + "\n"
                        )
                        stream.flush()
                        os.fsync(stream.fileno())
        return {
            "schema": "go2.mapping_acquisition_run.v1",
            "sessionId": job.get("sessionId"),
            "action": action,
            "job": job,
        }

    def _write_diagnostic_bundle(self, job: Mapping[str, Any]) -> None:
        session_id = _identifier(job.get("sessionId"), "diagnostic session id")
        intake_session = self.intake_root / session_id
        candidates: Dict[str, Path] = {}

        def add_tree(label: str, root: Path, *, diagnostic_only: bool = False) -> None:
            root = Path(root)
            if root.is_symlink() or not root.is_dir():
                return
            for path in sorted(root.rglob("*")):
                if path.is_symlink():
                    continue
                if not path.is_file():
                    continue
                relative = path.relative_to(root)
                if path.name.startswith("diagnostic_bundle"):
                    continue
                if diagnostic_only:
                    allowed = (
                        "diagnostics" in relative.parts
                        or path.suffix.lower() in {".json", ".jsonl", ".log", ".txt", ".yaml"}
                    )
                else:
                    allowed = path.suffix.lower() in {
                        ".json",
                        ".jsonl",
                        ".log",
                        ".txt",
                        ".yaml",
                    }
                if allowed:
                    candidates["%s/%s" % (label, relative.as_posix())] = path

        add_tree("intake", intake_session)
        bag_path = Path(str(job.get("bagPath", "")))
        if bag_path.is_dir():
            add_tree("robot_capture", bag_path, diagnostic_only=True)
        pipeline_root = getattr(self.pipeline, "root", None)
        mapping_session_id = str(job.get("mappingSessionId", "")).strip()
        review_build_id = str(job.get("reviewBuildId", "")).strip()
        if pipeline_root is not None and mapping_session_id:
            add_tree(
                "glim_session",
                Path(pipeline_root) / "sessions" / mapping_session_id,
            )
        if pipeline_root is not None and review_build_id:
            add_tree(
                "map_build",
                Path(pipeline_root) / "builds" / review_build_id,
            )
        records = [
            {
                "archivePath": name,
                "sourcePath": str(path),
                "size": path.stat().st_size,
                "sha256": _sha256_file(path),
            }
            for name, path in sorted(candidates.items())
        ]
        manifest = {
            "schema": "go2.field_diagnostic_bundle.v1",
            "sessionId": session_id,
            "createdAt": time.time(),
            "state": job.get("state"),
            "mappingSessionId": job.get("mappingSessionId"),
            "reviewBuildId": job.get("reviewBuildId"),
            "reviewVersionId": job.get("reviewVersionId"),
            "failure": job.get("failure"),
            "files": records,
        }
        manifest["fileSetHash"] = _sha256({"files": records})
        manifest_path = intake_session / "diagnostic_bundle_manifest.json"
        _atomic_json(manifest_path, manifest)
        archive_path = intake_session / "diagnostic_bundle.tar.gz"
        temporary_path = intake_session / ".diagnostic_bundle.tar.gz.tmp"
        if temporary_path.exists():
            temporary_path.unlink()
        with tarfile.open(temporary_path, "w:gz") as archive:
            archive.add(
                str(manifest_path),
                arcname="diagnostic_bundle_manifest.json",
                recursive=False,
            )
            for name, path in sorted(candidates.items()):
                archive.add(str(path), arcname=name, recursive=False)
        os.replace(str(temporary_path), str(archive_path))

    @staticmethod
    def _preparation_request(snapshot: Mapping[str, Any]) -> Optional[Dict[str, Any]]:
        context = snapshot.get("context")
        request = context.get("capturePreparation") if isinstance(context, dict) else None
        if request is None:
            return None
        if (
            not isinstance(request, dict)
            or request.get("schema") != PREPARATION_REQUEST_SCHEMA
        ):
            raise AcquisitionError("capture preparation request is invalid")
        _identifier(request.get("requestId"), "capture preparation request id")
        return dict(request)

    def _advance_preflight(
        self,
        snapshot: Dict[str, Any],
        preflight_path: Path,
    ) -> Dict[str, Any]:
        request = self._preparation_request(snapshot)
        if request is None:
            return {
                "schema": "go2.mapping_acquisition_run.v1",
                "sessionId": snapshot.get("sessionId"),
                "action": "waiting_for_capture_preparation",
                "job": None,
            }
        session_id = str(snapshot["sessionId"])
        request_id = str(request["requestId"])
        current = None
        if preflight_path.exists():
            current = _read_object(preflight_path, PREFLIGHT_SCHEMA)
            if str(current.get("sessionId")) != session_id:
                raise AcquisitionError("mapping preflight belongs to another session")
            if str(current.get("requestId")) != request_id:
                current = None
        if current is not None and current.get("state") == "ready":
            ready_at = float(current.get("readyAt", 0.0))
            if time.time() - ready_at <= self.preflight_lease_s:
                return self._result("capture_source_ready", current)
            try:
                current["exit"] = self.mapping_mode.exit()
                current["state"] = "expired"
                current["expiredAt"] = time.time()
                current["message"] = "capture preparation expired before recording started"
            except Exception as exc:
                current["state"] = "failed"
                current["failure"] = {
                    "stage": "expiring_mapping_mode",
                    "message": str(exc),
                    "at": time.time(),
                }
            current["updatedAt"] = time.time()
            _atomic_json(preflight_path, current)
            return self._result("capture_preparation_expired", current)
        if current is not None and current.get("state") in {"failed", "expired"}:
            return self._result("capture_preparation_%s" % current["state"], current)

        now = time.time()
        preflight = {
            "schema": PREFLIGHT_SCHEMA,
            "sessionId": session_id,
            "requestId": request_id,
            "state": "entering",
            "createdAt": (
                float(current.get("createdAt", now))
                if isinstance(current, dict)
                else now
            ),
            "updatedAt": now,
            "readyAt": None,
            "source": None,
            "failure": None,
        }
        _atomic_json(preflight_path, preflight)
        try:
            source = validate_mapping_source_readiness(self.mapping_mode.enter())
            preflight["state"] = "ready"
            preflight["source"] = source
            preflight["readyAt"] = time.time()
            preflight["updatedAt"] = preflight["readyAt"]
            _atomic_json(preflight_path, preflight)
            return self._result("capture_source_ready", preflight)
        except Exception as exc:
            recovery = None
            recovery_error = None
            try:
                recovery = self.mapping_mode.exit()
            except Exception as recovery_exc:
                recovery_error = str(recovery_exc)
            preflight["state"] = "failed"
            preflight["failure"] = {
                "stage": "entering_mapping_mode",
                "message": str(exc),
                "at": time.time(),
            }
            preflight["recovery"] = {
                "restored": recovery is not None,
                "receipt": recovery,
                "error": recovery_error,
            }
            preflight["updatedAt"] = time.time()
            _atomic_json(preflight_path, preflight)
            return self._result("capture_preparation_failed", preflight)

    def _require_ready_preflight(self, snapshot: Mapping[str, Any]) -> Dict[str, Any]:
        request = self._preparation_request(snapshot)
        if request is None:
            raise AcquisitionError("capture was started without device preparation")
        session_id = str(snapshot["sessionId"])
        preflight_path = self.intake_root / session_id / "preflight.json"
        preflight = _read_object(preflight_path, PREFLIGHT_SCHEMA)
        if (
            preflight.get("state") != "ready"
            or str(preflight.get("sessionId")) != session_id
            or str(preflight.get("requestId")) != str(request["requestId"])
        ):
            raise AcquisitionError("capture source preflight is not ready for this session")
        if time.time() - float(preflight.get("readyAt", 0.0)) > self.preflight_lease_s:
            raise AcquisitionError("capture source preflight expired before start")
        # The service may have failed after the UI turned green. Re-entering is
        # idempotent and re-proves the exact topic types immediately before bag.
        preflight["source"] = validate_mapping_source_readiness(
            self.mapping_mode.enter()
        )
        preflight["lastVerifiedAt"] = time.time()
        preflight["updatedAt"] = preflight["lastVerifiedAt"]
        _atomic_json(preflight_path, preflight)
        return preflight

    def _start_capture(self, snapshot: Dict[str, Any], job_path: Path) -> Dict[str, Any]:
        site_id = str(snapshot.get("siteId", "")).strip()
        operator = str(snapshot.get("operator", "")).strip()
        if not site_id or not operator:
            raise AcquisitionError("started delivery session has no site or operator")
        session_id = str(snapshot["sessionId"])
        preflight = self._require_ready_preflight(snapshot)
        job_path.parent.mkdir(parents=True, exist_ok=True)
        bag_path = self.capture_root / session_id
        if bag_path.exists() or bag_path.is_symlink():
            raise AcquisitionError("capture destination already exists")
        command = [str(self.recorder_script), str(bag_path)]
        process = self.recorder.start(
            command,
            cwd=job_path.parent,
            log_path=job_path.parent / "logs" / "rosbag_record.log",
        )
        try:
            recorder_deadline = time.monotonic() + 10.0
            while time.monotonic() < recorder_deadline:
                if bag_path.is_dir() and not bag_path.is_symlink():
                    break
                if not self.recorder.running(process):
                    raise AcquisitionError(
                        "rosbag recorder exited during initialization"
                    )
                time.sleep(0.1)
            else:
                raise AcquisitionError(
                    "rosbag recorder did not initialize its output"
                )
        except Exception:
            if self.recorder.running(process):
                self.recorder.stop(process, timeout_s=self.finalize_timeout_s)
            raise
        now = time.time()
        job = {
            "schema": JOB_SCHEMA,
            "sessionId": session_id,
            "siteId": site_id,
            "operator": operator,
            "state": "recording",
            "createdAt": now,
            "updatedAt": now,
            "bagPath": str(bag_path),
            "recorder": dict(process),
            "capturePreflight": {
                "path": str(self.intake_root / session_id / "preflight.json"),
                "requestId": preflight["requestId"],
                "readyAt": preflight["readyAt"],
                "lastVerifiedAt": preflight["lastVerifiedAt"],
            },
            "deliveryState": "capturing",
            "captureManifest": None,
            "mappingAttempt": 0,
            "mappingSessionId": None,
            "reviewBuildAttempt": 0,
            "reviewBuildId": None,
            "reviewArtifacts": None,
            "referenceRouteRequired": False,
            "referenceRoute": None,
            "history": [],
            "failure": None,
        }
        _atomic_json(job_path, job)
        return job

    @staticmethod
    def _validate_binding(job: Mapping[str, Any], snapshot: Mapping[str, Any]) -> None:
        for key in ("sessionId", "siteId", "operator"):
            if str(job.get(key, "")) != str(snapshot.get(key, "")):
                raise AcquisitionError("mapping intake belongs to another delivery %s" % key)

    def _advance_recording(
        self,
        job: Dict[str, Any],
        job_path: Path,
        snapshot: Dict[str, Any],
    ) -> tuple[Dict[str, Any], str]:
        delivery_state = str(snapshot.get("state", ""))
        job["deliveryState"] = delivery_state
        job["updatedAt"] = time.time()
        process = job.get("recorder")
        if not isinstance(process, dict):
            raise AcquisitionError("recording job has no process identity")
        running = self.recorder.running(process)
        if delivery_state in ACTIVE_DELIVERY_STATES:
            if not running:
                if process.get("backend") == "robot_authoritative_rsync_v1":
                    job["state"] = "remote_stop_pending"
                    job["remoteStop"] = {
                        "attempts": 0,
                        "nextAttemptAt": 0.0,
                        "lastError": "robot recorder reached a terminal state early",
                    }
                    job["remoteStopRequestedAt"] = time.time()
                    _atomic_json(job_path, job)
                    return job, "robot_recorder_terminal_detected"
                raise AcquisitionError("rosbag recorder exited before capture was sealed")
            _atomic_json(job_path, job)
            return job, "recording_continues"
        if delivery_state != "ready_to_build":
            raise AcquisitionError("delivery left the supported capture state")

        job["state"] = "remote_stop_pending"
        job["remoteStop"] = {
            "attempts": 0,
            "nextAttemptAt": 0.0,
            "lastError": None,
        }
        job["remoteStopRequestedAt"] = time.time()
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job, "robot_capture_stop_requested"

    def _attempt_recorder_stop(
        self,
        job: Dict[str, Any],
        job_path: Path,
    ) -> tuple[Dict[str, Any], str]:
        retry = job.get("remoteStop")
        if not isinstance(retry, dict):
            retry = {"attempts": 0, "nextAttemptAt": 0.0, "lastError": None}
        now = time.time()
        if now < float(retry.get("nextAttemptAt", 0.0)):
            return job, "robot_capture_stop_waiting"
        attempts = int(retry.get("attempts", 0)) + 1
        process = job.get("recorder")
        if not isinstance(process, dict):
            raise AcquisitionError("recording job has no process identity")
        try:
            return_code = self.recorder.stop(
                process,
                timeout_s=max(self.finalize_timeout_s, 900.0),
            )
            job["recorderReturnCode"] = int(return_code)
            if int(return_code) not in {0, 130, -int(signal.SIGINT)}:
                raise AcquisitionError("rosbag recorder exited with %d" % return_code)
            job["remoteStop"] = {
                "attempts": attempts,
                "completedAt": time.time(),
                "lastError": None,
            }
            job["state"] = "transfer_pending"
            job["transfer"] = {
                "attempts": 0,
                "nextAttemptAt": 0.0,
                "lastError": None,
            }
            action = "robot_capture_stopped"
        except Exception as exc:
            delay_s = min(30.0, float(2 ** min(attempts - 1, 5)))
            job["remoteStop"] = {
                "attempts": attempts,
                "lastAttemptAt": time.time(),
                "nextAttemptAt": time.time() + delay_s,
                "lastError": str(exc),
            }
            action = "robot_capture_stop_retrying"
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job, action

    def _attempt_capture_transfer(
        self,
        job: Dict[str, Any],
        job_path: Path,
        snapshot: Dict[str, Any],
    ) -> tuple[Dict[str, Any], str]:
        retry = job.get("transfer")
        if not isinstance(retry, dict):
            retry = {"attempts": 0, "nextAttemptAt": 0.0, "lastError": None}
        now = time.time()
        if now < float(retry.get("nextAttemptAt", 0.0)):
            return job, "capture_transfer_waiting"
        attempts = int(retry.get("attempts", 0)) + 1
        process = job.get("recorder")
        if not isinstance(process, dict):
            raise AcquisitionError("recording job has no process identity")
        try:
            receipt = self.recorder.fetch(process, Path(job["bagPath"]))
        except Exception as exc:
            delay_s = min(60.0, float(2 ** min(attempts - 1, 6)))
            job["transfer"] = {
                "attempts": attempts,
                "lastAttemptAt": time.time(),
                "nextAttemptAt": time.time() + delay_s,
                "lastError": str(exc),
            }
            job["updatedAt"] = time.time()
            _atomic_json(job_path, job)
            return job, "capture_transfer_retrying"
        job["transfer"] = {
            "attempts": attempts,
            "completedAt": time.time(),
            "receipt": receipt,
            "lastError": None,
        }
        job["state"] = "sealing"
        job["sealStartedAt"] = time.time()
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        sealed = self._seal_capture(job, job_path, snapshot)
        return sealed, "capture_transferred_and_sealed"

    def _seal_capture(
        self,
        job: Dict[str, Any],
        job_path: Path,
        snapshot: Dict[str, Any],
    ) -> Dict[str, Any]:
        coverage = snapshot.get("coverage")
        persistence = snapshot.get("persistence")
        if not isinstance(coverage, dict) or not isinstance(persistence, dict):
            raise AcquisitionError("delivery state has no exact coverage evidence")
        summary = coverage.get("summary")
        if not isinstance(summary, dict):
            raise AcquisitionError("delivery coverage summary is missing")
        if any(int(summary.get(name, -1)) != 0 for name in ("missingCells", "weakCells", "reviewCells")):
            raise AcquisitionError("incomplete coverage cannot be sealed")

        bag = BagIdentity.inspect(
            Path(job["bagPath"]),
            pass_topic="/mapping/acquisition_pass",
        )
        session_evidence = {
            "sessionId": snapshot["sessionId"],
            "siteId": snapshot["siteId"],
            "operator": snapshot["operator"],
            "startedAt": snapshot.get("startedAt"),
            "target": coverage.get("target"),
            "coverageSummary": summary,
            "coverageStateSha256": _sha256(persistence.get("coverage")),
        }
        context = snapshot.get("context")
        if isinstance(context, dict) and context.get("referenceRouteSource") == "field_trace":
            discovery = context.get("routeDiscovery")
            if (
                not isinstance(discovery, dict)
                or discovery.get("state") != "completed"
                or not isinstance(discovery.get("samples"), list)
                or len(discovery["samples"]) < 2
            ):
                raise AcquisitionError("completed field route has no timestamped trace")
            reference_trace = {
                "schema": "go2.reference_route_trace.v1",
                "source": "field_trace",
                "frame": "odom",
                "corridorMarginM": float(discovery.get("marginM", 6.0)),
                "samples": [dict(sample) for sample in discovery["samples"]],
            }
            session_evidence["referenceRoute"] = reference_trace
        manifest = {
            "schema": CAPTURE_SCHEMA,
            "captureClass": CAPTURE_CLASS,
            "productionMapEligible": True,
            "sealedAt": time.time(),
            "sessionEvidence": session_evidence,
            "sessionEvidenceSha256": _sha256(session_evidence),
            "bag": bag.to_dict(),
            "calibrationBinding": self._calibration_binding(),
            "captureAuthority": self._capture_authority(job),
            "referenceRoute": {
                "required": "referenceRoute" in session_evidence,
                "present": "referenceRoute" in session_evidence,
            },
        }
        manifest["manifestSha256"] = _sha256(manifest)
        manifest_path = job_path.parent / "capture-manifest.json"
        _atomic_json(manifest_path, manifest)
        self._seal_tree(Path(job["bagPath"]))
        verified = BagIdentity.inspect(
            Path(job["bagPath"]),
            pass_topic="/mapping/acquisition_pass",
        )
        if verified.file_set_hash != bag.file_set_hash:
            raise AcquisitionError("capture changed while it was being sealed")
        job["state"] = "mapping_mode_exit_pending"
        job["captureManifest"] = str(manifest_path)
        job["captureManifestSha256"] = manifest["manifestSha256"]
        job["referenceRouteRequired"] = "referenceRoute" in session_evidence
        job["referenceRoute"] = None
        job["bagIdentity"] = verified.to_dict()
        job["sealedAt"] = manifest["sealedAt"]
        job["updatedAt"] = time.time()
        job["recorder"] = None
        _atomic_json(job_path, job)
        return job

    def _attempt_mapping_mode_exit(
        self,
        job: Dict[str, Any],
        job_path: Path,
    ) -> tuple[Dict[str, Any], str]:
        retry = job.get("mappingModeExit")
        if not isinstance(retry, dict):
            retry = {"attempts": 0, "nextAttemptAt": 0.0, "lastError": None}
        now = time.time()
        if now < float(retry.get("nextAttemptAt", 0.0)):
            return job, "mapping_mode_exit_waiting"
        attempts = int(retry.get("attempts", 0)) + 1
        try:
            receipt = self.mapping_mode.exit()
            job["state"] = "sealed"
            job["mappingModeExit"] = {
                "attempts": attempts,
                "completedAt": time.time(),
                "receipt": receipt,
                "lastError": None,
            }
            job["updatedAt"] = time.time()
            _atomic_json(job_path, job)
            return job, "mapping_mode_exited"
        except Exception as exc:
            delay_s = min(30.0, float(2 ** min(attempts - 1, 5)))
            job["mappingModeExit"] = {
                "attempts": attempts,
                "nextAttemptAt": time.time() + delay_s,
                "lastError": str(exc),
                "lastAttemptAt": time.time(),
            }
            job["updatedAt"] = time.time()
            _atomic_json(job_path, job)
            return job, "mapping_mode_exit_retrying"

    def _attempt_failed_mapping_mode_recovery(
        self,
        job: Dict[str, Any],
        job_path: Path,
    ) -> tuple[Dict[str, Any], str]:
        recovery = job.get("mappingModeRecovery")
        if not isinstance(recovery, dict) or recovery.get("state") != "pending":
            return job, "failed"
        now = time.time()
        if now < float(recovery.get("nextAttemptAt", 0.0)):
            return job, "failed_mapping_mode_recovery_waiting"
        attempts = int(recovery.get("attempts", 0)) + 1
        try:
            receipt = self.mapping_mode.exit()
            job["mappingModeRecovery"] = {
                "state": "completed",
                "attempts": attempts,
                "completedAt": time.time(),
                "receipt": receipt,
                "lastError": None,
            }
            action = "failed_mapping_mode_restored"
        except Exception as exc:
            job["mappingModeRecovery"] = {
                "state": "pending",
                "attempts": attempts,
                "lastAttemptAt": time.time(),
                "nextAttemptAt": time.time()
                + min(30.0, float(2 ** min(attempts - 1, 5))),
                "lastError": str(exc),
            }
            action = "failed_mapping_mode_recovery_retrying"
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job, action

    def _register_reference_route(
        self,
        job: Dict[str, Any],
        job_path: Path,
    ) -> Dict[str, Any]:
        if self.mount_calibration is None:
            raise AcquisitionError(
                "field reference route requires a validated mount calibration"
            )
        manifest = _read_object(Path(job["captureManifest"]), CAPTURE_SCHEMA)
        evidence = manifest.get("sessionEvidence")
        trace = evidence.get("referenceRoute") if isinstance(evidence, dict) else None
        if not isinstance(trace, dict):
            raise AcquisitionError("sealed capture has no field reference route")
        registered = self.pipeline.register_reference_route(
            str(job["mappingSessionId"]),
            trace=trace,
            mount_calibration=self.mount_calibration,
            capture_manifest_sha256=str(job["captureManifestSha256"]),
        )
        job["state"] = "reference_route_ready"
        job["referenceRoute"] = registered
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    @staticmethod
    def _seal_tree(root: Path) -> None:
        if root.is_symlink() or not root.is_dir():
            raise AcquisitionError("capture root must be a regular directory")
        paths = sorted(root.rglob("*"), key=lambda item: len(item.parts), reverse=True)
        for path in paths:
            if path.is_symlink():
                raise AcquisitionError("capture contains a symlink")
            if path.is_file():
                path.chmod(0o444)
            elif path.is_dir():
                path.chmod(0o555)
            else:
                raise AcquisitionError("capture contains a special file")
        root.chmod(0o555)

    def _prepare_glim(self, job: Dict[str, Any], job_path: Path) -> Dict[str, Any]:
        attempt = int(job.get("mappingAttempt", 0)) + 1
        if attempt > self.maximum_glim_attempts:
            raise AcquisitionError("GLIM exceeded the maximum automatic attempts")
        mapping_session_id = _mapping_attempt_id(str(job["sessionId"]), attempt)
        prepared = self.pipeline.prepare_session(
            session_id=mapping_session_id,
            site_id=str(job["siteId"]),
            operator=str(job["operator"]),
            bag_path=Path(job["bagPath"]),
            calibration=self.calibration,
            compute_profile=self.glim_compute_profile,
            capture_manifest_path=Path(str(job["captureManifest"])),
            capture_manifest_sha256=str(job["captureManifestSha256"]),
        )
        job["state"] = "glim_prepared"
        job["mappingAttempt"] = attempt
        job["mappingSessionId"] = mapping_session_id
        job["mappingSessionState"] = prepared.get("state")
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    def _run_glim(self, job: Dict[str, Any], job_path: Path) -> Dict[str, Any]:
        session_id = str(job["mappingSessionId"])
        job["state"] = "glim_running"
        job["mappingStartedAt"] = time.time()
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        completed = self.pipeline.run_session(session_id)
        if completed.get("state") != "complete":
            raise AcquisitionError("GLIM did not produce a complete session")
        job["state"] = "glim_complete"
        job["mappingSessionState"] = "complete"
        job["mappingQuality"] = completed.get("quality")
        job["mappingCompletedAt"] = time.time()
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    def _recover_interrupted_glim(
        self,
        job: Dict[str, Any],
        job_path: Path,
    ) -> Dict[str, Any]:
        session_id = str(job["mappingSessionId"])
        status = self.pipeline.session_status(session_id)
        if status.get("state") == "complete":
            job["state"] = "glim_complete"
            job["mappingSessionState"] = "complete"
            job["mappingQuality"] = status.get("quality")
        elif status.get("state") == "running":
            self.pipeline.abandon_interrupted_session(
                session_id,
                reason="mapping acquisition worker restarted during GLIM",
            )
            history = list(job.get("history", []))
            history.append(
                {
                    "at": time.time(),
                    "action": "glim_attempt_interrupted",
                    "mappingSessionId": session_id,
                }
            )
            job["history"] = history
            job["state"] = "sealed"
            job["mappingSessionState"] = "interrupted"
            job["mappingSessionId"] = None
        else:
            raise AcquisitionError(
                "cannot recover GLIM session in state %s" % status.get("state")
            )
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    def _create_build(self, job: Dict[str, Any], job_path: Path) -> Dict[str, Any]:
        attempt = int(job.get("reviewBuildAttempt", 0)) + 1
        build_id = _build_attempt_id(str(job["sessionId"]), attempt)
        build = self.pipeline.create_build(
            build_id=build_id,
            site_id=str(job["siteId"]),
            session_ids=[str(job["mappingSessionId"])],
            reference_route_path=(
                Path(str(job["referenceRoute"]["path"]))
                if isinstance(job.get("referenceRoute"), dict)
                else None
            ),
        )
        if build.get("state") != "dump_selected":
            raise AcquisitionError("single-capture build unexpectedly requires merge review")
        job["state"] = "review_build_ready"
        job["reviewBuildAttempt"] = attempt
        job["reviewBuildId"] = build_id
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    def _produce_review_artifacts(
        self,
        job: Dict[str, Any],
        job_path: Path,
    ) -> Dict[str, Any]:
        job["state"] = "building_review_artifacts"
        job["reviewBuildStartedAt"] = time.time()
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        try:
            build = self.pipeline.produce_review_artifacts(str(job["reviewBuildId"]))
        except Exception:
            # A geometry rejection is a terminal production decision, but its
            # fixed-view diagnostics are still valuable evidence for the field
            # and mapping teams. Preserve their paths on the intake job before
            # the common failure handler seals the error.
            rejected = self.pipeline.build_status(str(job["reviewBuildId"]))
            if rejected.get("state") == "map_quality_failed":
                job["reviewArtifacts"] = dict(rejected.get("artifacts", {}))
                job["mapQuality"] = rejected.get("mapQuality")
                job["updatedAt"] = time.time()
                _atomic_json(job_path, job)
            raise
        if build.get("state") != "review_artifacts_ready":
            raise AcquisitionError("review geometry was not produced")
        job["state"] = "review_artifacts_ready"
        job["reviewArtifacts"] = dict(build.get("artifacts", {}))
        job["mapQuality"] = build.get("mapQuality")
        job["reviewBuildCompletedAt"] = time.time()
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    def _recover_review_artifacts(
        self,
        job: Dict[str, Any],
        job_path: Path,
    ) -> Dict[str, Any]:
        build = self.pipeline.build_status(str(job["reviewBuildId"]))
        if build.get("state") == "review_artifacts_ready":
            job["state"] = "review_artifacts_ready"
            job["reviewArtifacts"] = dict(build.get("artifacts", {}))
            job["mapQuality"] = build.get("mapQuality")
        elif build.get("state") in {"exporting", "artifact_export_failed"}:
            history = list(job.get("history", []))
            history.append(
                {
                    "at": time.time(),
                    "action": "review_artifact_attempt_interrupted",
                    "reviewBuildId": job["reviewBuildId"],
                }
            )
            job["history"] = history
            job["state"] = "glim_complete"
            job["reviewBuildId"] = None
        elif build.get("state") == "map_quality_failed":
            job["reviewArtifacts"] = dict(build.get("artifacts", {}))
            job["mapQuality"] = build.get("mapQuality")
            job["updatedAt"] = time.time()
            _atomic_json(job_path, job)
            codes = (build.get("mapQuality") or {}).get("failureCodes", [])
            raise AcquisitionError(
                "map geometry quality gate rejected the GLIM export: %s"
                % ",".join(str(value) for value in codes)
            )
        else:
            raise AcquisitionError(
                "cannot recover review build in state %s" % build.get("state")
            )
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    def _extract_stability(
        self,
        job: Dict[str, Any],
        job_path: Path,
    ) -> Dict[str, Any]:
        job["state"] = "extracting_stability"
        job["stabilityStartedAt"] = time.time()
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        build = self.pipeline.extract_stability_observations(
            str(job["reviewBuildId"])
        )
        if build.get("state") != "stability_observations_ready":
            raise AcquisitionError("cross-pass observations were not produced")
        job["state"] = "stability_observations_ready"
        job["stabilityObservations"] = build.get("artifacts", {}).get(
            "stabilityObservations"
        )
        job["stabilitySummary"] = build.get("stabilityObservation")
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    def _recover_stability(
        self,
        job: Dict[str, Any],
        job_path: Path,
    ) -> Dict[str, Any]:
        build = self.pipeline.recover_interrupted_stability_extraction(
            str(job["reviewBuildId"])
        )
        if build.get("state") == "stability_observations_ready":
            job["state"] = "stability_observations_ready"
            job["stabilityObservations"] = build.get("artifacts", {}).get(
                "stabilityObservations"
            )
            job["stabilitySummary"] = build.get("stabilityObservation")
        elif build.get("state") == "review_artifacts_ready":
            job["state"] = "review_artifacts_ready"
        else:
            raise AcquisitionError("interrupted stability extraction is not recoverable")
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    def _generate_review_tasks(
        self,
        job: Dict[str, Any],
        job_path: Path,
    ) -> Dict[str, Any]:
        observations = job.get("stabilityObservations")
        if not isinstance(observations, str) or not observations:
            raise AcquisitionError("stability observation artifact is missing")
        build = self.pipeline.generate_review_tasks(
            str(job["reviewBuildId"]),
            observations_path=Path(observations),
        )
        if build.get("state") != "review_tasks_ready":
            raise AcquisitionError("field review tasks were not produced")
        job["state"] = "review_tasks_ready"
        job["reviewArtifacts"] = dict(build.get("artifacts", {}))
        job["reviewTaskSummary"] = build.get("stability")
        job["reviewTasksCompletedAt"] = time.time()
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    def _publish_review_version(
        self,
        job: Dict[str, Any],
        job_path: Path,
    ) -> Dict[str, Any]:
        version_id = "review-" + hashlib.sha256(
            str(job["reviewBuildId"]).encode("utf-8")
        ).hexdigest()[:24]
        manifest = self.pipeline.publish_review_version(
            build_id=str(job["reviewBuildId"]),
            map_store=self.map_store,
            created_by=str(job["operator"]),
            coordinate_contract_hash=str(self.coordinate_contract_hash),
            # GLIM uses the LiDAR/internal-IMU transform. The body mount is a
            # separate release/activation gate and must not be falsely folded
            # into this mapping-input identity.
            calibration_bundle_hash=self.calibration.sha256,
            version_id=version_id,
        )
        if manifest.get("purpose") != "review":
            raise AcquisitionError("mapping pipeline did not publish a review map")
        job["state"] = "review_version_published"
        job["reviewVersionId"] = manifest.get("versionId")
        job["reviewManifestHash"] = manifest.get("manifestHash")
        job["reviewVersionPublishedAt"] = time.time()
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    @staticmethod
    def _fail(
        job: Dict[str, Any],
        job_path: Path,
        stage: str,
        error: Exception,
    ) -> Dict[str, Any]:
        job["state"] = "failed"
        job["failure"] = {
            "stage": stage,
            "message": str(error),
            "at": time.time(),
        }
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job
