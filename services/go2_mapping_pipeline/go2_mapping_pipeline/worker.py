"""Durable background progression for evidence-bound release jobs."""

from __future__ import annotations

import fcntl
import hashlib
import json
import os
import time
from pathlib import Path
from typing import Any, Dict, Mapping, Optional

from .release import (
    ReleaseError,
    ReleasePipeline,
    _atomic_json,
    _identifier,
    _read_json,
)


VALIDATION_REQUEST_SCHEMA = "go2.validation_run_request.v1"


def _inside(root: Path, candidate: Path, *, directory: bool) -> Path:
    root = Path(root).resolve()
    candidate = Path(candidate).resolve()
    try:
        candidate.relative_to(root)
    except ValueError as exc:
        raise ReleaseError("validation input is outside the configured root") from exc
    if candidate.is_symlink() or (not candidate.is_dir() if directory else not candidate.is_file()):
        raise ReleaseError("validation input is unavailable: %s" % candidate)
    if directory:
        for child in candidate.rglob("*"):
            if child.is_symlink():
                raise ReleaseError("validation dataset contains a symlink: %s" % child)
    return candidate


def _trace_inside(dataset: Path, path: Path) -> Path:
    path = _inside(dataset, path, directory=False)
    if path.parent == dataset or dataset in path.parents:
        return path
    raise ReleaseError("validation trace must be sealed inside the replay dataset")


class ReleaseWorker:
    """Advance jobs automatically, while leaving final activation explicit."""

    def __init__(
        self,
        pipeline: ReleasePipeline,
        *,
        validation_input_root: Optional[Path] = None,
    ):
        self.pipeline = pipeline
        self.validation_input_root = (
            Path(validation_input_root).resolve()
            if validation_input_root is not None
            else None
        )
        if self.validation_input_root is not None and (
            self.validation_input_root.is_symlink()
            or not self.validation_input_root.is_dir()
        ):
            raise ReleaseError("validation_input_root must be a regular directory")
        self.lock_path = self.pipeline.root / "release-worker.lock"

    def submit_validation(
        self,
        job_id: str,
        *,
        run_id: str,
        replay_dataset: Path,
        localization_trace: Path,
        route_trace: Path,
        safety_trace: Path,
        submitted_by: str,
    ) -> Dict[str, Any]:
        if self.validation_input_root is None:
            raise ReleaseError("validation input root is not configured")
        job = self.pipeline.status(job_id)
        if job.get("state") != "localization_map_ready":
            raise ReleaseError("localization candidate is not ready for a replay request")
        if not str(submitted_by).strip():
            raise ReleaseError("validation request requires submitted_by")
        run_id = _identifier(run_id, "validation run id")
        dataset = _inside(self.validation_input_root, replay_dataset, directory=True)
        traces = {
            "localizationTrace": _trace_inside(dataset, localization_trace),
            "routeTrace": _trace_inside(dataset, route_trace),
            "safetyTrace": _trace_inside(dataset, safety_trace),
        }
        job_root = self.pipeline.jobs_root / job["jobId"]
        request_path = job_root / "validation_request.json"
        if request_path.exists():
            existing = _read_json(request_path, VALIDATION_REQUEST_SCHEMA)
            if existing.get("state") in {"queued", "running"}:
                raise ReleaseError("a validation request is already queued")
            raise ReleaseError("validation request must be archived before submitting another")
        request = {
            "schema": VALIDATION_REQUEST_SCHEMA,
            "jobId": job["jobId"],
            "runId": run_id,
            "state": "queued",
            "submittedAt": time.time(),
            "submittedBy": str(submitted_by).strip(),
            "replayDataset": str(dataset),
            **{key: str(value) for key, value in traces.items()},
            "candidateBindings": {
                "localizationMapHash": job["localizationMapBuild"]["outputMapHash"],
                "routeHash": job["routeHash"],
                "runtimeProfileHash": job["runtimeProfileHash"],
            },
        }
        _atomic_json(request_path, request)
        return request

    def run_once(self) -> Dict[str, Any]:
        self.lock_path.parent.mkdir(parents=True, exist_ok=True)
        with self.lock_path.open("a+", encoding="utf-8") as lock:
            try:
                fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return {
                    "schema": "go2.release_worker_run.v1",
                    "busy": True,
                    "jobs": [],
                }
            results = []
            for job_root in sorted(self.pipeline.jobs_root.iterdir()):
                if job_root.is_symlink() or not job_root.is_dir():
                    continue
                job_path = job_root / "job.json"
                if not job_path.is_file() or job_path.is_symlink():
                    continue
                results.append(self._advance(job_root.name))
            return {
                "schema": "go2.release_worker_run.v1",
                "busy": False,
                "completedAt": time.time(),
                "jobs": results,
            }

    def _advance(self, job_id: str) -> Dict[str, Any]:
        before = self.pipeline.status(job_id)
        actions = []
        try:
            job = before
            if job.get("state") == "prepared":
                job = self.pipeline.build_localization_map(job_id)
                actions.append("localization_map_built")
            if job.get("state") == "localization_map_ready":
                request_path = self.pipeline.jobs_root / job_id / "validation_request.json"
                if request_path.is_file() and not request_path.is_symlink():
                    request = _read_json(request_path, VALIDATION_REQUEST_SCHEMA)
                    if request.get("jobId") != job_id:
                        raise ReleaseError("validation request belongs to another job")
                    if request.get("state") == "running":
                        request["state"] = "rejected"
                        request["finishedAt"] = time.time()
                        request["failure"] = "interrupted_run_requires_new_request"
                        _atomic_json(request_path, request)
                        self._archive_request(job_id, request_path, request)
                        actions.append("interrupted_validation_rejected")
                    elif request.get("state") == "queued":
                        paths = self._validated_request_paths(request, job)
                        request["state"] = "running"
                        request["startedAt"] = time.time()
                        _atomic_json(request_path, request)
                        result = self.pipeline.run_validation(
                            job_id,
                            run_id=str(request["runId"]),
                            replay_dataset=paths["replayDataset"],
                            localization_trace=paths["localizationTrace"],
                            route_trace=paths["routeTrace"],
                            safety_trace=paths["safetyTrace"],
                        )
                        request["state"] = "completed"
                        request["finishedAt"] = time.time()
                        request["passed"] = result.get("passed") is True
                        request["failures"] = result.get("failures", {})
                        _atomic_json(request_path, request)
                        self._archive_request(job_id, request_path, request)
                        actions.append(
                            "validation_passed" if request["passed"] else "validation_failed"
                        )
                        job = self.pipeline.status(job_id)
            if job.get("state") == "validated":
                self.pipeline.publish(job_id)
                actions.append("release_published")
                job = self.pipeline.status(job_id)
            return {
                "jobId": job_id,
                "before": before.get("state"),
                "after": job.get("state"),
                "actions": actions,
            }
        except Exception as exc:
            request_path = self.pipeline.jobs_root / job_id / "validation_request.json"
            if request_path.is_file() and not request_path.is_symlink():
                try:
                    request = _read_json(request_path, VALIDATION_REQUEST_SCHEMA)
                    if request.get("state") == "running":
                        request["state"] = "rejected"
                        request["finishedAt"] = time.time()
                        request["failure"] = str(exc)
                        _atomic_json(request_path, request)
                        self._archive_request(job_id, request_path, request)
                        actions.append("validation_rejected")
                        recorder = getattr(self.pipeline, "record_validation_failure", None)
                        if recorder is not None:
                            recorder(
                                job_id,
                                run_id=str(request.get("runId", "unknown")),
                                message=str(exc),
                            )
                except Exception:
                    pass
            return {
                "jobId": job_id,
                "before": before.get("state"),
                "after": self.pipeline.status(job_id).get("state"),
                "actions": actions,
                "error": str(exc),
            }

    def _validated_request_paths(
        self,
        request: Mapping[str, Any],
        job: Mapping[str, Any],
    ) -> Dict[str, Path]:
        if self.validation_input_root is None:
            raise ReleaseError("validation input root is not configured")
        bindings = request.get("candidateBindings")
        expected_bindings = {
            "localizationMapHash": job["localizationMapBuild"]["outputMapHash"],
            "routeHash": job["routeHash"],
            "runtimeProfileHash": job["runtimeProfileHash"],
        }
        if bindings != expected_bindings:
            raise ReleaseError("validation request candidate bindings changed")
        dataset = _inside(
            self.validation_input_root,
            Path(str(request.get("replayDataset", ""))),
            directory=True,
        )
        return {
            "replayDataset": dataset,
            "localizationTrace": _trace_inside(
                dataset, Path(str(request.get("localizationTrace", "")))
            ),
            "routeTrace": _trace_inside(
                dataset, Path(str(request.get("routeTrace", "")))
            ),
            "safetyTrace": _trace_inside(
                dataset, Path(str(request.get("safetyTrace", "")))
            ),
        }
    def _archive_request(
        self,
        job_id: str,
        request_path: Path,
        request: Mapping[str, Any],
    ) -> None:
        run_id = str(request.get("runId", "unknown"))
        archive_root = self.pipeline.jobs_root / job_id / "validation-requests"
        archive_root.mkdir(exist_ok=True)
        destination = archive_root / (run_id + ".json")
        if destination.exists():
            raise ReleaseError("validation request archive already exists")
        os.replace(str(request_path), str(destination))
