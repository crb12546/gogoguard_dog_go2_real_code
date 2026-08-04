"""Evidence-bound candidate-map construction and release publication.

This module runs on the mapping/validation computer, never in the robot's
real-time control loop.  It deliberately separates three transitions:

1. build a localization candidate from sealed review evidence;
2. accept only replay evidence produced by the validation tools;
3. publish and then explicitly activate an immutable release version.

No transition accepts a caller-provided boolean in place of an evidence file.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import shutil
import tempfile
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Optional, Sequence, Tuple

from go2_site_ops.map_store import ACTIVATION_GATES, MapStoreError, MapVersionStore
from go2_site_ops.coordinate_contract import ContractError
from go2_site_ops.release_calibration import ReleaseCalibrationBundle
from go2_site_ops.route_contract import (
    parse_route,
    validate_route_forbidden_regions,
)
from go2_site_ops.static_runtime_core import evaluate_static_runtime


IDENTIFIER = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
SHA256 = re.compile(r"^[0-9a-f]{64}$")
OPEN3D_VERSION = "0.19.0"
RELEASE_TOOL_VERSION = "go2-release-pipeline-v1"
ROBOT_ROLLOUT_REQUEST_SCHEMA = "go2.robot_rollout_request.v1"


class ReleaseError(ValueError):
    """Raised when a release transition lacks exact, reproducible evidence."""


def _canonical_json(value: Any) -> bytes:
    return json.dumps(
        value,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        while True:
            chunk = handle.read(1024 * 1024)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def _atomic_json(path: Path, payload: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(prefix=".%s." % path.name, dir=str(path.parent))
    temporary_path = Path(temporary)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, ensure_ascii=False, sort_keys=True, indent=2)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(str(temporary_path), str(path))
    finally:
        if temporary_path.exists():
            temporary_path.unlink()


def _read_json(path: Path, schema: str) -> Dict[str, Any]:
    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise ReleaseError("invalid %s: %s" % (path.name, exc))
    if not isinstance(payload, dict) or payload.get("schema") != schema:
        raise ReleaseError("unsupported %s schema" % path.name)
    return payload


def _identifier(value: str, label: str) -> str:
    normalized = str(value).strip()
    if not IDENTIFIER.fullmatch(normalized):
        raise ReleaseError("invalid %s: %r" % (label, value))
    return normalized


def _hash(value: Any, label: str) -> str:
    normalized = str(value).strip().lower()
    if not SHA256.fullmatch(normalized):
        raise ReleaseError("%s must be a SHA-256 digest" % label)
    return normalized


def _regular_files(root: Path) -> Iterable[Path]:
    root = Path(root)
    if root.is_symlink() or not root.is_dir():
        raise ReleaseError("replay dataset must be a regular directory")
    for path in sorted(root.rglob("*")):
        if path.is_symlink():
            raise ReleaseError("replay dataset contains a symlink: %s" % path)
        if path.is_file():
            yield path
        elif not path.is_dir():
            raise ReleaseError("replay dataset contains a special file: %s" % path)


def replay_dataset_identity(root: Path) -> Dict[str, Any]:
    root = Path(root).resolve()
    files = [
        {
            "path": path.relative_to(root).as_posix(),
            "size": path.stat().st_size,
            "sha256": _sha256_file(path),
        }
        for path in _regular_files(root)
    ]
    if not files:
        raise ReleaseError("replay dataset contains no files")
    identity = {
        "schema": "go2.replay_dataset_identity.v1",
        "files": files,
    }
    identity["datasetHash"] = hashlib.sha256(_canonical_json({"files": files})).hexdigest()
    return identity


@dataclass(frozen=True)
class Bounds3:
    minimum: Tuple[float, float, float]
    maximum: Tuple[float, float, float]

    def contains(self, x: float, y: float, z: float) -> bool:
        return all(
            self.minimum[index] <= value <= self.maximum[index]
            for index, value in enumerate((x, y, z))
        )


@dataclass(frozen=True)
class LocalizationSelection:
    resolution_m: float
    stable_voxels: frozenset[Tuple[int, int, int]]
    operator_kept_bounds: Tuple[Bounds3, ...]

    @classmethod
    def from_evidence(
        cls,
        stability: Mapping[str, Any],
        review_tasks: Mapping[str, Any],
        audit: Mapping[str, Any],
    ) -> "LocalizationSelection":
        if stability.get("schema") != "go2.dynamic_map_evidence.v2":
            raise ReleaseError(
                "release requires DUFOMap evidence; legacy persistence evidence is diagnostic-only"
            )
        algorithm = stability.get("algorithmContract")
        if (
            not isinstance(algorithm, Mapping)
            or algorithm.get("schema") != "go2.dynamic_map_engine_contract.v1"
            or algorithm.get("id") != "dufomap"
            or algorithm.get("name") != "DUFOMap"
            or algorithm.get("version") != "1.1.1"
            or algorithm.get("sourceUrl") != "https://github.com/KTH-RPL/dufomap"
            or algorithm.get("publicationDoi") != "10.1109/LRA.2024.3387658"
            or algorithm.get("license") != "BSD-3-Clause"
            or algorithm.get("registrationProvider") != "GLIM"
            or algorithm.get("inputPointFrame") != "map"
            or algorithm.get("inputPoseFrame") != "map_to_lidar_link"
            or not isinstance(algorithm.get("parameters"), Mapping)
            or not isinstance(algorithm.get("runtime"), Mapping)
            or algorithm.get("runtime", {}).get("pythonPackage") != "dufomap==1.1.1"
        ):
            raise ReleaseError("localization selection has an unapproved algorithm contract")
        supplied_contract_hash = _hash(
            algorithm.get("contractSha256"), "dynamic map contractSha256"
        )
        unhashed_algorithm = dict(algorithm)
        unhashed_algorithm.pop("contractSha256", None)
        if hashlib.sha256(_canonical_json(unhashed_algorithm)).hexdigest() != supplied_contract_hash:
            raise ReleaseError("dynamic map algorithm contract hash mismatch")
        if stability.get("productionDecisionBasis") != "approved_dynamic_map_engine":
            raise ReleaseError("dynamic map evidence is not eligible for release selection")
        try:
            resolution = float(stability["resolutionM"])
        except (KeyError, TypeError, ValueError):
            raise ReleaseError("stability evidence has no numeric resolution")
        if not math.isfinite(resolution) or resolution <= 0.0:
            raise ReleaseError("stability resolution must be positive")
        if review_tasks.get("schema") != "go2.review_queue.v1":
            raise ReleaseError("unsupported review queue schema")
        if audit.get("schema") != "go2.review_audit.v1":
            raise ReleaseError("unsupported review audit schema")

        tasks = review_tasks.get("tasks")
        decisions = audit.get("decisions")
        if not isinstance(tasks, list) or not isinstance(decisions, list):
            raise ReleaseError("review tasks and decisions must be arrays")
        task_by_id = {
            str(task.get("taskId", "")): task
            for task in tasks
            if isinstance(task, Mapping)
        }
        decision_by_id = {
            str(decision.get("taskId", "")): decision
            for decision in decisions
            if isinstance(decision, Mapping)
        }
        if not all(task_by_id) or task_by_id.keys() != decision_by_id.keys():
            raise ReleaseError("review decisions do not exactly match the sealed task set")
        if len(decision_by_id) != len(decisions):
            raise ReleaseError("review audit contains duplicate task ids")

        kept_bounds = []
        for task_id, task in task_by_id.items():
            decision = decision_by_id[task_id]
            if decision.get("state") == "deferred" or decision.get("decision") == "defer":
                raise ReleaseError("deferred review facts require more evidence before release")
            if decision.get("kind") != task.get("kind"):
                raise ReleaseError("review decision kind differs from sealed task")
            if task.get("kind") == "traversability":
                if decision.get("decision") not in {"allow", "forbid"}:
                    raise ReleaseError("invalid traversability decision")
                continue
            if task.get("kind") != "object_persistence":
                raise ReleaseError("unsupported review task kind")
            task_evidence = task.get("evidence")
            task_algorithm = (
                task_evidence.get("algorithmContract")
                if isinstance(task_evidence, Mapping)
                else None
            )
            if (
                not isinstance(task_algorithm, Mapping)
                or task_algorithm.get("contractSha256")
                != algorithm.get("contractSha256")
                or task_evidence.get("decisionBasis")
                != "dufomap_static_dynamic_plus_observable_absence"
            ):
                raise ReleaseError("review task is not bound to the DUFOMap evidence contract")
            answer = decision.get("decision")
            if answer not in {"keep_fixed", "remove_temporary"}:
                raise ReleaseError("invalid object-persistence decision")
            if answer != "keep_fixed":
                continue
            bounds = task.get("bounds")
            if not isinstance(bounds, Mapping):
                raise ReleaseError("kept object task has no bounds")
            minimum = cls._point3(bounds.get("min"), "bounds.min")
            maximum = cls._point3(bounds.get("max"), "bounds.max")
            if any(minimum[index] > maximum[index] for index in range(3)):
                raise ReleaseError("kept object bounds are inverted")
            kept_bounds.append(Bounds3(minimum, maximum))

        voxels = stability.get("voxels")
        if not isinstance(voxels, list):
            raise ReleaseError("stability evidence has no voxel array")
        stable_voxels = set()
        for record in voxels:
            if not isinstance(record, Mapping) or record.get("classification") != "stable":
                continue
            key = record.get("key")
            if not isinstance(key, Sequence) or isinstance(key, (str, bytes)) or len(key) != 3:
                raise ReleaseError("stable voxel key must contain three integers")
            parsed = tuple(int(value) for value in key)
            if any(float(parsed[index]) != float(key[index]) for index in range(3)):
                raise ReleaseError("stable voxel key is not integral")
            stable_voxels.add(parsed)
        if not stable_voxels and not kept_bounds:
            raise ReleaseError("review evidence selects no localization geometry")
        return cls(resolution, frozenset(stable_voxels), tuple(kept_bounds))

    @staticmethod
    def _point3(value: Any, label: str) -> Tuple[float, float, float]:
        if not isinstance(value, Sequence) or isinstance(value, (str, bytes)) or len(value) != 3:
            raise ReleaseError("%s must contain three coordinates" % label)
        parsed = tuple(float(item) for item in value)
        if not all(math.isfinite(item) for item in parsed):
            raise ReleaseError("%s contains non-finite coordinates" % label)
        return parsed  # type: ignore[return-value]

    def keeps(self, x: float, y: float, z: float) -> bool:
        key = (
            math.floor(x / self.resolution_m),
            math.floor(y / self.resolution_m),
            math.floor(z / self.resolution_m),
        )
        return key in self.stable_voxels or any(
            bounds.contains(x, y, z) for bounds in self.operator_kept_bounds
        )


class Open3DLocalizationMapBuilder:
    """Use pinned Open3D I/O; custom code only applies the sealed selection."""

    tool_version = "open3d-%s+go2-dufomap-selection-v2" % OPEN3D_VERSION

    def __init__(self, *, voxel_size_m: float = 0.10, minimum_points: int = 1000):
        if voxel_size_m <= 0.0 or minimum_points < 1:
            raise ReleaseError("invalid localization map builder limits")
        self.voxel_size_m = float(voxel_size_m)
        self.minimum_points = int(minimum_points)

    def build(
        self,
        *,
        source_ply: Path,
        output_pcd: Path,
        stability: Mapping[str, Any],
        review_tasks: Mapping[str, Any],
        audit: Mapping[str, Any],
    ) -> Dict[str, Any]:
        try:
            import numpy as np
            import open3d as o3d
        except ImportError as exc:
            raise ReleaseError("Open3D 0.19 runtime is not installed: %s" % exc)
        if str(o3d.__version__) != OPEN3D_VERSION:
            raise ReleaseError(
                "Open3D version mismatch: expected %s, got %s"
                % (OPEN3D_VERSION, o3d.__version__)
            )
        source_ply = Path(source_ply)
        output_pcd = Path(output_pcd)
        if source_ply.is_symlink() or not source_ply.is_file():
            raise ReleaseError("source map PLY is unavailable")
        if output_pcd.exists():
            raise ReleaseError("localization map output already exists")
        selection = LocalizationSelection.from_evidence(stability, review_tasks, audit)
        cloud = o3d.io.read_point_cloud(str(source_ply), remove_nan_points=True, remove_infinite_points=True)
        points = np.asarray(cloud.points)
        input_count = int(points.shape[0])
        if input_count < self.minimum_points:
            raise ReleaseError("source map contains too few finite points")
        mask = np.fromiter(
            (selection.keeps(float(x), float(y), float(z)) for x, y, z in points),
            dtype=bool,
            count=input_count,
        )
        selected = o3d.geometry.PointCloud()
        selected.points = o3d.utility.Vector3dVector(points[mask])
        if cloud.has_colors():
            selected.colors = o3d.utility.Vector3dVector(np.asarray(cloud.colors)[mask])
        if cloud.has_normals():
            selected.normals = o3d.utility.Vector3dVector(np.asarray(cloud.normals)[mask])
        selected_count = len(selected.points)
        if selected_count < self.minimum_points:
            raise ReleaseError("stable review evidence leaves too few localization points")
        output = selected.voxel_down_sample(self.voxel_size_m)
        output_count = len(output.points)
        if output_count < self.minimum_points:
            raise ReleaseError("downsampled localization map contains too few points")
        output_pcd.parent.mkdir(parents=True, exist_ok=True)
        if not o3d.io.write_point_cloud(
            str(output_pcd),
            output,
            write_ascii=False,
            compressed=True,
            print_progress=False,
        ):
            raise ReleaseError("Open3D failed to write localization PCD")
        return {
            "schema": "go2.localization_map_build.v1",
            "toolVersion": self.tool_version,
            "sourceMapHash": _sha256_file(source_ply),
            "stabilityEvidenceHash": hashlib.sha256(_canonical_json(stability)).hexdigest(),
            "reviewAuditHash": _hash(audit.get("auditHash"), "review auditHash"),
            "selectionResolutionM": selection.resolution_m,
            "outputVoxelSizeM": self.voxel_size_m,
            "stableVoxelCount": len(selection.stable_voxels),
            "operatorKeptRegionCount": len(selection.operator_kept_bounds),
            "inputPointCount": input_count,
            "selectedPointCount": selected_count,
            "outputPointCount": output_count,
            "outputMapHash": _sha256_file(output_pcd),
        }


class ReleasePipeline:
    def __init__(
        self,
        root: Path,
        map_store: MapVersionStore,
        *,
        map_builder: Optional[Any] = None,
    ):
        self.root = Path(root).resolve()
        self.jobs_root = self.root / "release-jobs"
        self.jobs_root.mkdir(parents=True, exist_ok=True)
        self.map_store = map_store
        self.map_builder = map_builder or Open3DLocalizationMapBuilder()

    def prepare(
        self,
        *,
        job_id: str,
        review_version_id: str,
        review_audit: Mapping[str, Any],
        route: Mapping[str, Any],
        calibration_bundle: Mapping[str, Any],
        created_by: str,
        initialization_radius_m: float = 2.0,
    ) -> Dict[str, Any]:
        job_id = _identifier(job_id, "job_id")
        review_version_id = _identifier(review_version_id, "review_version_id")
        if not str(created_by).strip():
            raise ReleaseError("created_by is required")
        if initialization_radius_m < 0.5 or initialization_radius_m > 30.0:
            raise ReleaseError("initialization radius must be between 0.5m and 30m")
        job_root = self.jobs_root / job_id
        if job_root.exists():
            raise ReleaseError("release job already exists: %s" % job_id)
        parent = self.map_store.verify(review_version_id)
        if parent.get("purpose") != "review":
            raise ReleaseError("release parent must be a sealed review map")
        try:
            release_calibration = ReleaseCalibrationBundle.from_dict(
                calibration_bundle
            )
        except ContractError as exc:
            raise ReleaseError("release calibration is invalid: %s" % exc) from exc
        if (
            release_calibration.coordinate_contract.digest
            != parent["coordinateContractHash"]
        ):
            raise ReleaseError(
                "release calibration coordinate contract differs from review map"
            )
        if (
            release_calibration.sensor_internal_calibration.digest
            != parent["calibrationHash"]
        ):
            raise ReleaseError(
                "release calibration sensor internals differ from review map"
            )
        if "reference_route" in parent.get("artifacts", {}):
            reference_route = _read_json(
                self.map_store.artifact_path(review_version_id, "reference_route"),
                "go2.map_reference_route.v1",
            )
            provenance = reference_route.get("provenance")
            if (
                not isinstance(provenance, Mapping)
                or provenance.get("mountCalibrationSha256")
                != release_calibration.mount_calibration.digest
            ):
                raise ReleaseError(
                    "release mount calibration differs from the registered field route"
                )
        audit = dict(review_audit)
        if (
            audit.get("schema") != "go2.review_audit.v1"
            or audit.get("siteId") != parent["siteId"]
            or audit.get("sourceReviewVersionId") != parent["versionId"]
            or audit.get("sourceReviewManifestHash") != parent["manifestHash"]
        ):
            raise ReleaseError("review audit is not bound to the selected review map")
        supplied_audit_hash = _hash(audit.get("auditHash"), "review auditHash")
        unhashed_audit = dict(audit)
        unhashed_audit.pop("auditHash", None)
        if hashlib.sha256(_canonical_json(unhashed_audit)).hexdigest() != supplied_audit_hash:
            raise ReleaseError("review auditHash does not match its contents")
        summary = audit.get("summary")
        if not isinstance(summary, Mapping) or summary.get("pending") != 0:
            raise ReleaseError("review audit is incomplete")
        if int(summary.get("deferred", 0)) != 0:
            raise ReleaseError("deferred review facts require more evidence before release")

        parsed_route = parse_route(route)
        task_payload = _read_json(
            self.map_store.artifact_path(review_version_id, "review_tasks"),
            "go2.review_queue.v1",
        )
        stability_payload = _read_json(
            self.map_store.artifact_path(review_version_id, "stability_evidence"),
            "go2.dynamic_map_evidence.v2",
        )
        # This validates the exact task/decision relationship before creating
        # a durable job, even though point-cloud construction happens later.
        LocalizationSelection.from_evidence(stability_payload, task_payload, audit)
        decisions = {
            str(record.get("taskId", "")): record
            for record in audit.get("decisions", [])
            if isinstance(record, Mapping)
        }
        forbidden_regions = [
            task
            for task in task_payload.get("tasks", [])
            if isinstance(task, Mapping)
            and task.get("kind") == "traversability"
            and decisions.get(str(task.get("taskId", "")), {}).get("decision") == "forbid"
        ]
        validate_route_forbidden_regions(parsed_route, forbidden_regions, clearance_m=0.45)
        route_hash = hashlib.sha256(_canonical_json(route)).hexdigest()
        start = parsed_route.waypoints[0]
        runtime_profile = {
            "schema": "go2.runtime_profile.v1",
            "frames": {"map": "map", "odom": "odom", "base": "base_link"},
            "localization": {
                "mapArtifact": "localization_map",
                "qualityProfileId": "go2-vgicp-orin-v1",
                "initializationZone": {
                    "kind": "circle",
                    "center": {"x": start.x, "y": start.y, "z": 0.0},
                    "radiusM": float(initialization_radius_m),
                    "expectedYawRad": start.yaw,
                    "yawToleranceDeg": 60.0,
                },
            },
            "routeArtifact": "route",
            "navigation": {
                "controllerProfileId": "go2-nav2-mppi-omni-v1",
                "collisionProfileId": "go2-mid360-collision-v1",
            },
            "patrol": {
                "loopMode": "once",
                "speedLimitMps": 0.45,
                "startMaxDistanceM": 2.0,
                "startMaxYawDeg": 60.0,
                "pathSampleSpacingM": 0.20,
            },
        }
        job_root.mkdir(parents=True)
        try:
            _atomic_json(job_root / "review_audit.json", audit)
            _atomic_json(job_root / "route.json", route)
            _atomic_json(
                job_root / "calibration_bundle.json",
                release_calibration.to_dict(),
            )
            _atomic_json(job_root / "runtime_profile.json", runtime_profile)
            job = {
                "schema": "go2.release_job.v1",
                "jobId": job_id,
                "siteId": parent["siteId"],
                "reviewVersionId": parent["versionId"],
                "reviewManifestHash": parent["manifestHash"],
                "sourceSessionIds": parent["sourceSessionIds"],
                "coordinateContractHash": parent["coordinateContractHash"],
                "calibrationHash": release_calibration.digest,
                "robotId": release_calibration.robot_id,
                "sensorId": release_calibration.sensor_id,
                "reviewSensorInternalCalibrationHash": parent["calibrationHash"],
                "createdBy": str(created_by).strip(),
                "createdAt": time.time(),
                "updatedAt": time.time(),
                "state": "prepared",
                "reviewAuditHash": supplied_audit_hash,
                "routeHash": route_hash,
                "runtimeProfileHash": _sha256_file(job_root / "runtime_profile.json"),
                "calibrationBundleHash": release_calibration.digest,
                "calibrationBundleFileHash": _sha256_file(
                    job_root / "calibration_bundle.json"
                ),
                "localizationMapBuild": None,
                "replayDatasetHash": None,
                "validationReportHash": None,
                "releaseVersionId": None,
                "failure": None,
            }
            _atomic_json(job_root / "job.json", job)
            return job
        except Exception:
            shutil.rmtree(str(job_root), ignore_errors=True)
            raise

    def build_localization_map(self, job_id: str) -> Dict[str, Any]:
        job, job_path = self._job(job_id)
        if job["state"] != "prepared":
            raise ReleaseError("release job is not prepared")
        job_root = job_path.parent
        try:
            stability = _read_json(
                self.map_store.artifact_path(job["reviewVersionId"], "stability_evidence"),
                "go2.dynamic_map_evidence.v2",
            )
            tasks = _read_json(
                self.map_store.artifact_path(job["reviewVersionId"], "review_tasks"),
                "go2.review_queue.v1",
            )
            audit = _read_json(job_root / "review_audit.json", "go2.review_audit.v1")
            evidence = self.map_builder.build(
                source_ply=self.map_store.artifact_path(job["reviewVersionId"], "map_cloud"),
                output_pcd=job_root / "localization_map.pcd",
                stability=stability,
                review_tasks=tasks,
                audit=audit,
            )
            if (
                not isinstance(evidence, Mapping)
                or evidence.get("schema") != "go2.localization_map_build.v1"
                or evidence.get("reviewAuditHash") != job["reviewAuditHash"]
                or evidence.get("outputMapHash")
                != _sha256_file(job_root / "localization_map.pcd")
            ):
                raise ReleaseError("localization map builder returned unverifiable evidence")
            _atomic_json(job_root / "localization_map_build.json", evidence)
            job["state"] = "localization_map_ready"
            job["localizationMapBuild"] = dict(evidence)
            job["updatedAt"] = time.time()
            _atomic_json(job_path, job)
            return job
        except Exception as exc:
            job["state"] = "localization_map_failed"
            job["failure"] = str(exc)
            job["updatedAt"] = time.time()
            _atomic_json(job_path, job)
            raise

    def _verified_validation_suite(
        self,
        job: Mapping[str, Any],
        job_root: Path,
        replay_dataset: Path,
    ) -> Tuple[Path, Dict[str, Any], Dict[str, Any]]:
        try:
            from go2_validation_runtime.suite_plan import (
                SuitePlanError,
                load_suite_plan,
                verify_trace_manifest,
            )
        except ImportError as exc:
            raise ReleaseError(
                "sealed validation-suite verifier is not installed"
            ) from exc
        dataset_source = Path(replay_dataset)
        if dataset_source.is_symlink() or not dataset_source.is_dir():
            raise ReleaseError("replay dataset must be a regular directory")
        dataset_root = dataset_source.resolve()
        try:
            suite_plan = load_suite_plan(dataset_root / "validation_plan.json")
            verify_trace_manifest(
                dataset_root,
                plan_hash=suite_plan["planHash"],
                sealed_input_hash=suite_plan["sealedInputHash"],
                bindings=suite_plan["bindings"],
            )
        except SuitePlanError as exc:
            raise ReleaseError("unsealed validation replay: %s" % exc) from exc
        expected_bindings = {
            "localizationMapHash": job["localizationMapBuild"]["outputMapHash"],
            "routeHash": job["routeHash"],
            "runtimeProfileHash": job["runtimeProfileHash"],
        }
        for name, expected in expected_bindings.items():
            if suite_plan["bindings"].get(name) != expected:
                raise ReleaseError("validation plan used a different %s" % name)
        route_payload = _read_json(job_root / "route.json", "go2.route.v1")
        route = parse_route(route_payload)
        expected_start = suite_plan["expectedStart"]
        actual_start = (
            route.waypoints[0].x,
            route.waypoints[0].y,
            route.waypoints[0].yaw,
        )
        if any(
            abs(float(expected_start[index]) - actual_start[index]) > 1.0e-9
            for index in range(3)
        ):
            raise ReleaseError("validation plan expectedStart differs from release route")
        return dataset_root, suite_plan, route_payload

    def accept_validation_bundle(
        self,
        job_id: str,
        *,
        replay_dataset: Path,
        gate_evidence: Mapping[str, Path],
    ) -> Dict[str, Any]:
        job, job_path = self._job(job_id)
        if job["state"] != "localization_map_ready":
            raise ReleaseError("localization candidate is not ready for validation")
        if set(gate_evidence) != set(ACTIVATION_GATES):
            raise ReleaseError("validation bundle must contain every activation gate")
        job_root = job_path.parent
        dataset_root, suite_plan, route_payload = self._verified_validation_suite(
            job,
            job_root,
            replay_dataset,
        )
        identity = replay_dataset_identity(replay_dataset)
        dataset_hash = identity["datasetHash"]
        from .validation import write_validation_bundle

        verified_evidence_payloads = {}
        with tempfile.TemporaryDirectory(
            prefix=".validation-recheck.",
            dir=str(job_root),
        ) as temporary:
            expected_evidence = write_validation_bundle(
                output_root=Path(temporary) / "expected",
                audit=_read_json(job_root / "review_audit.json", "go2.review_audit.v1"),
                route_payload=route_payload,
                route_hash=job["routeHash"],
                runtime_profile_hash=job["runtimeProfileHash"],
                localization_map_hash=job["localizationMapBuild"]["outputMapHash"],
                replay_dataset_hash=dataset_hash,
                localization_trace=_read_json(
                    dataset_root / "localization_trace.json",
                    "go2.localization_replay_trace.v1",
                ),
                route_trace=_read_json(
                    dataset_root / "route_trace.json",
                    "go2.route_replay_trace.v1",
                ),
                safety_trace=_read_json(
                    dataset_root / "safety_trace.json",
                    "go2.safety_replay_trace.v1",
                ),
            )
            for gate_name in ACTIVATION_GATES:
                source = Path(gate_evidence[gate_name])
                if source.is_symlink() or not source.is_file():
                    raise ReleaseError(
                        "validation evidence is unavailable: %s" % gate_name
                    )
                supplied = _read_json(
                    source,
                    "go2.validation_evidence.v1",
                )
                expected = _read_json(
                    expected_evidence[gate_name],
                    "go2.validation_evidence.v1",
                )
                if supplied != expected:
                    raise ReleaseError(
                        "validation evidence was not independently reproduced: %s"
                        % gate_name
                    )
                verified_evidence_payloads[gate_name] = supplied
        rechecked_identity = replay_dataset_identity(replay_dataset)
        if rechecked_identity["datasetHash"] != dataset_hash:
            raise ReleaseError("replay dataset changed during independent evaluation")
        destination = job_root / "validation_evidence"
        if destination.exists():
            raise ReleaseError("validation evidence was already attached")
        destination.mkdir()
        try:
            _atomic_json(destination / "replay_dataset.json", identity)
            report_checks = {}
            for gate_name in ACTIVATION_GATES:
                payload = verified_evidence_payloads[gate_name]
                if (
                    payload.get("gate") != gate_name
                    or payload.get("passed") is not True
                    or payload.get("replayDatasetHash") != dataset_hash
                    or not str(payload.get("toolVersion", "")).strip()
                ):
                    raise ReleaseError("validation evidence did not pass: %s" % gate_name)
                if gate_name == "reviewComplete" and payload.get("reviewAuditHash") != job["reviewAuditHash"]:
                    raise ReleaseError("review validation used a different audit")
                if gate_name == "localizationValidated" and payload.get("localizationMapHash") != job["localizationMapBuild"]["outputMapHash"]:
                    raise ReleaseError("localization replay used a different candidate map")
                if gate_name == "routeValidated" and payload.get("routeHash") != job["routeHash"]:
                    raise ReleaseError("route validation used a different route")
                if gate_name == "safetyGatePassed" and payload.get("runtimeProfileHash") != job["runtimeProfileHash"]:
                    raise ReleaseError("safety validation used a different runtime profile")
                target = destination / (gate_name + ".json")
                _atomic_json(target, payload)
                report_checks[gate_name] = {
                    "passed": True,
                    "evidenceHash": _sha256_file(target),
                    "toolVersion": str(payload["toolVersion"]),
                }
            report = {
                "schema": "go2.map_validation.v1",
                "completedAt": time.time(),
                "replayDatasetHash": dataset_hash,
                "validationSuite": {
                    "planHash": suite_plan["planHash"],
                    "sealedInputHash": suite_plan["sealedInputHash"],
                    "traceManifestHash": _sha256_file(
                        dataset_root / "trace_manifest.json"
                    ),
                },
                "checks": report_checks,
            }
            _atomic_json(job_root / "validation_report.json", report)
            job["state"] = "validated"
            job["replayDatasetHash"] = dataset_hash
            job["validationReportHash"] = _sha256_file(job_root / "validation_report.json")
            job["updatedAt"] = time.time()
            _atomic_json(job_path, job)
            return job
        except Exception:
            shutil.rmtree(str(destination), ignore_errors=True)
            raise

    def run_validation(
        self,
        job_id: str,
        *,
        run_id: str,
        replay_dataset: Path,
        localization_trace: Path,
        route_trace: Path,
        safety_trace: Path,
    ) -> Dict[str, Any]:
        """Evaluate trace files and attach them only when every gate passes."""
        from .validation import write_validation_bundle

        run_id = _identifier(run_id, "run_id")
        job, job_path = self._job(job_id)
        if job["state"] != "localization_map_ready":
            raise ReleaseError("localization candidate is not ready for validation")
        job_root = job_path.parent
        output_root = job_root / "validation-runs" / run_id
        dataset_root, suite_plan, route_payload = self._verified_validation_suite(
            job,
            job_root,
            replay_dataset,
        )
        expected_traces = {
            "localization": dataset_root / "localization_trace.json",
            "route": dataset_root / "route_trace.json",
            "safety": dataset_root / "safety_trace.json",
        }
        supplied_traces = {
            "localization": Path(localization_trace).resolve(),
            "route": Path(route_trace).resolve(),
            "safety": Path(safety_trace).resolve(),
        }
        if supplied_traces != expected_traces:
            raise ReleaseError("validation traces must be the exact sealed suite outputs")
        identity = replay_dataset_identity(replay_dataset)
        evidence = write_validation_bundle(
            output_root=output_root,
            audit=_read_json(job_root / "review_audit.json", "go2.review_audit.v1"),
            route_payload=route_payload,
            route_hash=job["routeHash"],
            runtime_profile_hash=job["runtimeProfileHash"],
            localization_map_hash=job["localizationMapBuild"]["outputMapHash"],
            replay_dataset_hash=identity["datasetHash"],
            localization_trace=_read_json(
                localization_trace,
                "go2.localization_replay_trace.v1",
            ),
            route_trace=_read_json(route_trace, "go2.route_replay_trace.v1"),
            safety_trace=_read_json(safety_trace, "go2.safety_replay_trace.v1"),
        )
        outcomes = {
            gate: _read_json(path, "go2.validation_evidence.v1")
            for gate, path in evidence.items()
        }
        passed = all(payload.get("passed") is True for payload in outcomes.values())
        job["lastValidationRun"] = {
            "runId": run_id,
            "completedAt": time.time(),
            "passed": passed,
            "datasetHash": identity["datasetHash"],
            "planHash": suite_plan["planHash"],
            "sealedInputHash": suite_plan["sealedInputHash"],
            "traceManifestHash": _sha256_file(dataset_root / "trace_manifest.json"),
            "failures": {
                gate: list(payload.get("failures", []))
                for gate, payload in outcomes.items()
                if payload.get("passed") is not True
            },
        }
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        if not passed:
            return {
                "schema": "go2.validation_run_result.v1",
                "jobId": job["jobId"],
                **job["lastValidationRun"],
                "evidence": {gate: str(path) for gate, path in evidence.items()},
            }
        validated = self.accept_validation_bundle(
            job_id,
            replay_dataset=replay_dataset,
            gate_evidence=evidence,
        )
        return {
            "schema": "go2.validation_run_result.v1",
            "jobId": job["jobId"],
            "runId": run_id,
            "completedAt": validated["updatedAt"],
            "passed": True,
            "datasetHash": identity["datasetHash"],
            "planHash": suite_plan["planHash"],
            "sealedInputHash": suite_plan["sealedInputHash"],
            "traceManifestHash": _sha256_file(dataset_root / "trace_manifest.json"),
            "failures": {},
            "evidence": {gate: str(path) for gate, path in evidence.items()},
        }

    def publish(self, job_id: str, *, version_id: Optional[str] = None) -> Dict[str, Any]:
        job, job_path = self._job(job_id)
        if job["state"] in {"published", "active"} and job.get("releaseVersionId"):
            return self.map_store.verify(job["releaseVersionId"])
        if job["state"] != "validated":
            raise ReleaseError("release job has not passed validation")
        job_root = job_path.parent
        parent = self.map_store.verify(job["reviewVersionId"])
        if parent["manifestHash"] != job["reviewManifestHash"]:
            raise ReleaseError("parent review manifest changed")
        artifacts = {
            "review_audit": job_root / "review_audit.json",
            "localization_map": job_root / "localization_map.pcd",
            "route": job_root / "route.json",
            "runtime_profile": job_root / "runtime_profile.json",
            "calibration_bundle": job_root / "calibration_bundle.json",
            "validation_evidence": job_root / "validation_evidence",
            "validation_report": job_root / "validation_report.json",
        }
        if version_id is None:
            version_id = "rel-" + hashlib.sha256(job["jobId"].encode("utf-8")).hexdigest()[:24]
        notes = "Generated by evidence-bound release job %s" % job["jobId"]
        try:
            manifest = self.map_store.create_version(
                site_id=job["siteId"],
                created_by=job["createdBy"],
                source_session_ids=job["sourceSessionIds"],
                artifacts=artifacts,
                coordinate_contract_hash=job["coordinateContractHash"],
                calibration_hash=job["calibrationHash"],
                purpose="release",
                parent_version_id=job["reviewVersionId"],
                notes=notes,
                version_id=version_id,
            )
        except MapStoreError as exc:
            try:
                existing = self.map_store.verify(version_id)
            except MapStoreError:
                raise exc
            if (
                existing.get("purpose") != "release"
                or existing.get("siteId") != job["siteId"]
                or existing.get("parentVersionId") != job["reviewVersionId"]
                or existing.get("notes") != notes
            ):
                raise ReleaseError("deterministic release id belongs to different evidence")
            manifest = existing
        job["state"] = "published"
        job["releaseVersionId"] = manifest["versionId"]
        job["releaseManifestHash"] = manifest["manifestHash"]
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return manifest

    def record_validation_failure(
        self,
        job_id: str,
        *,
        run_id: str,
        message: str,
    ) -> Dict[str, Any]:
        """Persist a recorder/evaluator failure without pretending a gate ran."""
        run_id = _identifier(run_id, "run_id")
        job, job_path = self._job(job_id)
        if job["state"] != "localization_map_ready":
            raise ReleaseError("validation infrastructure failure belongs to a ready candidate")
        job["lastValidationRun"] = {
            "runId": run_id,
            "completedAt": time.time(),
            "passed": False,
            "datasetHash": None,
            "failures": {"validationInfrastructure": [str(message)]},
        }
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    def request_robot_rollout(
        self,
        job_id: str,
        *,
        requested_by: str,
        stationary_confirmed: bool,
    ) -> Dict[str, Any]:
        """Queue an explicit field-approved transfer of one published release."""

        job, job_path = self._job(job_id)
        if job.get("state") != "published" or not job.get("releaseVersionId"):
            raise ReleaseError("only a published release can be sent to a robot")
        requested_by = str(requested_by).strip()
        if not requested_by:
            raise ReleaseError("robot rollout requires an operator identity")
        if stationary_confirmed is not True:
            raise ReleaseError("confirm that the robot is stationary in a safe area")
        current_path = job_path.parent / "robot_rollout.json"
        if current_path.exists():
            current = _read_json(current_path, ROBOT_ROLLOUT_REQUEST_SCHEMA)
            if current.get("state") in {"queued", "running"}:
                return current
            archive_root = job_path.parent / "robot-rollout-requests"
            archive_root.mkdir(exist_ok=True)
            destination = archive_root / (str(current.get("requestId")) + ".json")
            if destination.exists():
                raise ReleaseError("robot rollout request archive already exists")
            os.replace(str(current_path), str(destination))
        request = {
            "schema": ROBOT_ROLLOUT_REQUEST_SCHEMA,
            "requestId": "rollout-" + uuid.uuid4().hex,
            "jobId": job["jobId"],
            "siteId": job["siteId"],
            "versionId": job["releaseVersionId"],
            "manifestHash": job["releaseManifestHash"],
            "robotId": job["robotId"],
            "sensorId": job["sensorId"],
            "state": "queued",
            "requestedAt": time.time(),
            "requestedBy": requested_by,
            "stationaryConfirmed": True,
        }
        _atomic_json(current_path, request)
        return request

    def robot_rollout_status(self, job_id: str) -> Optional[Dict[str, Any]]:
        job, job_path = self._job(job_id)
        request_path = job_path.parent / "robot_rollout.json"
        if not request_path.exists():
            return None
        request = _read_json(request_path, ROBOT_ROLLOUT_REQUEST_SCHEMA)
        expected = {
            "jobId": job["jobId"],
            "siteId": job["siteId"],
            "versionId": job.get("releaseVersionId"),
            "manifestHash": job.get("releaseManifestHash"),
            "robotId": job["robotId"],
            "sensorId": job["sensorId"],
        }
        if any(request.get(name) != value for name, value in expected.items()):
            raise ReleaseError("robot rollout request bindings changed")
        if request.get("state") not in {"queued", "running", "completed", "failed"}:
            raise ReleaseError("robot rollout request has an unsupported state")
        return request

    def activate(
        self,
        job_id: str,
        *,
        approved_by: str,
        robot_receipt: Mapping[str, Any],
    ) -> Dict[str, Any]:
        job, job_path = self._job(job_id)
        if job["state"] != "published" or not job.get("releaseVersionId"):
            raise ReleaseError("release version is not published")
        approved_by = str(approved_by).strip()
        if not approved_by:
            raise ReleaseError("approved_by is required")
        if (
            not isinstance(robot_receipt, Mapping)
            or robot_receipt.get("schema") != "go2.robot_release_install.v1"
            or robot_receipt.get("activePointerUpdated") is not True
            or robot_receipt.get("siteId") != job["siteId"]
            or robot_receipt.get("versionId") != job["releaseVersionId"]
            or robot_receipt.get("manifestHash") != job["releaseManifestHash"]
            or robot_receipt.get("robotId") != job["robotId"]
            or robot_receipt.get("sensorId") != job["sensorId"]
            or str(robot_receipt.get("approvedBy", "")).strip() != approved_by
            or robot_receipt.get("runtimeReady") is not True
            or robot_receipt.get("runtimeState")
            not in {"READY", "POSITIONING", "COMPLETED"}
            or robot_receipt.get("motionAuthorized") is not False
            or not re.fullmatch(
                r"[0-9a-f]{32}", str(robot_receipt.get("runtimeInstanceId", ""))
            )
        ):
            raise ReleaseError("robot installation receipt does not match this release")
        try:
            runtime_status_sequence = int(robot_receipt["runtimeStatusSequence"])
        except (KeyError, TypeError, ValueError):
            raise ReleaseError("robot installation receipt has no runtimeStatusSequence")
        if runtime_status_sequence <= 0:
            raise ReleaseError("robot installation receipt status sequence is invalid")
        try:
            robot_activated_at = float(robot_receipt["activatedAt"])
        except (KeyError, TypeError, ValueError):
            raise ReleaseError("robot installation receipt has no activatedAt")
        if not math.isfinite(robot_activated_at) or robot_activated_at <= 0.0:
            raise ReleaseError("robot installation receipt activatedAt is invalid")
        try:
            runtime_observed_at = float(robot_receipt["runtimeObservedAt"])
        except (KeyError, TypeError, ValueError):
            raise ReleaseError("robot installation receipt has no runtimeObservedAt")
        if not math.isfinite(runtime_observed_at) or runtime_observed_at <= 0.0:
            raise ReleaseError("robot installation receipt runtimeObservedAt is invalid")
        static_commissioning = robot_receipt.get("staticCommissioning")
        static_receipt = (
            static_commissioning.get("receipt")
            if isinstance(static_commissioning, Mapping)
            else None
        )
        static_evaluation = (
            static_receipt.get("evaluation")
            if isinstance(static_receipt, Mapping)
            else None
        )
        if (
            not isinstance(static_commissioning, Mapping)
            or static_commissioning.get("required") is not True
            or static_commissioning.get("passed") is not True
            or static_commissioning.get("runtimeInstanceId")
            != robot_receipt.get("runtimeInstanceId")
            or static_commissioning.get("localizationAccuracyVerified") is not False
            or static_commissioning.get("motionCommandsAllowed") is not False
            or not isinstance(static_receipt, Mapping)
            or static_receipt.get("schema")
            != "go2.static_runtime_commissioning.v1"
            or static_receipt.get("receiptId")
            != static_commissioning.get("receiptId")
            or str(static_receipt.get("operator", "")).strip() != approved_by
            or static_receipt.get("siteId") != job["siteId"]
            or static_receipt.get("expectedMapVersion")
            != job["releaseVersionId"]
            or static_receipt.get("expectedManifestHash")
            != job["releaseManifestHash"]
            or static_receipt.get("readOnlyObservation") is not True
            or static_receipt.get("serviceCallsIssued") is not False
            or static_receipt.get("messagesPublished") is not False
            or static_receipt.get("outcome") != "passed"
            or not isinstance(static_evaluation, Mapping)
            or static_evaluation.get("passed") is not True
            or static_evaluation.get("errors") != []
            or static_evaluation.get("runtimeInstanceId")
            != robot_receipt.get("runtimeInstanceId")
            or static_evaluation.get("localizationAccuracyVerified") is not False
            or static_evaluation.get("motionCommandsAllowed") is not False
        ):
            raise ReleaseError(
                "robot installation receipt lacks exact static commissioning evidence"
            )
        raw_static_evidence = static_receipt.get("evidence")
        if not isinstance(raw_static_evidence, Mapping):
            raise ReleaseError("static commissioning receipt has no raw evidence")
        recomputed_static_evaluation = evaluate_static_runtime(
            raw_static_evidence,
            expected_map_version=job["releaseVersionId"],
            expected_manifest_hash=job["releaseManifestHash"],
        )
        if recomputed_static_evaluation != static_evaluation:
            raise ReleaseError(
                "static commissioning evaluation differs from its raw evidence"
            )
        try:
            static_payload = (
                json.dumps(
                    static_receipt,
                    ensure_ascii=False,
                    sort_keys=True,
                    indent=2,
                    allow_nan=False,
                )
                + "\n"
            ).encode("utf-8")
        except (TypeError, ValueError) as exc:
            raise ReleaseError(
                "static commissioning receipt is not canonical JSON"
            ) from exc
        static_receipt_hash = hashlib.sha256(static_payload).hexdigest()
        if static_commissioning.get("receiptSha256") != static_receipt_hash:
            raise ReleaseError("static commissioning receipt hash is invalid")
        try:
            static_started_at = float(static_receipt["startedAt"])
            static_completed_at = float(static_receipt["completedAt"])
        except (KeyError, TypeError, ValueError):
            raise ReleaseError("static commissioning receipt timestamps are invalid")
        if (
            not math.isfinite(static_started_at)
            or not math.isfinite(static_completed_at)
            or static_started_at < runtime_observed_at - 2.0
            or static_completed_at < static_started_at
        ):
            raise ReleaseError("static commissioning receipt is stale")
        normalized_receipt = dict(robot_receipt)
        receipt_hash = hashlib.sha256(_canonical_json(normalized_receipt)).hexdigest()
        _atomic_json(job_path.parent / "robot_activation.json", normalized_receipt)
        activation = self.map_store.activate(
            site_id=job["siteId"],
            version_id=job["releaseVersionId"],
            approved_by=approved_by,
            gates={name: True for name in ACTIVATION_GATES},
        )
        job["state"] = "active"
        job["activatedAt"] = activation["activatedAt"]
        job["robotActivatedAt"] = robot_activated_at
        job["robotActivationReceiptHash"] = receipt_hash
        job["staticCommissioningReceiptHash"] = static_receipt_hash
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return {
            **activation,
            "robotActivationReceiptHash": receipt_hash,
            "staticCommissioningReceiptHash": static_receipt_hash,
            "robotActivatedAt": robot_activated_at,
        }

    def cancel(self, job_id: str, *, cancelled_by: str, reason: str) -> Dict[str, Any]:
        job, job_path = self._job(job_id)
        if not str(cancelled_by).strip() or not str(reason).strip():
            raise ReleaseError("release cancellation requires operator and reason")
        if job["state"] == "active":
            raise ReleaseError("an active immutable release cannot be cancelled")
        if job["state"] == "cancelled":
            return job
        job["state"] = "cancelled"
        job["cancelledAt"] = time.time()
        job["cancelledBy"] = str(cancelled_by).strip()
        job["cancellationReason"] = str(reason).strip()
        job["updatedAt"] = time.time()
        _atomic_json(job_path, job)
        return job

    def status(self, job_id: str) -> Dict[str, Any]:
        job, _ = self._job(job_id)
        return job

    def _job(self, job_id: str) -> Tuple[Dict[str, Any], Path]:
        job_id = _identifier(job_id, "job_id")
        path = self.jobs_root / job_id / "job.json"
        return _read_json(path, "go2.release_job.v1"), path
