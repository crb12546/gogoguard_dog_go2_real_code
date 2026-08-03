"""Extract independent mount-validation observations from sealed clouds."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Any, Dict, List, Mapping, Sequence, Tuple

from .mount_calibration_solver import (
    _dependencies,
    _rotation_quaternion,
    _sha256_file,
)
from .mount_calibration_validation import (
    EVIDENCE_SCHEMA,
    EXTRACTOR_NAME,
    EXTRACTOR_VERSION,
    MountCalibrationValidationError,
)


PLAN_SCHEMA = "go2.mount_calibration_validation_plan.v1"


def _open3d():
    try:
        import open3d as o3d  # type: ignore
    except ImportError as exc:
        raise MountCalibrationValidationError(
            "mount validation extraction requires locked open3d==0.19.0"
        ) from exc
    if str(o3d.__version__) != "0.19.0":
        raise MountCalibrationValidationError(
            "mount validation extraction requires open3d==0.19.0"
        )
    return o3d


def _load_object(path: Path) -> Dict[str, Any]:
    try:
        value = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise MountCalibrationValidationError(
            "cannot read validation plan: %s" % exc
        )
    if not isinstance(value, dict) or value.get("schema") != PLAN_SCHEMA:
        raise MountCalibrationValidationError(
            "mount validation plan schema is not supported"
        )
    return value


def _sha256(value: Any, label: str) -> str:
    if (
        not isinstance(value, str)
        or len(value) != 64
        or any(character not in "0123456789abcdef" for character in value.lower())
    ):
        raise MountCalibrationValidationError("%s is not a SHA-256 digest" % label)
    return value.lower()


def _resolve_artifact(
    plan_path: Path,
    value: Any,
    expected_hash: Any,
    label: str,
) -> Path:
    if not isinstance(value, str) or not value.strip():
        raise MountCalibrationValidationError("%s path is missing" % label)
    supplied = Path(value)
    unresolved = supplied if supplied.is_absolute() else plan_path.parent / supplied
    if unresolved.is_symlink():
        raise MountCalibrationValidationError("%s cannot be a symlink" % label)
    path = unresolved.resolve()
    if not path.is_file():
        raise MountCalibrationValidationError("%s is not a regular file" % label)
    if path.stat().st_mode & 0o222:
        raise MountCalibrationValidationError("%s must be sealed read-only" % label)
    digest = _sha256(expected_hash, label + ".sha256")
    if _sha256_file(path) != digest:
        raise MountCalibrationValidationError("%s hash does not match" % label)
    return path


def _bounds(value: Any, label: str) -> Tuple[List[float], List[float]]:
    if not isinstance(value, dict):
        raise MountCalibrationValidationError("%s must be an object" % label)
    parsed = []
    for key in ("min", "max"):
        vector = value.get(key)
        if not isinstance(vector, list) or len(vector) != 3:
            raise MountCalibrationValidationError(
                "%s.%s must contain three values" % (label, key)
            )
        try:
            numbers = [float(item) for item in vector]
        except (TypeError, ValueError) as exc:
            raise MountCalibrationValidationError(
                "%s.%s must be numeric" % (label, key)
            ) from exc
        if not all(math.isfinite(item) for item in numbers):
            raise MountCalibrationValidationError(
                "%s.%s must be finite" % (label, key)
            )
        parsed.append(numbers)
    if any(low >= high for low, high in zip(parsed[0], parsed[1])):
        raise MountCalibrationValidationError("%s bounds are empty" % label)
    return parsed[0], parsed[1]


def _identity(value: Any, label: str) -> str:
    if (
        not isinstance(value, str)
        or not value
        or len(value) > 128
        or any(character in value for character in ("/", "\\", "\x00"))
    ):
        raise MountCalibrationValidationError("%s is not a safe identity" % label)
    return value


def _read_cloud(path: Path):
    o3d = _open3d()
    cloud = o3d.io.read_point_cloud(
        str(path),
        remove_nan_points=True,
        remove_infinite_points=True,
    )
    if cloud.is_empty():
        raise MountCalibrationValidationError("point cloud is empty: %s" % path)
    return cloud


def _crop_points(cloud, bounds: Tuple[Sequence[float], Sequence[float]], label: str):
    np, _ = _dependencies()
    points = np.asarray(cloud.points, dtype=float)
    minimum = np.asarray(bounds[0], dtype=float)
    maximum = np.asarray(bounds[1], dtype=float)
    keep = np.all((points >= minimum) & (points <= maximum), axis=1)
    selected = points[keep]
    if len(selected) < 1000:
        raise MountCalibrationValidationError(
            "%s contains fewer than 1000 points" % label
        )
    return selected


def _fit_ground(points) -> Dict[str, Any]:
    np, _ = _dependencies()
    selected = np.asarray(points, dtype=float)
    original_count = len(selected)
    for _ in range(4):
        center = np.mean(selected, axis=0)
        _, _, right = np.linalg.svd(selected - center, full_matrices=False)
        normal = right[-1]
        if normal[2] < 0.0:
            normal *= -1.0
        residuals = np.abs((selected - center) @ normal)
        median = float(np.median(residuals))
        threshold = max(0.008, min(0.03, 4.0 * 1.4826 * median))
        updated = selected[residuals <= threshold]
        if len(updated) < 5000:
            raise MountCalibrationValidationError(
                "ground fit has fewer than 5000 robust inliers"
            )
        if len(updated) == len(selected):
            break
        selected = updated
    center = np.mean(selected, axis=0)
    _, _, right = np.linalg.svd(selected - center, full_matrices=False)
    normal = right[-1]
    if normal[2] < 0.0:
        normal *= -1.0
    residuals = (selected - center) @ normal
    rms = float(math.sqrt(float(np.mean(residuals * residuals))))
    return {
        "normalBaseXyz": [float(value) for value in normal],
        "inlierPointCount": int(len(selected)),
        "inlierFraction": float(len(selected) / original_count),
        "planeRmsM": rms,
    }


def _cloud_from_points(points):
    o3d = _open3d()
    np, _ = _dependencies()
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(np.asarray(points, dtype=float))
    cloud = cloud.voxel_down_sample(0.03)
    if len(cloud.points) < 300:
        raise MountCalibrationValidationError(
            "fixed-structure crop has fewer than 300 downsampled points"
        )
    cloud.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=0.15, max_nn=40)
    )
    return cloud


def _register_structure(source, target) -> Dict[str, Any]:
    o3d = _open3d()
    np, _ = _dependencies()
    result = o3d.pipelines.registration.registration_icp(
        source,
        target,
        0.15,
        np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(
            relative_fitness=1.0e-7,
            relative_rmse=1.0e-7,
            max_iteration=80,
        ),
    )
    if float(result.fitness) < 0.50:
        raise MountCalibrationValidationError(
            "fixed-structure ICP fitness is below 0.50"
        )
    transform = np.asarray(result.transformation, dtype=float)
    return {
        "translationXyzM": [float(value) for value in transform[:3, 3]],
        "rotationXyzw": _rotation_quaternion(transform[:3, :3]),
        "fitRmsM": float(result.inlier_rmse),
        "icpFitness": float(result.fitness),
    }


def extract_validation_observations(plan_path: Path) -> Dict[str, Any]:
    plan_path = Path(plan_path).resolve()
    if plan_path.stat().st_mode & 0o222:
        raise MountCalibrationValidationError(
            "validation plan must be sealed read-only"
        )
    plan = _load_object(plan_path)
    solution_info = plan.get("solution")
    if not isinstance(solution_info, dict):
        raise MountCalibrationValidationError("validation plan solution is missing")
    solution_path = _resolve_artifact(
        plan_path,
        solution_info.get("path"),
        solution_info.get("sha256"),
        "solution",
    )
    solution = json.loads(solution_path.read_text(encoding="utf-8"))
    if not isinstance(solution, dict) or solution.get("state") != "measured":
        raise MountCalibrationValidationError("plan solution is not measured")
    sessions_value = plan.get("sessions")
    if not isinstance(sessions_value, list) or len(sessions_value) < 3:
        raise MountCalibrationValidationError(
            "validation plan needs at least three independent sessions"
        )
    ground_bounds = _bounds(plan.get("groundCropBase"), "groundCropBase")
    structures_value = plan.get("fixedStructures")
    if not isinstance(structures_value, list) or len(structures_value) < 2:
        raise MountCalibrationValidationError(
            "validation plan needs at least two fixed structures"
        )
    structures = []
    seen_structure_ids = set()
    for index, item in enumerate(structures_value):
        if not isinstance(item, dict):
            raise MountCalibrationValidationError(
                "fixedStructures[%d] must be an object" % index
            )
        structure_id = _identity(
            item.get("structureId"), "fixedStructures[%d].structureId" % index
        )
        if structure_id in seen_structure_ids:
            raise MountCalibrationValidationError("fixed structure ids must be unique")
        seen_structure_ids.add(structure_id)
        structures.append(
            {
                "structureId": structure_id,
                "bounds": _bounds(
                    item.get("boundsValidationWorld"),
                    "fixedStructures[%d].boundsValidationWorld" % index,
                ),
            }
        )

    sessions = []
    source_hashes = []
    for index, item in enumerate(sessions_value):
        label = "sessions[%d]" % index
        if not isinstance(item, dict):
            raise MountCalibrationValidationError("%s must be an object" % label)
        source = _sha256(item.get("sourceCaptureSha256"), label + ".sourceCaptureSha256")
        source_hashes.append(source)
        base_info = item.get("baseCloud")
        world_info = item.get("registeredCloud")
        if not isinstance(base_info, dict) or not isinstance(world_info, dict):
            raise MountCalibrationValidationError(
                "%s must bind baseCloud and registeredCloud" % label
            )
        sessions.append(
            {
                "source": source,
                "basePath": _resolve_artifact(
                    plan_path,
                    base_info.get("path"),
                    base_info.get("sha256"),
                    label + ".baseCloud",
                ),
                "worldPath": _resolve_artifact(
                    plan_path,
                    world_info.get("path"),
                    world_info.get("sha256"),
                    label + ".registeredCloud",
                ),
            }
        )
    if len(source_hashes) != len(set(source_hashes)):
        raise MountCalibrationValidationError(
            "validation source captures must be distinct"
        )

    base_clouds = [_read_cloud(item["basePath"]) for item in sessions]
    world_clouds = [_read_cloud(item["worldPath"]) for item in sessions]
    ground_observations = []
    for session, cloud in zip(sessions, base_clouds):
        observation = _fit_ground(
            _crop_points(cloud, ground_bounds, "ground crop")
        )
        observation["sourceCaptureSha256"] = session["source"]
        ground_observations.append(observation)

    fixed_observations = []
    for structure in structures:
        cropped = [
            _crop_points(
                cloud,
                structure["bounds"],
                "fixed structure %s" % structure["structureId"],
            )
            for cloud in world_clouds
        ]
        clouds = [_cloud_from_points(points) for points in cropped]
        target = clouds[0]
        for index, (session, cloud, raw_points) in enumerate(
            zip(sessions, clouds, cropped)
        ):
            registration = (
                {
                    "translationXyzM": [0.0, 0.0, 0.0],
                    "rotationXyzw": [0.0, 0.0, 0.0, 1.0],
                    "fitRmsM": 0.0,
                    "icpFitness": 1.0,
                }
                if index == 0
                else _register_structure(cloud, target)
            )
            fixed_observations.append(
                {
                    "structureId": structure["structureId"],
                    "sourceCaptureSha256": session["source"],
                    "supportPointCount": int(len(raw_points)),
                    **registration,
                }
            )
    pose_source = plan.get("poseSource")
    if not isinstance(pose_source, str) or not pose_source.strip():
        raise MountCalibrationValidationError("validation plan poseSource is missing")
    return {
        "schema": EVIDENCE_SCHEMA,
        "validationPlanSha256": _sha256_file(plan_path),
        "solutionSha256": _sha256_file(solution_path),
        "robotId": solution["robotId"],
        "sensorId": solution["sensorId"],
        "extractor": {
            "name": EXTRACTOR_NAME,
            "version": EXTRACTOR_VERSION,
            "pointCloudSource": (
                "hash-bound base-frame and independently registered PCD/PLY"
            ),
            "poseSource": pose_source.strip(),
            "open3dVersion": "0.19.0",
            "groundMethod": "iteratively robust SVD plane fit",
            "fixedStructureMethod": "Open3D point-to-plane ICP",
        },
        "sourceCaptureSha256": source_hashes,
        "groundObservations": ground_observations,
        "fixedStructureObservations": fixed_observations,
        "sourceArtifacts": [
            {
                "sourceCaptureSha256": session["source"],
                "baseCloudSha256": _sha256_file(session["basePath"]),
                "registeredCloudSha256": _sha256_file(session["worldPath"]),
            }
            for session in sessions
        ],
    }


def write_validation_observations(plan_path: Path, output_path: Path) -> Dict[str, Any]:
    output_path = Path(output_path)
    checksum_path = output_path.with_name(output_path.name + ".sha256")
    temporary = output_path.with_name(".%s.inprogress" % output_path.name)
    checksum_temporary = checksum_path.with_name(
        ".%s.inprogress" % checksum_path.name
    )
    for path in (output_path, checksum_path, temporary, checksum_temporary):
        if path.exists():
            raise MountCalibrationValidationError(
                "output already exists: %s" % path
            )
    result = extract_validation_observations(plan_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with temporary.open("x", encoding="utf-8") as handle:
        json.dump(result, handle, ensure_ascii=False, sort_keys=True, indent=2)
        handle.write("\n")
        handle.flush()
        os.fsync(handle.fileno())
    temporary.replace(output_path)
    output_path.chmod(0o444)
    checksum = _sha256_file(output_path)
    with checksum_temporary.open("x", encoding="ascii") as handle:
        handle.write("%s  %s\n" % (checksum, output_path.name))
        handle.flush()
        os.fsync(handle.fileno())
    checksum_temporary.replace(checksum_path)
    checksum_path.chmod(0o444)
    return result
