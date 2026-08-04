"""Production promotion for independently validated mount calibration.

The promotion path accepts raw geometric observations, never caller-provided
pass/fail metrics.  It computes the gates, binds the exact measured solution
and coordinate contract, validates the runtime schema, and seals the result.
"""

from __future__ import annotations

import json
import math
import os
import re
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Mapping, Sequence

from go2_site_ops.calibration import MountCalibration
from go2_site_ops.coordinate_contract import ContractError, CoordinateContract

from .mount_calibration_solver import (
    SOLUTION_SCHEMA,
    CalibrationSolveError,
    _dependencies,
    _mean_rotation,
    _percentile,
    _quaternion_rotation,
    _rotation_angle,
    _sha256_file,
)


EVIDENCE_SCHEMA = "go2.mount_calibration_independent_observations.v1"
CALIBRATION_SCHEMA = "go2.mount_calibration.v2"
EXTRACTOR_NAME = "go2_mount_validation_extractor"
EXTRACTOR_VERSION = "1"
HEX_RE = re.compile(r"^[0-9a-f]{64}$")
IDENTITY_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,127}$")


class MountCalibrationValidationError(ValueError):
    """Raised when independent evidence cannot authorize production use."""


def _load_object(path: Path, label: str) -> Dict[str, Any]:
    try:
        value = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise MountCalibrationValidationError("cannot read %s: %s" % (label, exc))
    if not isinstance(value, dict):
        raise MountCalibrationValidationError("%s must be a JSON object" % label)
    return value


def _identity(value: Any, label: str) -> str:
    if not isinstance(value, str) or not IDENTITY_RE.fullmatch(value):
        raise MountCalibrationValidationError("%s is not a safe identity" % label)
    return value


def _operator(value: Any) -> str:
    if not isinstance(value, str) or not value.strip():
        raise MountCalibrationValidationError("validated_by is required")
    parsed = value.strip()
    if len(parsed) > 128 or any(
        character in parsed for character in ("/", "\\", "\x00", "\n", "\r")
    ):
        raise MountCalibrationValidationError("validated_by is not a safe operator name")
    return parsed


def _sha256(value: Any, label: str) -> str:
    if not isinstance(value, str) or not HEX_RE.fullmatch(value.lower()):
        raise MountCalibrationValidationError("%s is not a SHA-256 digest" % label)
    return value.lower()


def _finite_vector(value: Any, count: int, label: str) -> List[float]:
    if not isinstance(value, list) or len(value) != count:
        raise MountCalibrationValidationError(
            "%s must contain %d values" % (label, count)
        )
    try:
        parsed = [float(item) for item in value]
    except (TypeError, ValueError) as exc:
        raise MountCalibrationValidationError("%s must be numeric" % label) from exc
    if not all(math.isfinite(item) for item in parsed):
        raise MountCalibrationValidationError("%s must be finite" % label)
    return parsed


def _finite_nonnegative(value: Any, label: str) -> float:
    try:
        parsed = float(value)
    except (TypeError, ValueError) as exc:
        raise MountCalibrationValidationError("%s must be numeric" % label) from exc
    if not math.isfinite(parsed) or parsed < 0.0:
        raise MountCalibrationValidationError(
            "%s must be finite and non-negative" % label
        )
    return parsed


def _positive_integer(value: Any, label: str, minimum: int) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value < minimum:
        raise MountCalibrationValidationError(
            "%s must be at least %d" % (label, minimum)
        )
    return value


def _extractor(evidence: Mapping[str, Any]) -> Dict[str, str]:
    extractor = evidence.get("extractor")
    if not isinstance(extractor, dict):
        raise MountCalibrationValidationError("evidence extractor is missing")
    if extractor.get("name") != EXTRACTOR_NAME:
        raise MountCalibrationValidationError(
            "evidence was not produced by the locked extractor"
        )
    if str(extractor.get("version")) != EXTRACTOR_VERSION:
        raise MountCalibrationValidationError(
            "evidence extractor version is not supported"
        )
    point_source = extractor.get("pointCloudSource")
    pose_source = extractor.get("poseSource")
    if not isinstance(point_source, str) or not point_source.strip():
        raise MountCalibrationValidationError("extractor pointCloudSource is missing")
    if not isinstance(pose_source, str) or not pose_source.strip():
        raise MountCalibrationValidationError("extractor poseSource is missing")
    return {
        "name": EXTRACTOR_NAME,
        "version": EXTRACTOR_VERSION,
        "pointCloudSource": point_source.strip(),
        "poseSource": pose_source.strip(),
    }


def _ground_metrics(
    observations: Any,
    source_hashes: Sequence[str],
) -> Dict[str, Any]:
    np, _ = _dependencies()
    if not isinstance(observations, list) or len(observations) < 3:
        raise MountCalibrationValidationError(
            "ground validation needs at least three observations"
        )
    angles = []
    used_sources = set()
    for index, item in enumerate(observations):
        label = "groundObservations[%d]" % index
        if not isinstance(item, dict):
            raise MountCalibrationValidationError("%s must be an object" % label)
        source = _sha256(
            item.get("sourceCaptureSha256"),
            label + ".sourceCaptureSha256",
        )
        if source not in source_hashes:
            raise MountCalibrationValidationError(
                "%s references an undeclared source" % label
            )
        if source in used_sources:
            raise MountCalibrationValidationError(
                "ground observations must use independent sessions"
            )
        used_sources.add(source)
        normal = np.asarray(
            _finite_vector(item.get("normalBaseXyz"), 3, label + ".normalBaseXyz")
        )
        norm = float(np.linalg.norm(normal))
        if not 0.999 <= norm <= 1.001:
            raise MountCalibrationValidationError(
                "%s normal must be unit length" % label
            )
        _positive_integer(
            item.get("inlierPointCount"),
            label + ".inlierPointCount",
            5000,
        )
        fraction = _finite_nonnegative(
            item.get("inlierFraction"), label + ".inlierFraction"
        )
        if fraction < 0.25 or fraction > 1.0:
            raise MountCalibrationValidationError(
                "%s inlierFraction must be within [0.25, 1]" % label
            )
        rms = _finite_nonnegative(item.get("planeRmsM"), label + ".planeRmsM")
        if rms > 0.03:
            raise MountCalibrationValidationError(
                "%s plane RMS exceeds 3 cm" % label
            )
        cosine = min(1.0, max(-1.0, abs(float(normal[2]))))
        angles.append(math.degrees(math.acos(cosine)))
    residual = _percentile(angles, 95.0)
    if residual > 0.5:
        raise MountCalibrationValidationError(
            "ground-plane P95 residual exceeds 0.5 degrees"
        )
    return {
        "observationCount": len(observations),
        "sourceCount": len(used_sources),
        "residualP95Deg": residual,
        "residualMaxDeg": max(angles),
    }


def _fixed_structure_metrics(
    observations: Any,
    source_hashes: Sequence[str],
) -> Dict[str, Any]:
    np, _ = _dependencies()
    if not isinstance(observations, list):
        raise MountCalibrationValidationError(
            "fixedStructureObservations must be a list"
        )
    grouped: Dict[str, List[Dict[str, Any]]] = {}
    for index, item in enumerate(observations):
        label = "fixedStructureObservations[%d]" % index
        if not isinstance(item, dict):
            raise MountCalibrationValidationError("%s must be an object" % label)
        structure_id = _identity(
            item.get("structureId"), label + ".structureId"
        )
        source = _sha256(
            item.get("sourceCaptureSha256"),
            label + ".sourceCaptureSha256",
        )
        if source not in source_hashes:
            raise MountCalibrationValidationError(
                "%s references an undeclared source" % label
            )
        translation = _finite_vector(
            item.get("translationXyzM"), 3, label + ".translationXyzM"
        )
        quaternion = _finite_vector(
            item.get("rotationXyzw"), 4, label + ".rotationXyzw"
        )
        _positive_integer(
            item.get("supportPointCount"),
            label + ".supportPointCount",
            1000,
        )
        fit_rms = _finite_nonnegative(
            item.get("fitRmsM"), label + ".fitRmsM"
        )
        if fit_rms > 0.03:
            raise MountCalibrationValidationError(
                "%s fit RMS exceeds 3 cm" % label
            )
        try:
            rotation = _quaternion_rotation(quaternion)
        except CalibrationSolveError as exc:
            raise MountCalibrationValidationError(
                "%s has invalid rotation: %s" % (label, exc)
            )
        grouped.setdefault(structure_id, []).append(
            {
                "source": source,
                "translation": np.asarray(translation, dtype=float),
                "rotation": rotation,
            }
        )
    if len(grouped) < 2:
        raise MountCalibrationValidationError(
            "fixed validation needs at least two structures"
        )

    translation_residuals = []
    rotation_residuals = []
    structure_metrics = []
    all_sources = set()
    for structure_id, items in sorted(grouped.items()):
        sources = {item["source"] for item in items}
        if len(items) < 3 or len(sources) < 3 or len(sources) != len(items):
            raise MountCalibrationValidationError(
                "fixed structure %s needs one observation from each of three independent sessions"
                % structure_id
            )
        all_sources.update(sources)
        center = np.median(
            np.stack([item["translation"] for item in items]), axis=0
        )
        rotation_center = _mean_rotation([item["rotation"] for item in items])
        translations = [
            float(np.linalg.norm(item["translation"] - center)) for item in items
        ]
        rotations = [
            math.degrees(
                _rotation_angle(rotation_center.T @ item["rotation"])
            )
            for item in items
        ]
        translation_residuals.extend(translations)
        rotation_residuals.extend(rotations)
        structure_metrics.append(
            {
                "structureId": structure_id,
                "observationCount": len(items),
                "translationP95M": _percentile(translations, 95.0),
                "rotationP95Deg": _percentile(rotations, 95.0),
            }
        )
    translation_p95 = _percentile(translation_residuals, 95.0)
    rotation_p95 = _percentile(rotation_residuals, 95.0)
    if translation_p95 > 0.03:
        raise MountCalibrationValidationError(
            "fixed-structure translation P95 exceeds 3 cm"
        )
    if rotation_p95 > 1.0:
        raise MountCalibrationValidationError(
            "fixed-structure rotation P95 exceeds 1 degree"
        )
    return {
        "structureCount": len(grouped),
        "observationCount": len(observations),
        "sourceCount": len(all_sources),
        "translationP95M": translation_p95,
        "translationMaxM": max(translation_residuals),
        "rotationP95Deg": rotation_p95,
        "rotationMaxDeg": max(rotation_residuals),
        "structures": structure_metrics,
    }


def evaluate_independent_evidence(
    solution_path: Path,
    evidence_path: Path,
) -> Dict[str, Any]:
    solution_path = Path(solution_path)
    evidence_path = Path(evidence_path)
    solution = _load_object(solution_path, "measured solution")
    evidence = _load_object(evidence_path, "independent evidence")
    if (
        solution.get("schema") != SOLUTION_SCHEMA
        or solution.get("state") != "measured"
    ):
        raise MountCalibrationValidationError(
            "solution is not a measured mount calibration"
        )
    if solution.get("validation", {}).get("productionAuthorized") is not False:
        raise MountCalibrationValidationError(
            "measured solution has an invalid authorization state"
        )
    if evidence.get("schema") != EVIDENCE_SCHEMA:
        raise MountCalibrationValidationError(
            "independent evidence schema is not supported"
        )
    solution_hash = _sha256_file(solution_path)
    if (
        _sha256(evidence.get("solutionSha256"), "evidence.solutionSha256")
        != solution_hash
    ):
        raise MountCalibrationValidationError(
            "independent evidence belongs to another solution"
        )
    for field in ("robotId", "sensorId"):
        if _identity(evidence.get(field), "evidence.%s" % field) != _identity(
            solution.get(field), "solution.%s" % field
        ):
            raise MountCalibrationValidationError(
                "evidence %s does not match solution" % field
            )
    extractor = _extractor(evidence)
    sources_value = evidence.get("sourceCaptureSha256")
    if not isinstance(sources_value, list) or len(sources_value) < 3:
        raise MountCalibrationValidationError(
            "independent evidence needs at least three source captures"
        )
    sources = [_sha256(value, "sourceCaptureSha256") for value in sources_value]
    if len(sources) != len(set(sources)):
        raise MountCalibrationValidationError(
            "independent source captures must be distinct"
        )
    fit_sources = {str(run.get("captureSha256")) for run in solution.get("runs", [])}
    if fit_sources.intersection(sources):
        raise MountCalibrationValidationError(
            "fit captures cannot be reused as independent validation"
        )

    ground = _ground_metrics(evidence.get("groundObservations"), sources)
    fixed = _fixed_structure_metrics(
        evidence.get("fixedStructureObservations"), sources
    )
    return {
        "schema": "go2.mount_calibration_independent_result.v1",
        "passed": True,
        "solutionSha256": solution_hash,
        "evidenceSha256": _sha256_file(evidence_path),
        "robotId": solution["robotId"],
        "sensorId": solution["sensorId"],
        "extractor": extractor,
        "sourceCaptureSha256": sources,
        "ground": ground,
        "fixedStructures": fixed,
    }


def build_validated_calibration(
    *,
    solution_path: Path,
    evidence_path: Path,
    coordinate_contract_path: Path,
    calibration_id: str,
    validated_by: str,
) -> Dict[str, Any]:
    calibration_id = _identity(calibration_id, "calibration_id")
    validated_by = _operator(validated_by)
    solution = _load_object(Path(solution_path), "measured solution")
    evaluation = evaluate_independent_evidence(solution_path, evidence_path)
    try:
        contract = CoordinateContract.load(Path(coordinate_contract_path))
    except ContractError as exc:
        raise MountCalibrationValidationError(
            "coordinate contract is invalid: %s" % exc
        )
    runs = solution.get("runs")
    if not isinstance(runs, list) or len(runs) < 3:
        raise MountCalibrationValidationError(
            "solution does not contain three fitted runs"
        )
    solver_versions = {run["solver"]["libraryVersion"] for run in runs}
    solver_methods = {tuple(run["solver"]["methods"]) for run in runs}
    primary_methods = {run["solver"]["primaryMethod"] for run in runs}
    if (
        len(solver_versions) != 1
        or len(solver_methods) != 1
        or primary_methods != {"PARK"}
    ):
        raise MountCalibrationValidationError(
            "fitted runs do not share one locked solver configuration"
        )
    now = datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")
    payload: Dict[str, Any] = {
        "schema": CALIBRATION_SCHEMA,
        "calibration_id": calibration_id,
        "state": "validated",
        "coordinate_contract_id": contract.contract_id,
        "coordinate_contract_sha256": contract.digest,
        "robot_id": solution["robotId"],
        "sensor_id": solution["sensorId"],
        "measured_at": solution["generatedAt"],
        "method": solution["method"],
        "transform": solution["transform"],
        "provenance": {
            "solution_schema": SOLUTION_SCHEMA,
            "solution_sha256": evaluation["solutionSha256"],
            "capture_sha256": [run["captureSha256"] for run in runs],
            "clock_policy": (
                "affine source-to-host alignment plus angular correlation"
            ),
            "solver": {
                "library": "OpenCV",
                "version": next(iter(solver_versions)),
                "primary_method": "PARK",
                "methods": list(next(iter(solver_methods))),
            },
            "translation_survey": {
                "schema": solution["translationSurvey"]["schema"],
                "sha256": solution["translationSurvey"]["sha256"],
                "observation_count": solution["translationSurvey"][
                    "observationCount"
                ],
                "evidence_sha256": solution["translationSurvey"][
                    "evidenceSha256"
                ],
                "datum": solution["translationSurvey"]["datum"],
            },
        },
        "quality": {
            "translation_survey_repeat_p95_m": solution["quality"][
                "translationSurveyRepeatP95M"
            ],
            "translation_survey_uncertainty_m": solution["quality"][
                "translationSurveyUncertaintyM"
            ],
            "translation_survey_instrument_resolution_max_m": solution[
                "translationSurvey"
            ]["instrumentResolutionMaxM"],
            "trajectory_translation_xy_repeat_p95_m": solution["quality"][
                "trajectoryTranslationXyRepeatP95M"
            ],
            "trajectory_translation_xy_survey_residual_m": solution["quality"][
                "trajectoryTranslationXySurveyResidualM"
            ],
            "repeat_rotation_p95_deg": solution["quality"][
                "repeatRotationP95Deg"
            ],
            "holdout_rotation_p95_deg": solution["quality"][
                "maximumHoldoutRotationP95Deg"
            ],
            "rotation_axis_ratio": min(
                run["observability"]["rotationAxisRatio"] for run in runs
            ),
            "clock_residual_p95_ms": max(
                max(
                    run["clock"]["body"]["receiveResidualP95Ms"],
                    run["clock"]["lidar"]["receiveResidualP95Ms"],
                )
                for run in runs
            ),
            "time_alignment_correlation": min(
                run["clock"]["angularSpeedCorrelation"] for run in runs
            ),
        },
        "independent_validation": {
            "ground_plane_residual_deg": evaluation["ground"]["residualP95Deg"],
            "fixed_structure_translation_p95_m": evaluation["fixedStructures"][
                "translationP95M"
            ],
            "fixed_structure_rotation_p95_deg": evaluation["fixedStructures"][
                "rotationP95Deg"
            ],
            "evidence_sha256": evaluation["evidenceSha256"],
            "result": evaluation,
        },
        "approvals": {
            "validated_by": validated_by,
            "validated_at": now,
        },
    }
    try:
        MountCalibration.from_dict(
            payload, require_validated=True
        ).assert_compatible(
            contract,
            robot_id=solution["robotId"],
            sensor_id=solution["sensorId"],
            require_validated=True,
        )
    except ContractError as exc:
        raise MountCalibrationValidationError(
            "generated calibration violates runtime contract: %s" % exc
        )
    return payload


def write_validated_calibration(
    *,
    solution_path: Path,
    evidence_path: Path,
    coordinate_contract_path: Path,
    calibration_id: str,
    validated_by: str,
    output_path: Path,
) -> Dict[str, Any]:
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
    result = build_validated_calibration(
        solution_path=solution_path,
        evidence_path=evidence_path,
        coordinate_contract_path=coordinate_contract_path,
        calibration_id=calibration_id,
        validated_by=validated_by,
    )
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
