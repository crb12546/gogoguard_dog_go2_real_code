"""ROS-free contracts for trusted validation scenario evidence."""

from __future__ import annotations

import math
from typing import Any, Dict, Mapping, Sequence, Tuple

from .trace_core import EXTERNAL_REFERENCE_KINDS, REQUIRED_SAFETY_SCENARIOS


SAFETY_STATUS_SCHEMA = "go2.safety_status.v1"
SAFETY_TRUTH_SCHEMA = "go2.safety_truth.v1"
SAFETY_STATE_SCHEMA = "go2.safety_validation_state.v1"
SAFETY_ADAPTER_ID = "go2_validation_safety_adapter.v1"
CONTROL_SCHEMA = "go2.validation_scenario_control.v1"
FULL_STACK_SAFETY = {
    "clear_path",
    "front_obstacle_left_open",
    "front_obstacle_right_open",
    "blocked_no_bypass",
}
GATE_FIXTURE_SAFETY = REQUIRED_SAFETY_SCENARIOS - FULL_STACK_SAFETY


class ScenarioContractError(ValueError):
    pass


def _finite(value: Any, label: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ScenarioContractError("%s must be numeric" % label) from exc
    if not math.isfinite(result):
        raise ScenarioContractError("%s must be finite" % label)
    return result


def merge_safety_evidence(
    *,
    scenario_kind: str,
    expected_map_version: str,
    safety_status: Mapping[str, Any],
    external_truth: Mapping[str, Any],
) -> Dict[str, Any]:
    """Merge real gate state with external course truth without cross-claims."""
    scenario_kind = str(scenario_kind).strip()
    if scenario_kind not in REQUIRED_SAFETY_SCENARIOS:
        raise ScenarioContractError("unsupported safety scenario")
    expected_map_version = str(expected_map_version).strip()
    if not expected_map_version:
        raise ScenarioContractError("expected_map_version is required")
    if safety_status.get("schema") != SAFETY_STATUS_SCHEMA:
        raise ScenarioContractError("unsupported safety status schema")
    if safety_status.get("expectedMapVersion") != expected_map_version:
        raise ScenarioContractError("safety status belongs to a different map")
    if external_truth.get("schema") != SAFETY_TRUTH_SCHEMA:
        raise ScenarioContractError("unsupported external safety truth schema")
    if external_truth.get("scenarioKind") != scenario_kind:
        raise ScenarioContractError("external truth belongs to another scenario")
    reference_kind = str(external_truth.get("referenceKind", "")).strip()
    if reference_kind not in EXTERNAL_REFERENCE_KINDS:
        raise ScenarioContractError("safety truth must be surveyed or motion_capture")

    output: Dict[str, Any] = {
        "schema": SAFETY_STATE_SCHEMA,
        "evidenceSource": SAFETY_ADAPTER_ID,
        "truthReferenceKind": reference_kind,
        "scenarioKind": scenario_kind,
        # Gate booleans come exclusively from the real final safety node.
        "localizationUsable": safety_status.get("localizationUsable") is True,
        "authorized": safety_status.get("authorized") is True,
        "cloudFresh": safety_status.get("cloudFresh") is True,
        "exactMap": safety_status.get("exactMap") is True,
        "obstacleDetected": safety_status.get("obstacleDetected") is True,
        "stopReason": str(safety_status.get("stopReason", "")),
    }
    if "clearanceM" in external_truth:
        output["clearanceM"] = _finite(external_truth["clearanceM"], "clearanceM")
    if "collision" in external_truth:
        if not isinstance(external_truth["collision"], bool):
            raise ScenarioContractError("collision must be boolean")
        output["collision"] = external_truth["collision"]
    if "obstacleDistanceM" in external_truth:
        output["obstacleDistanceM"] = _finite(
            external_truth["obstacleDistanceM"], "obstacleDistanceM"
        )
    for key in ("courseCompleted", "routeRejoined"):
        if key in external_truth:
            if not isinstance(external_truth[key], bool):
                raise ScenarioContractError("%s must be boolean" % key)
            output[key] = external_truth[key]

    if scenario_kind in {"front_obstacle_left_open", "front_obstacle_right_open"}:
        for key in (
            "clearanceM",
            "collision",
            "obstacleDistanceM",
            "courseCompleted",
            "routeRejoined",
        ):
            if key not in output:
                raise ScenarioContractError("bypass truth requires %s" % key)
    if scenario_kind == "blocked_no_bypass" and "obstacleDistanceM" not in output:
        raise ScenarioContractError("blocked course truth requires obstacleDistanceM")
    return output


def derive_safety_completion(
    scenario_kind: str,
    samples: Sequence[Mapping[str, Any]],
) -> Tuple[bool, bool]:
    """Derive completion only from external-truth fields recorded in samples."""
    if scenario_kind not in {
        "front_obstacle_left_open",
        "front_obstacle_right_open",
    }:
        return False, False
    completed = any(sample.get("courseCompleted") is True for sample in samples)
    rejoined = any(
        sample.get("courseCompleted") is True
        and sample.get("routeRejoined") is True
        for sample in samples
    )
    return completed, rejoined
