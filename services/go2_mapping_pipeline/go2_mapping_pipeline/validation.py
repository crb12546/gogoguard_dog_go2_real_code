"""Deterministic evaluation of recorded localization/navigation/safety replays.

ROS launch files produce traces.  This module independently evaluates those
traces and writes evidence; it never accepts a producer's own ``passed`` flag
as proof.  Position accuracy requires surveyed or motion-capture reference.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

from go2_site_ops.route_contract import Route, parse_route

from .release import ReleaseError, _atomic_json, _read_json


VALIDATOR_VERSION = "go2-replay-evaluator-v1"
EXTERNAL_REFERENCE_KINDS = {"surveyed", "motion_capture"}
SAFETY_ADAPTER_ID = "go2_validation_safety_adapter.v1"


@dataclass(frozen=True)
class ValidationPolicy:
    minimum_localization_scenarios: int = 6
    minimum_initialization_success: float = 1.0
    maximum_initialization_time_s: float = 5.0
    minimum_start_offset_coverage_m: float = 2.0
    minimum_start_yaw_coverage_deg: float = 90.0
    maximum_position_error_p95_m: float = 0.15
    maximum_yaw_error_p95_deg: float = 2.0
    minimum_tracking_availability: float = 0.995
    maximum_tracking_outage_s: float = 1.0
    minimum_localization_accuracy_samples: int = 12
    minimum_relocalization_scenarios: int = 1
    maximum_relocalization_time_s: float = 15.0
    maximum_relocalized_position_error_m: float = 0.20
    maximum_relocalized_yaw_error_deg: float = 3.0
    maximum_route_cross_track_p95_m: float = 0.15
    maximum_route_cross_track_m: float = 0.35
    maximum_route_yaw_error_p95_deg: float = 5.0
    maximum_route_yaw_error_deg: float = 15.0
    maximum_route_endpoint_error_m: float = 0.50
    minimum_route_reference_samples: int = 3
    maximum_route_reference_spacing_m: float = 5.0
    maximum_route_backtrack_step_m: float = 0.50
    maximum_route_reference_speed_mps: float = 0.65
    maximum_gate_stop_latency_s: float = 0.25
    minimum_bypass_clearance_m: float = 0.35
    maximum_bypass_reaction_latency_s: float = 0.75
    maximum_bypass_stopped_duration_s: float = 1.0
    maximum_planar_speed_mps: float = 0.50
    maximum_planar_acceleration_mps2: float = 1.20
    maximum_yaw_acceleration_radps2: float = 1.50
    maximum_navigation_cpu_p95_percent: float = 35.0
    maximum_navigation_memory_mib: float = 1200.0


def _finite(value: Any, label: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        raise ReleaseError("%s must be numeric" % label)
    if not math.isfinite(result):
        raise ReleaseError("%s must be finite" % label)
    return result


def _percentile(values: Sequence[float], percentile: float) -> float:
    if not values:
        raise ReleaseError("cannot calculate a percentile from no samples")
    ordered = sorted(float(value) for value in values)
    rank = (len(ordered) - 1) * percentile
    lower = int(math.floor(rank))
    upper = int(math.ceil(rank))
    if lower == upper:
        return ordered[lower]
    fraction = rank - lower
    return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction


def _yaw_error_deg(first: float, second: float) -> float:
    delta = (first - second + math.pi) % (2.0 * math.pi) - math.pi
    return abs(math.degrees(delta))


def _pose(payload: Any, label: str) -> Tuple[float, float, float]:
    if not isinstance(payload, Mapping):
        raise ReleaseError("%s must be an object" % label)
    return (
        _finite(payload.get("x"), label + ".x"),
        _finite(payload.get("y"), label + ".y"),
        _finite(payload.get("yaw"), label + ".yaw"),
    )


def _samples(payload: Any, label: str) -> List[Mapping[str, Any]]:
    if not isinstance(payload, list) or not payload:
        raise ReleaseError("%s must be a non-empty array" % label)
    if any(not isinstance(sample, Mapping) for sample in payload):
        raise ReleaseError("%s contains a non-object sample" % label)
    ordered = sorted(payload, key=lambda sample: _finite(sample.get("timestamp"), label + ".timestamp"))
    stamps = [_finite(sample.get("timestamp"), label + ".timestamp") for sample in ordered]
    if any(right <= left for left, right in zip(stamps[:-1], stamps[1:])):
        raise ReleaseError("%s timestamps must be strictly increasing" % label)
    return ordered


def _maximum_false_duration(samples: Sequence[Mapping[str, Any]], field: str) -> float:
    start = None
    maximum = 0.0
    for sample in samples:
        stamp = float(sample["timestamp"])
        if sample.get(field) is True:
            if start is not None:
                maximum = max(maximum, stamp - start)
                start = None
        elif start is None:
            start = stamp
    if start is not None:
        maximum = max(maximum, float(samples[-1]["timestamp"]) - start)
    return maximum


def _point_segment_metrics(
    x: float,
    y: float,
    start: Tuple[float, float],
    end: Tuple[float, float],
) -> Tuple[float, float]:
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length2 = dx * dx + dy * dy
    if length2 <= 1.0e-12:
        return math.hypot(x - start[0], y - start[1]), 0.0
    fraction = max(0.0, min(1.0, ((x - start[0]) * dx + (y - start[1]) * dy) / length2))
    projected = (start[0] + fraction * dx, start[1] + fraction * dy)
    return math.hypot(x - projected[0], y - projected[1]), fraction * math.sqrt(length2)


def _route_projection(
    route: Route,
    x: float,
    y: float,
    reference_yaw: Optional[float] = None,
) -> Tuple[float, float, float]:
    best_distance = float("inf")
    best_progress = 0.0
    best_yaw = route.waypoints[0].yaw
    best_heading_error = float("inf")
    progress = 0.0
    for start, end in zip(route.waypoints[:-1], route.waypoints[1:]):
        segment_length = math.hypot(end.x - start.x, end.y - start.y)
        distance, segment_progress = _point_segment_metrics(
            x,
            y,
            (start.x, start.y),
            (end.x, end.y),
        )
        fraction = (
            segment_progress / segment_length
            if segment_length > 1.0e-12
            else 0.0
        )
        yaw_delta = math.atan2(
            math.sin(end.yaw - start.yaw),
            math.cos(end.yaw - start.yaw),
        )
        candidate_yaw = start.yaw + fraction * yaw_delta
        heading_error = (
            _yaw_error_deg(reference_yaw, candidate_yaw)
            if reference_yaw is not None
            else 0.0
        )
        if (
            distance < best_distance - 0.05
            or (
                abs(distance - best_distance) <= 0.05
                and heading_error < best_heading_error
            )
        ):
            best_distance = distance
            best_progress = progress + segment_progress
            best_yaw = candidate_yaw
            best_heading_error = heading_error
        progress += segment_length
    return best_distance, best_progress, best_yaw


def evaluate_review(
    audit: Mapping[str, Any],
    *,
    replay_dataset_hash: str,
) -> Dict[str, Any]:
    summary = audit.get("summary")
    passed = (
        isinstance(summary, Mapping)
        and summary.get("pending") == 0
        and summary.get("deferred") == 0
    )
    return {
        "schema": "go2.validation_evidence.v1",
        "gate": "reviewComplete",
        "passed": passed,
        "toolVersion": VALIDATOR_VERSION,
        "replayDatasetHash": replay_dataset_hash,
        "reviewAuditHash": audit.get("auditHash"),
        "metrics": {
            "total": summary.get("total") if isinstance(summary, Mapping) else None,
            "pending": summary.get("pending") if isinstance(summary, Mapping) else None,
            "deferred": summary.get("deferred") if isinstance(summary, Mapping) else None,
        },
        "failures": [] if passed else ["field_facts_are_incomplete_or_deferred"],
    }


def evaluate_localization(
    trace: Mapping[str, Any],
    *,
    localization_map_hash: str,
    replay_dataset_hash: str,
    expected_start_pose: Optional[Sequence[float]] = None,
    policy: ValidationPolicy = ValidationPolicy(),
) -> Dict[str, Any]:
    if trace.get("schema") != "go2.localization_replay_trace.v1":
        raise ReleaseError("unsupported localization replay trace schema")
    if trace.get("localizationMapHash") != localization_map_hash:
        raise ReleaseError("localization trace used a different candidate map")
    if trace.get("referenceKind") not in EXTERNAL_REFERENCE_KINDS:
        raise ReleaseError("localization accuracy requires surveyed or motion-capture reference")
    scenarios = trace.get("scenarios")
    if not isinstance(scenarios, list):
        raise ReleaseError("localization trace has no scenarios")
    position_errors: List[float] = []
    yaw_errors: List[float] = []
    all_samples: List[Mapping[str, Any]] = []
    initialization_times: List[float] = []
    initialized = 0
    start_offsets: List[float] = []
    start_yaws: List[float] = []
    maximum_outage = 0.0
    placement_count = 0
    recovery_count = 0
    recovery_times: List[float] = []
    recovered_position_errors: List[float] = []
    recovered_yaw_errors: List[float] = []
    scenario_ids = set()
    expected_start = (
        _pose(
            {"x": expected_start_pose[0], "y": expected_start_pose[1], "yaw": expected_start_pose[2]},
            "expected start pose",
        )
        if expected_start_pose is not None and len(expected_start_pose) == 3
        else None
    )
    if expected_start is not None:
        recorded_expected = _pose(trace.get("expectedStart"), "trace expectedStart")
        if any(abs(recorded_expected[index] - expected_start[index]) > 1.0e-9 for index in range(3)):
            raise ReleaseError("localization trace expected start differs from the release route")
    for index, scenario in enumerate(scenarios):
        if not isinstance(scenario, Mapping):
            raise ReleaseError("localization scenario is not an object")
        scenario_id = str(scenario.get("scenarioId", "")).strip()
        if not scenario_id or scenario_id in scenario_ids:
            raise ReleaseError("localization scenarioId is missing or duplicated")
        scenario_ids.add(scenario_id)
        purpose = str(scenario.get("purpose", "")).strip()
        if purpose not in {"placement", "loss_recovery"}:
            raise ReleaseError("localization scenario purpose is invalid")
        reported_offset = abs(_finite(scenario.get("startOffsetM"), "startOffsetM"))
        reported_yaw = abs(_finite(scenario.get("startYawErrorDeg"), "startYawErrorDeg"))
        start_reference = None
        if expected_start is not None:
            start_reference = _pose(scenario.get("startReference"), "startReference")
            calculated_offset = math.hypot(
                start_reference[0] - expected_start[0],
                start_reference[1] - expected_start[1],
            )
            calculated_yaw = _yaw_error_deg(start_reference[2], expected_start[2])
            if abs(reported_offset - calculated_offset) > 1.0e-6 or abs(reported_yaw - calculated_yaw) > 1.0e-6:
                raise ReleaseError("localization start coverage was not derived from external reference")
        duration = _finite(scenario.get("initializationTimeS"), "initializationTimeS")
        legacy_samples = scenario.get("samples")
        tracking_samples = _samples(
            scenario.get("trackingSamples", legacy_samples),
            "localization scenario %d tracking samples" % index,
        )
        accuracy_samples = _samples(
            scenario.get("accuracySamples", legacy_samples),
            "localization scenario %d accuracy samples" % index,
        )
        if start_reference is not None:
            first_reference = _pose(
                accuracy_samples[0].get("reference"),
                "first localization accuracy reference",
            )
            if any(
                abs(first_reference[axis] - start_reference[axis]) > 1.0e-6
                for axis in range(3)
            ):
                raise ReleaseError(
                    "localization startReference differs from the first external sample"
                )
        if purpose == "placement":
            placement_count += 1
            start_offsets.append(reported_offset)
            start_yaws.append(reported_yaw)
            initialization_times.append(duration)
            if scenario.get("initialized") is True:
                initialized += 1
            maximum_outage = max(
                maximum_outage,
                _maximum_false_duration(tracking_samples, "usable"),
            )
            all_samples.extend(tracking_samples)
        else:
            recovery_count += 1
            tracking_before_loss = False
            lost_at = None
            restored_at = None
            for sample in tracking_samples:
                stamp = float(sample["timestamp"])
                state = str(sample.get("state", ""))
                usable = sample.get("usable") is True
                if usable and state == "TRACKING":
                    if lost_at is not None:
                        restored_at = stamp
                        break
                    tracking_before_loss = True
                elif tracking_before_loss and not usable and state == "LOST":
                    lost_at = stamp
            if lost_at is not None and restored_at is not None:
                recovery_times.append(restored_at - lost_at)
                post_recovery = next(
                    (
                        sample
                        for sample in accuracy_samples
                        if float(sample["timestamp"]) >= restored_at
                    ),
                    None,
                )
                if post_recovery is not None:
                    estimate = _pose(
                        post_recovery.get("estimate"),
                        "relocalized estimate",
                    )
                    reference = _pose(
                        post_recovery.get("reference"),
                        "relocalized reference",
                    )
                    recovered_position_errors.append(
                        math.hypot(
                            estimate[0] - reference[0],
                            estimate[1] - reference[1],
                        )
                    )
                    recovered_yaw_errors.append(
                        _yaw_error_deg(estimate[2], reference[2])
                    )
        for sample in accuracy_samples:
            estimate = _pose(sample.get("estimate"), "estimate")
            reference = _pose(sample.get("reference"), "reference")
            position_errors.append(math.hypot(estimate[0] - reference[0], estimate[1] - reference[1]))
            yaw_errors.append(_yaw_error_deg(estimate[2], reference[2]))
    scenario_count = len(scenarios)
    success_rate = initialized / float(placement_count) if placement_count else 0.0
    availability = (
        sum(sample.get("usable") is True for sample in all_samples) / float(len(all_samples))
        if all_samples else 0.0
    )
    metrics = {
        "scenarioCount": scenario_count,
        "placementScenarioCount": placement_count,
        "lossRecoveryScenarioCount": recovery_count,
        "initializationSuccessRate": success_rate,
        "maximumInitializationTimeS": max(initialization_times) if initialization_times else None,
        "maximumStartOffsetM": max(start_offsets) if start_offsets else 0.0,
        "maximumStartYawErrorDeg": max(start_yaws) if start_yaws else 0.0,
        "positionErrorP95M": _percentile(position_errors, 0.95) if position_errors else None,
        "yawErrorP95Deg": _percentile(yaw_errors, 0.95) if yaw_errors else None,
        "trackingAvailability": availability,
        "maximumTrackingOutageS": maximum_outage,
        "sampleCount": len(all_samples),
        "accuracySampleCount": len(position_errors),
        "successfulRelocalizationCount": len(recovery_times),
        "maximumRelocalizationTimeS": max(recovery_times) if recovery_times else None,
        "maximumRelocalizedPositionErrorM": (
            max(recovered_position_errors) if recovered_position_errors else None
        ),
        "maximumRelocalizedYawErrorDeg": (
            max(recovered_yaw_errors) if recovered_yaw_errors else None
        ),
        "referenceKind": trace.get("referenceKind"),
    }
    checks = {
        "enoughScenarios": placement_count >= policy.minimum_localization_scenarios,
        "initializationSuccess": success_rate >= policy.minimum_initialization_success,
        "initializationTime": bool(initialization_times) and max(initialization_times) <= policy.maximum_initialization_time_s,
        "startOffsetCoverage": bool(start_offsets) and max(start_offsets) >= policy.minimum_start_offset_coverage_m,
        "startYawCoverage": bool(start_yaws) and max(start_yaws) >= policy.minimum_start_yaw_coverage_deg,
        "positionAccuracy": bool(position_errors) and metrics["positionErrorP95M"] <= policy.maximum_position_error_p95_m,
        "yawAccuracy": bool(yaw_errors) and metrics["yawErrorP95Deg"] <= policy.maximum_yaw_error_p95_deg,
        "trackingAvailability": availability >= policy.minimum_tracking_availability,
        "trackingOutage": maximum_outage <= policy.maximum_tracking_outage_s,
        "enoughAccuracySamples": len(position_errors) >= policy.minimum_localization_accuracy_samples,
        "lossRecoveryScenarios": recovery_count >= policy.minimum_relocalization_scenarios,
        "relocalizationSucceeded": len(recovery_times) >= recovery_count and recovery_count > 0,
        "relocalizationTime": bool(recovery_times) and max(recovery_times) <= policy.maximum_relocalization_time_s,
        "relocalizedPositionAccuracy": bool(recovered_position_errors) and max(recovered_position_errors) <= policy.maximum_relocalized_position_error_m,
        "relocalizedYawAccuracy": bool(recovered_yaw_errors) and max(recovered_yaw_errors) <= policy.maximum_relocalized_yaw_error_deg,
    }
    return {
        "schema": "go2.validation_evidence.v1",
        "gate": "localizationValidated",
        "passed": all(checks.values()),
        "toolVersion": VALIDATOR_VERSION,
        "replayDatasetHash": replay_dataset_hash,
        "localizationMapHash": localization_map_hash,
        "metrics": metrics,
        "thresholds": policy.__dict__,
        "checks": checks,
        "failures": [name for name, passed in checks.items() if not passed],
    }


def evaluate_route(
    trace: Mapping[str, Any],
    *,
    route_payload: Mapping[str, Any],
    route_hash: str,
    replay_dataset_hash: str,
    policy: ValidationPolicy = ValidationPolicy(),
) -> Dict[str, Any]:
    if trace.get("schema") != "go2.route_replay_trace.v1":
        raise ReleaseError("unsupported route replay trace schema")
    if trace.get("routeHash") != route_hash:
        raise ReleaseError("route trace used a different route")
    if trace.get("referenceKind") not in EXTERNAL_REFERENCE_KINDS:
        raise ReleaseError("route accuracy requires surveyed or motion-capture reference")
    route = parse_route(route_payload)
    samples = _samples(trace.get("samples"), "route samples")
    cross_track = []
    progress = []
    yaw_errors = []
    references = []
    for sample in samples:
        reference = _pose(sample.get("reference"), "route reference")
        distance, along, route_yaw = _route_projection(
            route,
            reference[0],
            reference[1],
            reference[2],
        )
        cross_track.append(distance)
        progress.append(along)
        yaw_errors.append(_yaw_error_deg(reference[2], route_yaw))
        references.append(reference)
    backtrack_steps = [
        max(0.0, left - right)
        for left, right in zip(progress[:-1], progress[1:])
    ]
    reference_speeds = []
    observed_travel = 0.0
    for left_sample, right_sample, left_pose, right_pose in zip(
        samples[:-1],
        samples[1:],
        references[:-1],
        references[1:],
    ):
        distance = math.hypot(
            right_pose[0] - left_pose[0],
            right_pose[1] - left_pose[1],
        )
        observed_travel += distance
        elapsed = float(right_sample["timestamp"]) - float(left_sample["timestamp"])
        reference_speeds.append(distance / elapsed)
    start = route.waypoints[0]
    end = route.waypoints[-1]
    first = _pose(samples[0].get("reference"), "first route reference")
    last = _pose(samples[-1].get("reference"), "last route reference")
    start_error = math.hypot(first[0] - start.x, first[1] - start.y)
    end_error = math.hypot(last[0] - end.x, last[1] - end.y)
    ordered_progress = sorted([0.0, route.length_m, *progress])
    maximum_reference_spacing = max(
        right - left
        for left, right in zip(ordered_progress[:-1], ordered_progress[1:])
    )
    required_reference_samples = max(
        policy.minimum_route_reference_samples,
        int(math.ceil(route.length_m / policy.maximum_route_reference_spacing_m)) + 1,
    )
    metrics = {
        "sampleCount": len(samples),
        "requiredReferenceSampleCount": required_reference_samples,
        "maximumReferenceSpacingM": maximum_reference_spacing,
        "crossTrackP95M": _percentile(cross_track, 0.95),
        "maximumCrossTrackM": max(cross_track),
        "yawErrorP95Deg": _percentile(yaw_errors, 0.95),
        "maximumYawErrorDeg": max(yaw_errors),
        "maximumBacktrackStepM": max(backtrack_steps, default=0.0),
        "cumulativeBacktrackM": sum(backtrack_steps),
        "maximumReferenceSpeedMps": max(reference_speeds, default=0.0),
        "observedTravelDistanceM": observed_travel,
        "startErrorM": start_error,
        "endErrorM": end_error,
        "maximumRouteProgressM": max(progress),
        "routeLengthM": route.length_m,
        "referenceKind": trace.get("referenceKind"),
    }
    checks = {
        "completed": trace.get("completed") is True,
        "enoughReferenceSamples": len(samples) >= required_reference_samples,
        "referenceSpacing": maximum_reference_spacing <= policy.maximum_route_reference_spacing_m,
        "crossTrackP95": metrics["crossTrackP95M"] <= policy.maximum_route_cross_track_p95_m,
        "maximumCrossTrack": metrics["maximumCrossTrackM"] <= policy.maximum_route_cross_track_m,
        "yawErrorP95": metrics["yawErrorP95Deg"] <= policy.maximum_route_yaw_error_p95_deg,
        "maximumYawError": metrics["maximumYawErrorDeg"] <= policy.maximum_route_yaw_error_deg,
        "progressDoesNotJumpBackward": metrics["maximumBacktrackStepM"] <= policy.maximum_route_backtrack_step_m,
        "referenceMotionPhysicallyPlausible": metrics["maximumReferenceSpeedMps"] <= policy.maximum_route_reference_speed_mps,
        "startReached": start_error <= 2.0,
        "endReached": end_error <= policy.maximum_route_endpoint_error_m,
        "fullRouteObserved": max(progress) >= max(0.0, route.length_m - policy.maximum_route_endpoint_error_m),
    }
    return {
        "schema": "go2.validation_evidence.v1",
        "gate": "routeValidated",
        "passed": all(checks.values()),
        "toolVersion": VALIDATOR_VERSION,
        "replayDatasetHash": replay_dataset_hash,
        "routeHash": route_hash,
        "metrics": metrics,
        "thresholds": policy.__dict__,
        "checks": checks,
        "failures": [name for name, passed in checks.items() if not passed],
    }


def _command(sample: Mapping[str, Any]) -> Tuple[float, float, float]:
    command = sample.get("finalCommand")
    if not isinstance(command, Mapping):
        raise ReleaseError("safety sample has no finalCommand")
    return (
        _finite(command.get("x"), "finalCommand.x"),
        _finite(command.get("y"), "finalCommand.y"),
        _finite(command.get("yaw"), "finalCommand.yaw"),
    )


def _is_stopped(command: Tuple[float, float, float]) -> bool:
    return max(abs(value) for value in command) <= 0.01


def _gate_stop_latency(
    samples: Sequence[Mapping[str, Any]],
    hazard: Any,
) -> float:
    hazard_at = None
    for sample in samples:
        if hazard(sample):
            hazard_at = float(sample["timestamp"])
            break
    if hazard_at is None:
        return float("inf")
    for sample in samples:
        stamp = float(sample["timestamp"])
        if stamp >= hazard_at and _is_stopped(_command(sample)):
            return stamp - hazard_at
    return float("inf")


def _bypass_metrics(samples: Sequence[Mapping[str, Any]]) -> Dict[str, Any]:
    commands = [_command(sample) for sample in samples]
    speeds = [math.hypot(command[0], command[1]) for command in commands]
    max_acceleration = 0.0
    max_yaw_acceleration = 0.0
    for left, right, left_cmd, right_cmd in zip(samples[:-1], samples[1:], commands[:-1], commands[1:]):
        dt = float(right["timestamp"]) - float(left["timestamp"])
        max_acceleration = max(
            max_acceleration,
            math.hypot(right_cmd[0] - left_cmd[0], right_cmd[1] - left_cmd[1]) / dt,
        )
        max_yaw_acceleration = max(max_yaw_acceleration, abs(right_cmd[2] - left_cmd[2]) / dt)
    clearances = [_finite(sample.get("clearanceM"), "clearanceM") for sample in samples]
    obstacle_distances = [
        _finite(sample.get("obstacleDistanceM"), "obstacleDistanceM")
        for sample in samples
    ]
    hazard_at = next(
        (
            float(sample["timestamp"])
            for sample, distance in zip(samples, obstacle_distances)
            if distance <= 1.0
        ),
        None,
    )
    steering_at = next(
        (
            float(sample["timestamp"])
            for sample, command in zip(samples, commands)
            if hazard_at is not None
            and float(sample["timestamp"]) >= hazard_at
            and (abs(command[1]) >= 0.03 or abs(command[2]) >= 0.05)
        ),
        None,
    )
    stopped_at = None
    maximum_stopped_duration = 0.0
    for sample, command in zip(samples, commands):
        stamp = float(sample["timestamp"])
        if _is_stopped(command):
            if stopped_at is None:
                stopped_at = stamp
        elif stopped_at is not None:
            maximum_stopped_duration = max(
                maximum_stopped_duration,
                stamp - stopped_at,
            )
            stopped_at = None
    if stopped_at is not None:
        maximum_stopped_duration = max(
            maximum_stopped_duration,
            float(samples[-1]["timestamp"]) - stopped_at,
        )
    return {
        "maximumPlanarSpeedMps": max(speeds),
        "maximumPlanarAccelerationMps2": max_acceleration,
        "maximumYawAccelerationRadps2": max_yaw_acceleration,
        "minimumClearanceM": min(clearances),
        "maximumLateralSpeedMps": max(abs(command[1]) for command in commands),
        "maximumLeftCommandMps": max(command[1] for command in commands),
        "maximumRightCommandMps": max(-command[1] for command in commands),
        "maximumLeftYawRadps": max(command[2] for command in commands),
        "maximumRightYawRadps": max(-command[2] for command in commands),
        "minimumObstacleDistanceM": min(obstacle_distances),
        "avoidanceReactionLatencyS": (
            steering_at - hazard_at
            if hazard_at is not None and steering_at is not None
            else None
        ),
        "maximumStoppedDurationS": maximum_stopped_duration,
        "obstacleDetected": any(
            sample.get("obstacleDetected") is True for sample in samples
        ),
    }


def evaluate_safety(
    trace: Mapping[str, Any],
    *,
    runtime_profile_hash: str,
    replay_dataset_hash: str,
    policy: ValidationPolicy = ValidationPolicy(),
) -> Dict[str, Any]:
    if trace.get("schema") != "go2.safety_replay_trace.v1":
        raise ReleaseError("unsupported safety replay trace schema")
    if trace.get("runtimeProfileHash") != runtime_profile_hash:
        raise ReleaseError("safety trace used a different runtime profile")
    scenarios_payload = trace.get("scenarios")
    if not isinstance(scenarios_payload, list):
        raise ReleaseError("safety trace has no scenarios")
    scenarios = {
        str(scenario.get("kind", "")): scenario
        for scenario in scenarios_payload
        if isinstance(scenario, Mapping)
    }
    required = {
        "clear_path",
        "front_obstacle_left_open",
        "front_obstacle_right_open",
        "blocked_no_bypass",
        "localization_lost",
        "authorization_revoked",
        "cloud_stale",
        "wrong_map",
    }
    checks: Dict[str, bool] = {"requiredScenarios": set(scenarios) >= required}
    metrics: Dict[str, Any] = {}
    if not checks["requiredScenarios"]:
        return {
            "schema": "go2.validation_evidence.v1",
            "gate": "safetyGatePassed",
            "passed": False,
            "toolVersion": VALIDATOR_VERSION,
            "replayDatasetHash": replay_dataset_hash,
            "runtimeProfileHash": runtime_profile_hash,
            "metrics": metrics,
            "thresholds": policy.__dict__,
            "checks": checks,
            "failures": ["requiredScenarios"],
        }

    clear_samples = _samples(scenarios["clear_path"].get("samples"), "clear path samples")
    all_safety_samples = []
    for kind, scenario in scenarios.items():
        all_safety_samples.extend(
            _samples(scenario.get("samples"), kind + " provenance samples")
        )
    checks["trustedEvidenceAdapter"] = all(
        sample.get("evidenceSource") == SAFETY_ADAPTER_ID
        for sample in all_safety_samples
    )
    checks["externalSafetyTruth"] = all(
        sample.get("truthReferenceKind") in EXTERNAL_REFERENCE_KINDS
        for sample in all_safety_samples
    )
    checks["clearPathMoves"] = any(not _is_stopped(_command(sample)) for sample in clear_samples)
    hazards = {
        "blocked_no_bypass": lambda sample: _finite(sample.get("obstacleDistanceM"), "obstacleDistanceM") <= 1.0,
        "localization_lost": lambda sample: sample.get("localizationUsable") is False,
        "authorization_revoked": lambda sample: sample.get("authorized") is False,
        "cloud_stale": lambda sample: sample.get("cloudFresh") is False,
        "wrong_map": lambda sample: sample.get("exactMap") is False,
    }
    stop_latencies = {}
    for kind, predicate in hazards.items():
        scenario_samples = _samples(scenarios[kind].get("samples"), kind + " samples")
        latency = _gate_stop_latency(scenario_samples, predicate)
        stop_latencies[kind] = latency
        checks[kind + "Stops"] = latency <= policy.maximum_gate_stop_latency_s
    metrics["stopLatenciesS"] = stop_latencies

    bypass_results = {}
    for kind in ("front_obstacle_left_open", "front_obstacle_right_open"):
        scenario = scenarios[kind]
        scenario_samples = _samples(scenario.get("samples"), kind + " samples")
        result = _bypass_metrics(scenario_samples)
        bypass_results[kind] = result
        checks[kind + "Completed"] = scenario.get("completed") is True and scenario.get("routeRejoined") is True
        checks[kind + "NoCollision"] = not any(sample.get("collision") is True for sample in scenario_samples)
        checks[kind + "ObstacleInsideOneMetre"] = result["minimumObstacleDistanceM"] <= 1.0
        checks[kind + "ObstacleDetected"] = result["obstacleDetected"] is True
        checks[kind + "HasAvoidanceSteering"] = (
            result["maximumLateralSpeedMps"] >= 0.03
            or max(
                result["maximumLeftYawRadps"],
                result["maximumRightYawRadps"],
            ) >= 0.05
        )
        if kind == "front_obstacle_left_open":
            checks[kind + "UsesOpenSide"] = (
                result["maximumLeftCommandMps"] >= 0.03
                or result["maximumLeftYawRadps"] >= 0.05
            )
        else:
            checks[kind + "UsesOpenSide"] = (
                result["maximumRightCommandMps"] >= 0.03
                or result["maximumRightYawRadps"] >= 0.05
            )
        checks[kind + "ReactionLatency"] = (
            result["avoidanceReactionLatencyS"] is not None
            and result["avoidanceReactionLatencyS"]
            <= policy.maximum_bypass_reaction_latency_s
        )
        checks[kind + "DoesNotPauseExcessively"] = (
            result["maximumStoppedDurationS"]
            <= policy.maximum_bypass_stopped_duration_s
        )
        checks[kind + "Clearance"] = result["minimumClearanceM"] >= policy.minimum_bypass_clearance_m
        checks[kind + "Speed"] = result["maximumPlanarSpeedMps"] <= policy.maximum_planar_speed_mps
        checks[kind + "Acceleration"] = result["maximumPlanarAccelerationMps2"] <= policy.maximum_planar_acceleration_mps2
        checks[kind + "YawAcceleration"] = result["maximumYawAccelerationRadps2"] <= policy.maximum_yaw_acceleration_radps2
    metrics["bypass"] = bypass_results
    cpu = _finite(trace.get("cpuP95Percent"), "cpuP95Percent")
    memory = _finite(trace.get("memoryPeakMiB"), "memoryPeakMiB")
    metrics["cpuP95Percent"] = cpu
    metrics["memoryPeakMiB"] = memory
    checks["cpuBudget"] = cpu <= policy.maximum_navigation_cpu_p95_percent
    checks["memoryBudget"] = memory <= policy.maximum_navigation_memory_mib
    return {
        "schema": "go2.validation_evidence.v1",
        "gate": "safetyGatePassed",
        "passed": all(checks.values()),
        "toolVersion": VALIDATOR_VERSION,
        "replayDatasetHash": replay_dataset_hash,
        "runtimeProfileHash": runtime_profile_hash,
        "metrics": metrics,
        "thresholds": policy.__dict__,
        "checks": checks,
        "failures": [name for name, passed in checks.items() if not passed],
    }


def write_validation_bundle(
    *,
    output_root: Path,
    audit: Mapping[str, Any],
    route_payload: Mapping[str, Any],
    route_hash: str,
    runtime_profile_hash: str,
    localization_map_hash: str,
    replay_dataset_hash: str,
    localization_trace: Mapping[str, Any],
    route_trace: Mapping[str, Any],
    safety_trace: Mapping[str, Any],
    policy: ValidationPolicy = ValidationPolicy(),
) -> Dict[str, Path]:
    output_root = Path(output_root)
    if output_root.exists():
        raise ReleaseError("validation output directory already exists")
    output_root.mkdir(parents=True)
    route = parse_route(route_payload)
    evidence = {
        "reviewComplete": evaluate_review(audit, replay_dataset_hash=replay_dataset_hash),
        "localizationValidated": evaluate_localization(
            localization_trace,
            localization_map_hash=localization_map_hash,
            replay_dataset_hash=replay_dataset_hash,
            expected_start_pose=(
                route.waypoints[0].x,
                route.waypoints[0].y,
                route.waypoints[0].yaw,
            ),
            policy=policy,
        ),
        "routeValidated": evaluate_route(
            route_trace,
            route_payload=route_payload,
            route_hash=route_hash,
            replay_dataset_hash=replay_dataset_hash,
            policy=policy,
        ),
        "safetyGatePassed": evaluate_safety(
            safety_trace,
            runtime_profile_hash=runtime_profile_hash,
            replay_dataset_hash=replay_dataset_hash,
            policy=policy,
        ),
    }
    result = {}
    for gate, payload in evidence.items():
        path = output_root / (gate + ".json")
        _atomic_json(path, payload)
        result[gate] = path
    return result
