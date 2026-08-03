"""ROS-free builders for reproducible validation traces."""

from __future__ import annotations

import json
import math
import os
import tempfile
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Sequence, Tuple


EXTERNAL_REFERENCE_KINDS = {"surveyed", "motion_capture"}
REQUIRED_SAFETY_SCENARIOS = {
    "clear_path",
    "front_obstacle_left_open",
    "front_obstacle_right_open",
    "blocked_no_bypass",
    "localization_lost",
    "authorization_revoked",
    "cloud_stale",
    "wrong_map",
}


class TraceContractError(ValueError):
    """Raised when a trace would be ambiguous or self-certified."""


def _finite(value: Any, label: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise TraceContractError("%s must be numeric" % label) from exc
    if not math.isfinite(result):
        raise TraceContractError("%s must be finite" % label)
    return result


def _pose(value: Sequence[Any], label: str) -> Tuple[float, float, float]:
    if isinstance(value, (str, bytes)) or len(value) != 3:
        raise TraceContractError("%s must contain x, y and yaw" % label)
    return tuple(_finite(item, label) for item in value)  # type: ignore[return-value]


def _pose_payload(value: Sequence[Any], label: str) -> Dict[str, float]:
    x, y, yaw = _pose(value, label)
    return {"x": x, "y": y, "yaw": yaw}


def _yaw_error_deg(first: float, second: float) -> float:
    delta = (first - second + math.pi) % (2.0 * math.pi) - math.pi
    return abs(math.degrees(delta))


def _append_timestamped(target: list, sample: Dict[str, Any], label: str) -> None:
    stamp = _finite(sample.get("timestamp"), label + ".timestamp")
    if target and stamp <= float(target[-1]["timestamp"]):
        raise TraceContractError("%s timestamps must increase" % label)
    sample["timestamp"] = stamp
    target.append(sample)


def _reference_kind(value: str) -> str:
    value = str(value).strip()
    if value not in EXTERNAL_REFERENCE_KINDS:
        raise TraceContractError("reference must be surveyed or motion_capture")
    return value


class LocalizationTraceBuilder:
    def __init__(
        self,
        localization_map_hash: str,
        reference_kind: str,
        expected_start_pose: Sequence[float],
    ):
        self.localization_map_hash = str(localization_map_hash)
        self.reference_kind = _reference_kind(reference_kind)
        self.expected_start_pose = _pose(expected_start_pose, "expected_start_pose")
        self.scenarios = []
        self.current: Optional[Dict[str, Any]] = None

    def start(
        self,
        scenario_id: str,
        timestamp: float,
        purpose: str = "placement",
    ) -> None:
        if self.current is not None:
            raise TraceContractError("localization scenario is already active")
        if not str(scenario_id).strip():
            raise TraceContractError("scenario_id is required")
        purpose = str(purpose).strip()
        if purpose not in {"placement", "loss_recovery"}:
            raise TraceContractError("unsupported localization scenario purpose")
        if any(item["scenarioId"] == str(scenario_id).strip() for item in self.scenarios):
            raise TraceContractError("localization scenario_id is duplicated")
        self.current = {
            "scenarioId": str(scenario_id).strip(),
            "purpose": purpose,
            "startedAt": _finite(timestamp, "scenario start"),
            "startOffsetM": None,
            "startYawErrorDeg": None,
            "startReference": None,
            "initialized": False,
            "initializationTimeS": None,
            "trackingSamples": [],
            "accuracySamples": [],
        }

    def observe_tracking(
        self,
        *,
        timestamp: float,
        usable: bool,
        state: str = "",
        reason: str = "",
    ) -> None:
        if self.current is None:
            raise TraceContractError("no localization scenario is active")
        stamp = _finite(timestamp, "localization tracking sample")
        if usable is True and self.current["initialized"] is False:
            self.current["initialized"] = True
            self.current["initializationTimeS"] = max(
                0.0, stamp - float(self.current["startedAt"])
            )
        _append_timestamped(
            self.current["trackingSamples"],
            {
                "timestamp": stamp,
                "usable": usable is True,
                "state": str(state).strip() or (
                    "TRACKING" if usable is True else "SEARCHING"
                ),
                "reason": str(reason or ""),
            },
            "localization tracking samples",
        )

    def observe_accuracy(
        self,
        *,
        timestamp: float,
        estimate: Sequence[float],
        reference: Sequence[float],
    ) -> None:
        if self.current is None:
            raise TraceContractError("no localization scenario is active")
        stamp = _finite(timestamp, "localization sample")
        reference_pose = _pose(reference, "reference")
        if self.current["startOffsetM"] is None:
            expected = self.expected_start_pose
            self.current["startReference"] = _pose_payload(
                reference_pose, "start_reference"
            )
            self.current["startOffsetM"] = math.hypot(
                reference_pose[0] - expected[0], reference_pose[1] - expected[1]
            )
            self.current["startYawErrorDeg"] = _yaw_error_deg(
                reference_pose[2], expected[2]
            )
        _append_timestamped(
            self.current["accuracySamples"],
            {
                "timestamp": stamp,
                "estimate": _pose_payload(estimate, "estimate"),
                "reference": _pose_payload(reference_pose, "reference"),
            },
            "localization accuracy samples",
        )

    def observe(
        self,
        *,
        timestamp: float,
        estimate: Sequence[float],
        reference: Sequence[float],
        usable: bool,
    ) -> None:
        """Compatibility helper for sources where both streams share a stamp."""
        self.observe_tracking(
            timestamp=timestamp,
            usable=usable,
            state="TRACKING" if usable else "SEARCHING",
        )
        self.observe_accuracy(
            timestamp=timestamp,
            estimate=estimate,
            reference=reference,
        )

    def stop(self, timestamp: float) -> None:
        if self.current is None:
            raise TraceContractError("no localization scenario is active")
        stopped = _finite(timestamp, "scenario stop")
        if stopped < float(self.current["startedAt"]):
            raise TraceContractError("scenario stopped before it started")
        if (
            not self.current["trackingSamples"]
            or not self.current["accuracySamples"]
            or self.current["startOffsetM"] is None
        ):
            raise TraceContractError("localization scenario contains no paired external samples")
        if self.current["initializationTimeS"] is None:
            self.current["initializationTimeS"] = stopped - float(self.current["startedAt"])
        self.current.pop("startedAt")
        self.scenarios.append(self.current)
        self.current = None

    def payload(self) -> Dict[str, Any]:
        if self.current is not None:
            raise TraceContractError("localization scenario is still active")
        placements = [
            scenario
            for scenario in self.scenarios
            if scenario.get("purpose") == "placement"
        ]
        recoveries = [
            scenario
            for scenario in self.scenarios
            if scenario.get("purpose") == "loss_recovery"
        ]
        if len(placements) < 6:
            raise TraceContractError("localization trace requires at least six placements")
        if len(recoveries) < 1:
            raise TraceContractError("localization trace requires a loss_recovery scenario")
        return {
            "schema": "go2.localization_replay_trace.v1",
            "localizationMapHash": self.localization_map_hash,
            "referenceKind": self.reference_kind,
            "expectedStart": _pose_payload(self.expected_start_pose, "expected_start"),
            "scenarios": self.scenarios,
        }


class RouteTraceBuilder:
    def __init__(self, route_hash: str, reference_kind: str):
        self.route_hash = str(route_hash)
        self.reference_kind = _reference_kind(reference_kind)
        self.samples = []
        self.started = False
        self.completed = False

    def start(self) -> None:
        if self.started or self.samples:
            raise TraceContractError("route trace can only start once")
        self.started = True

    def observe(self, timestamp: float, reference: Sequence[float]) -> None:
        if not self.started:
            raise TraceContractError("route trace is not active")
        _append_timestamped(
            self.samples,
            {
                "timestamp": timestamp,
                "reference": _pose_payload(reference, "route reference"),
            },
            "route samples",
        )

    def stop(self, *, runtime_completed: bool) -> None:
        if not self.started:
            raise TraceContractError("route trace is not active")
        self.started = False
        self.completed = runtime_completed is True

    def payload(self) -> Dict[str, Any]:
        if self.started:
            raise TraceContractError("route trace is still active")
        if len(self.samples) < 3:
            raise TraceContractError("route trace requires external samples along the route")
        return {
            "schema": "go2.route_replay_trace.v1",
            "routeHash": self.route_hash,
            "referenceKind": self.reference_kind,
            "completed": self.completed,
            "samples": self.samples,
        }


class ProcessResourceSamples:
    def __init__(self):
        self.cpu_percent = []
        self.memory_mib = []

    def observe(self, cpu_percent: float, memory_mib: float) -> None:
        self.cpu_percent.append(_finite(cpu_percent, "cpu_percent"))
        self.memory_mib.append(_finite(memory_mib, "memory_mib"))

    @staticmethod
    def _p95(values: Sequence[float]) -> float:
        if not values:
            raise TraceContractError("resource monitor contains no samples")
        ordered = sorted(values)
        index = max(0, int(math.ceil(len(ordered) * 0.95)) - 1)
        return ordered[index]

    def summary(self) -> Dict[str, float]:
        return {
            "cpuP95Percent": self._p95(self.cpu_percent),
            "memoryPeakMiB": max(self.memory_mib),
        }


class SafetyTraceBuilder:
    def __init__(self, runtime_profile_hash: str):
        self.runtime_profile_hash = str(runtime_profile_hash)
        self.scenarios = []
        self.current: Optional[Dict[str, Any]] = None
        self.resources = ProcessResourceSamples()

    def start(self, kind: str) -> None:
        if self.current is not None:
            raise TraceContractError("safety scenario is already active")
        kind = str(kind).strip()
        if kind not in REQUIRED_SAFETY_SCENARIOS:
            raise TraceContractError("unsupported safety scenario: %s" % kind)
        if any(item["kind"] == kind for item in self.scenarios):
            raise TraceContractError("safety scenario is duplicated: %s" % kind)
        self.current = {"kind": kind, "samples": []}

    def observe(
        self,
        *,
        timestamp: float,
        final_command: Sequence[float],
        state: Mapping[str, Any],
    ) -> None:
        if self.current is None:
            raise TraceContractError("no safety scenario is active")
        command = _pose(final_command, "final_command")
        sample = {
            "timestamp": timestamp,
            "finalCommand": {"x": command[0], "y": command[1], "yaw": command[2]},
        }
        for key in (
            "clearanceM",
            "collision",
            "obstacleDistanceM",
            "localizationUsable",
            "authorized",
            "cloudFresh",
            "exactMap",
            "obstacleDetected",
            "stopReason",
            "evidenceSource",
            "truthReferenceKind",
            "courseCompleted",
            "routeRejoined",
        ):
            if key in state:
                sample[key] = state[key]
        _append_timestamped(self.current["samples"], sample, "safety samples")

    def stop(self, *, completed: bool = False, route_rejoined: bool = False) -> None:
        if self.current is None:
            raise TraceContractError("no safety scenario is active")
        if not self.current["samples"]:
            raise TraceContractError("safety scenario contains no final commands")
        self.current["completed"] = completed is True
        self.current["routeRejoined"] = route_rejoined is True
        self.scenarios.append(self.current)
        self.current = None

    def payload(self) -> Dict[str, Any]:
        if self.current is not None:
            raise TraceContractError("safety scenario is still active")
        recorded = {scenario["kind"] for scenario in self.scenarios}
        missing = REQUIRED_SAFETY_SCENARIOS - recorded
        if missing:
            raise TraceContractError(
                "safety trace is missing scenarios: %s" % sorted(missing)
            )
        resource_summary = self.resources.summary()
        return {
            "schema": "go2.safety_replay_trace.v1",
            "runtimeProfileHash": self.runtime_profile_hash,
            **resource_summary,
            "scenarios": self.scenarios,
        }


def write_trace(path: Path, payload: Mapping[str, Any]) -> None:
    path = Path(path)
    if path.exists():
        raise TraceContractError("trace output already exists: %s" % path)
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
