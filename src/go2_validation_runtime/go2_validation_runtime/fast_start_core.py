"""ROS-free acceptance rules for a measured ``startPatrol`` attempt."""

from __future__ import annotations

import math
from typing import Mapping, Optional


def _number(value):
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    return parsed if math.isfinite(parsed) else None


def _ordered(values):
    present = [_number(value) for value in values if value is not None]
    return all(
        left is not None and right is not None and left <= right
        for left, right in zip(present, present[1:])
    )


def evaluate_fast_start(
    *,
    command_timing: Mapping[str, object],
    start_timing: Mapping[str, object],
    expected: str,
    service_result: Optional[Mapping[str, object]] = None,
    platform_delivery_limit_ms: float = 500.0,
    robot_reply_limit_ms: float = 500.0,
    motion_ready_limit_ms: float = 3000.0,
):
    """Evaluate one accepted or gate-rejected start using recorded evidence.

    ``expected='rejected'`` is intentionally strict: it means a request that
    must be rejected before any Nav2 goal is created (wrong map, wrong route,
    unavailable localization, moving robot, or duplicate start).
    """
    if expected not in {"accepted", "rejected"}:
        raise ValueError("expected must be accepted or rejected")
    errors = []
    metrics = {
        "platformDeliveryMs": None,
        "robotDispatchMs": None,
        "serviceResponseMs": None,
        "receiveToGoalAcceptedMs": None,
        "receiveToMotionAuthorizedMs": None,
        "receiveToFirstFinalNonzeroMs": None,
    }
    if command_timing.get("schema") != "go2.command_timing.v1":
        errors.append("command_timing_schema")
    if start_timing.get("schema") != "go2.start_timing.v1":
        errors.append("start_timing_schema")
    attempt_id = str(start_timing.get("attemptId") or "").strip()
    if not attempt_id:
        errors.append("attempt_id_missing")

    platform_delivery = _number(command_timing.get("platformToRobotReceiveMs"))
    robot_dispatch = _number(command_timing.get("dispatchElapsedMs"))
    metrics["platformDeliveryMs"] = platform_delivery
    metrics["robotDispatchMs"] = robot_dispatch
    if platform_delivery is None:
        errors.append("platform_delivery_unmeasured")
    elif platform_delivery < 0.0:
        errors.append("platform_robot_clock_order_invalid")
    elif platform_delivery > float(platform_delivery_limit_ms):
        errors.append("platform_delivery_too_slow")
    if robot_dispatch is None or robot_dispatch < 0.0:
        errors.append("robot_dispatch_invalid")
    elif robot_dispatch > float(robot_reply_limit_ms):
        errors.append("robot_dispatch_too_slow")

    durations = start_timing.get("durationsMs")
    if not isinstance(durations, Mapping):
        durations = {}
        errors.append("start_duration_schema")
    for source, target in (
        ("serviceResponseMs", "serviceResponseMs"),
        ("receiveToGoalAcceptedMs", "receiveToGoalAcceptedMs"),
        ("receiveToMotionAuthorizedMs", "receiveToMotionAuthorizedMs"),
        ("receiveToFirstFinalNonzeroMs", "receiveToFirstFinalNonzeroMs"),
    ):
        metrics[target] = _number(durations.get(source))
    service_response = metrics["serviceResponseMs"]
    if service_response is None or service_response < 0.0:
        errors.append("service_response_invalid")
    elif service_response > float(robot_reply_limit_ms):
        errors.append("service_response_too_slow")

    if service_result is not None:
        if service_result.get("clientMode") != "warm":
            errors.append("runtime_client_not_warm")
        response_payload = service_result.get("payload")
        response_timing = (
            response_payload.get("startTiming")
            if isinstance(response_payload, Mapping)
            else None
        )
        if not isinstance(response_timing, Mapping):
            errors.append("service_response_start_timing_missing")
        elif response_timing.get("attemptId") != attempt_id:
            errors.append("service_runtime_attempt_mismatch")

    received = start_timing.get("receivedAtEpoch")
    response = start_timing.get("serviceRespondedAtEpoch")
    goal_requested = start_timing.get("goalRequestedAtEpoch")
    goal_decided = start_timing.get("goalDecidedAtEpoch")
    authorized = start_timing.get("motionAuthorizedAtEpoch")
    first_nonzero = start_timing.get("firstFinalNonzeroAtEpoch")
    if not _ordered(
        [received, response]
    ) or not _ordered(
        [received, goal_requested, goal_decided, authorized, first_nonzero]
    ):
        errors.append("start_event_order_invalid")

    if expected == "accepted":
        if start_timing.get("nav2GoalAccepted") is not True:
            errors.append("nav2_goal_not_accepted")
        if authorized is None:
            errors.append("motion_authorization_missing")
        if first_nonzero is None:
            errors.append("first_final_nonzero_missing")
        motion_ready = metrics["receiveToFirstFinalNonzeroMs"]
        if motion_ready is None or motion_ready < 0.0:
            errors.append("motion_ready_duration_invalid")
        elif motion_ready > float(motion_ready_limit_ms):
            errors.append("motion_ready_too_slow")
    else:
        if start_timing.get("outcome") != "REJECTED":
            errors.append("request_not_gate_rejected")
        if goal_requested is not None:
            errors.append("rejected_request_created_nav2_goal")
        if start_timing.get("nav2GoalAccepted") is not None:
            errors.append("rejected_request_reached_nav2_decision")
        if authorized is not None:
            errors.append("rejected_request_authorized_motion")
        if first_nonzero is not None:
            errors.append("rejected_request_emitted_nonzero")

    return {
        "schema": "go2.fast_start_evaluation.v1",
        "passed": not errors,
        "expected": expected,
        "attemptId": attempt_id or None,
        "thresholdsMs": {
            "platformDelivery": float(platform_delivery_limit_ms),
            "robotReply": float(robot_reply_limit_ms),
            "motionReady": float(motion_ready_limit_ms),
        },
        "metricsMs": metrics,
        "errors": errors,
    }
