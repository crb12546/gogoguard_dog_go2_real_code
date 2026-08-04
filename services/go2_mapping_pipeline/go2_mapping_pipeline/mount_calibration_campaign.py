"""Durable operator workflow for passive Go2 mount-calibration captures.

The browser may request a preflight, arm one already prepared passive capture,
or cancel it.  It never owns SSH, ROS, or a motion command.  A separate worker
consumes create-only requests and writes the authoritative campaign state.
"""

from __future__ import annotations

import json
import hashlib
import os
import re
import tempfile
import time
import uuid
from pathlib import Path
from typing import Any, Callable, Dict, Mapping, Optional

from .mount_calibration_solver import assess_campaign, assess_capture


CAMPAIGN_SCHEMA = "go2.mount_calibration_campaign.v1"
REQUEST_SCHEMA = "go2.mount_calibration_control_request.v1"
SAFE_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
ACTIVE_STATES = {
    "preflight_requested",
    "preflight_running",
    "awaiting_safety_confirmation",
    "arm_requested",
    "countdown",
    "recording",
    "settling",
    "analyzing",
    "cancel_requested",
}
REQUEST_ACTIONS = {"prepare", "arm", "cancel"}


class MountCalibrationCampaignError(ValueError):
    pass


def _identity(value: Any, label: str) -> str:
    normalized = str(value).strip()
    if not SAFE_ID.fullmatch(normalized):
        raise MountCalibrationCampaignError("invalid %s" % label)
    return normalized


def _operator(value: Any) -> str:
    normalized = str(value).strip()
    if not normalized or len(normalized) > 120 or any(
        ord(character) < 32 for character in normalized
    ):
        raise MountCalibrationCampaignError("invalid operator")
    return normalized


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
    if path.is_symlink() or not path.is_file() or path.stat().st_size > 4 * 1024 * 1024:
        raise MountCalibrationCampaignError("campaign state file is unavailable")
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise MountCalibrationCampaignError("campaign state file is invalid") from exc
    if not isinstance(value, dict) or value.get("schema") != schema:
        raise MountCalibrationCampaignError("campaign state schema is unsupported")
    return value


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        while True:
            block = handle.read(1024 * 1024)
            if not block:
                break
            digest.update(block)
    return digest.hexdigest()


def _message_for_state(state: str, accepted: int) -> str:
    messages = {
        "ready_to_start": "可以开始第 %d 组安装角度采集" % (accepted + 1),
        "collecting": "第 %d 组可以开始；每一组都必须重新预检" % (accepted + 1),
        "preflight_requested": "正在连接机器狗并做站立、雷达和定位检查",
        "preflight_running": "正在检查机器狗是否站稳，系统不会让它行走",
        "awaiting_safety_confirmation": "自动检查通过，请确认现场安全后开始倒计时",
        "arm_requested": "安全确认已收到，正在准备本组录制",
        "countdown": "请让机器狗保持站稳，倒计时结束后再用遥控器操作",
        "recording": "正在录制：低速走 2～4 米，做不同幅度的左转和右转",
        "settling": "动作已完成，请停稳；系统连续确认静止 2 秒后自动结束",
        "analyzing": "录制已封存，正在自动检查角度数据质量",
        "cancel_requested": "正在安全取消本组，本组未完成数据不会参与解算",
        "needs_recapture": "本组没有通过，页面会说明下一组怎样调整",
        "awaiting_translation_survey": "三组角度已一致，下一步重复测量雷达安装位置",
        "ready_for_independent_validation": "角度和安装位置已封存，等待点云独立复核",
        "validated": "雷达安装标定已通过，可用于建图和巡检",
        "failed": "本组后台没有正常完成，已有合格数据保持不变",
    }
    return messages.get(state, "雷达安装标定状态正在更新")


class MountCalibrationCampaignStore:
    """Read campaign state and append browser control requests."""

    def __init__(self, root: Path, *, robot_id: str, sensor_id: str):
        requested = Path(root)
        if requested.exists() and requested.is_symlink():
            raise MountCalibrationCampaignError("mount calibration root cannot be a symlink")
        self.root = requested.resolve()
        self.robot_id = _identity(robot_id, "robot_id")
        self.sensor_id = _identity(sensor_id, "sensor_id")

    @property
    def campaign_path(self) -> Path:
        return self.root / "campaign.json"

    @property
    def requests_root(self) -> Path:
        return self.root / "requests"

    def _base(self) -> Dict[str, Any]:
        return {
            "schema": CAMPAIGN_SCHEMA,
            "campaignId": "mount-%s-%s" % (self.robot_id, self.sensor_id),
            "robotId": self.robot_id,
            "sensorId": self.sensor_id,
            "state": "ready_to_start",
            "acceptedCaptureCount": 0,
            "requiredAcceptedCaptureCount": 3,
            "runs": [],
            "activeRun": None,
            "translationSurvey": {
                "state": "not_started",
                "observationCount": 0,
                "requiredObservationCount": 3,
            },
            "updatedAt": time.time(),
        }

    def _campaign(self) -> Dict[str, Any]:
        if not self.campaign_path.exists():
            return self._base()
        value = _read_object(self.campaign_path, CAMPAIGN_SCHEMA)
        if value.get("robotId") != self.robot_id or value.get("sensorId") != self.sensor_id:
            raise MountCalibrationCampaignError("campaign belongs to another robot or sensor")
        runs = value.get("runs")
        if not isinstance(runs, list):
            raise MountCalibrationCampaignError("campaign runs must be a list")
        accepted = value.get("acceptedCaptureCount")
        if type(accepted) is not int or not 0 <= accepted <= 3:
            raise MountCalibrationCampaignError("campaign accepted count is invalid")
        return value

    def _pending_requests(self) -> list[Dict[str, Any]]:
        if not self.requests_root.exists():
            return []
        pending = []
        for path in sorted(self.requests_root.glob("*.json")):
            value = _read_object(path, REQUEST_SCHEMA)
            if value.get("handledAt") is None:
                pending.append(value)
        return pending

    def status(self) -> Dict[str, Any]:
        value = self._campaign()
        pending = self._pending_requests()
        if pending:
            latest = pending[-1]
            action = str(latest["action"])
            current_state = str(value.get("state", "failed"))
            # The request file stays pending until the long-running worker
            # action completes.  Only overlay the short queueing phase; once
            # the worker has written countdown/recording progress, that live
            # state must be visible to the operator immediately.
            still_queued = (
                (action == "prepare" and current_state != "preflight_running")
                or (action == "arm" and current_state == "awaiting_safety_confirmation")
                or action == "cancel"
            )
            if still_queued:
                overlay = {
                    "prepare": "preflight_requested",
                    "arm": "arm_requested",
                    "cancel": "cancel_requested",
                }[action]
                value = {
                    **value,
                    "state": overlay,
                    "pendingRequestId": latest["requestId"],
                }
        accepted = int(value.get("acceptedCaptureCount", 0))
        state = str(value.get("state", "failed"))
        active = value.get("activeRun") if isinstance(value.get("activeRun"), dict) else None
        result = {
            **value,
            "available": True,
            "message": _message_for_state(state, accepted),
            "canStart": state in {
                "ready_to_start",
                "collecting",
                "needs_recapture",
                "failed",
            }
            and accepted < 3,
            "canArm": state == "awaiting_safety_confirmation",
            "canCancel": state in ACTIVE_STATES - {"cancel_requested"},
            "requiresOperatorMotion": state in {"recording", "settling"},
            "safetyStatement": (
                "我确认机器狗已经站稳，周围无人、无车辆、无台阶和跌落风险"
            ),
        }
        if active is not None:
            started_at = active.get("startedAt")
            result["elapsedS"] = (
                max(0.0, time.time() - float(started_at))
                if isinstance(started_at, (int, float))
                else 0.0
            )
        return result

    def request(self, action: str, payload: Mapping[str, Any]) -> Dict[str, Any]:
        if action not in REQUEST_ACTIONS:
            raise MountCalibrationCampaignError("unsupported campaign action")
        status = self.status()
        if self._pending_requests():
            raise MountCalibrationCampaignError("上一项操作仍在处理中")
        if action == "prepare" and status.get("canStart") is not True:
            raise MountCalibrationCampaignError("当前不能开始新的标定组")
        if action == "arm":
            if status.get("canArm") is not True:
                raise MountCalibrationCampaignError("自动检查尚未通过，不能开始录制")
            if payload.get("dogStandingConfirmed") is not True:
                raise MountCalibrationCampaignError("请确认机器狗已经站稳")
            if payload.get("siteSafeConfirmed") is not True:
                raise MountCalibrationCampaignError("请先确认现场安全")
        if action == "cancel" and status.get("canCancel") is not True:
            raise MountCalibrationCampaignError("当前没有可取消的标定组")
        operator = _operator(payload.get("operator"))
        now = time.time()
        request_id = "mount-request-%s" % uuid.uuid4().hex
        request = {
            "schema": REQUEST_SCHEMA,
            "requestId": request_id,
            "campaignId": status["campaignId"],
            "robotId": self.robot_id,
            "sensorId": self.sensor_id,
            "action": action,
            "operator": operator,
            "requestedAt": now,
            "safety": (
                {
                    "dogStandingConfirmed": True,
                    "siteSafeConfirmed": True,
                    "statement": status["safetyStatement"],
                }
                if action == "arm"
                else None
            ),
            "handledAt": None,
        }
        self.requests_root.mkdir(parents=True, exist_ok=True)
        path = self.requests_root / (request_id + ".json")
        with path.open("x", encoding="utf-8") as handle:
            json.dump(request, handle, ensure_ascii=False, sort_keys=True, indent=2)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        return self.status()

    def write_campaign(self, value: Mapping[str, Any]) -> None:
        payload = dict(value)
        payload["schema"] = CAMPAIGN_SCHEMA
        payload["robotId"] = self.robot_id
        payload["sensorId"] = self.sensor_id
        payload["updatedAt"] = time.time()
        _atomic_json(self.campaign_path, payload)

    def import_capture(
        self,
        *,
        capture_path: Path,
        safety_receipt_path: Path,
        startup_preflight_path: Optional[Path] = None,
        arm_preflight_path: Optional[Path] = None,
        operator: str,
    ) -> Dict[str, Any]:
        """Import one already sealed engineering capture into the UI campaign."""

        if self._pending_requests():
            raise MountCalibrationCampaignError(
                "cannot import while a campaign request is pending"
            )
        operator = _operator(operator)
        capture_path = Path(capture_path).resolve()
        safety_receipt_path = Path(safety_receipt_path).resolve()
        assessment = assess_capture(capture_path)
        if assessment.get("robotId") != self.robot_id:
            raise MountCalibrationCampaignError("capture belongs to another robot")
        if assessment.get("sensorId") != self.sensor_id:
            raise MountCalibrationCampaignError("capture belongs to another sensor")
        safety = _read_object(
            safety_receipt_path,
            "go2.mount_calibration_capture_trial.v1",
        )
        checks = safety.get("checks")
        if (
            safety.get("passed") is not True
            or not isinstance(checks, dict)
            or checks.get("noMotionOrProductionPublications") is not True
            or checks.get("bodyStoppedAtEnd") is not True
        ):
            raise MountCalibrationCampaignError(
                "capture has no passing passive safety receipt"
            )
        evidence = {
            "captureSha256": _sha256_file(capture_path),
            "safetyReceiptSha256": _sha256_file(safety_receipt_path),
        }
        optional_paths = {
            "startupPreflightSha256": startup_preflight_path,
            "armPreflightSha256": arm_preflight_path,
        }
        for key, optional_path in optional_paths.items():
            if optional_path is not None:
                evidence[key] = _sha256_file(Path(optional_path).resolve())

        campaign = self._campaign()
        runs = list(campaign.get("runs", []))
        capture_hash = str(assessment.get("captureSha256"))
        if any(
            run.get("assessment", {}).get("captureSha256") == capture_hash
            for run in runs
        ):
            raise MountCalibrationCampaignError("capture is already in the campaign")
        run_id = _identity(assessment.get("captureId"), "capture_id")
        runs.append(
            {
                "runId": run_id,
                "capturePath": str(capture_path),
                "safetyReceiptPath": str(safety_receipt_path),
                "startupPreflightPath": (
                    str(Path(startup_preflight_path).resolve())
                    if startup_preflight_path is not None
                    else None
                ),
                "armPreflightPath": (
                    str(Path(arm_preflight_path).resolve())
                    if arm_preflight_path is not None
                    else None
                ),
                "evidence": evidence,
                "assessment": assessment,
                "operator": operator,
                "completedAt": time.time(),
                "imported": True,
            }
        )
        accepted_paths = [
            Path(run["capturePath"])
            for run in runs
            if run.get("assessment", {}).get("state") == "accepted"
        ]
        campaign_assessment = assess_campaign(accepted_paths)
        campaign.update(
            {
                "runs": runs,
                "activeRun": None,
                "acceptedCaptureCount": int(
                    campaign_assessment["acceptedCaptureCount"]
                ),
                "campaignAssessment": campaign_assessment,
                "operator": operator,
                "state": campaign_assessment["state"],
            }
        )
        self.write_campaign(campaign)
        return self.status()

    def mark_handled(self, request: Mapping[str, Any]) -> None:
        request_id = _identity(request.get("requestId"), "request_id")
        path = self.requests_root / (request_id + ".json")
        current = _read_object(path, REQUEST_SCHEMA)
        current["handledAt"] = time.time()
        _atomic_json(path, current)


class MountCalibrationWorker:
    """Advance the durable campaign with a motion-incapable capture controller."""

    def __init__(
        self,
        store: MountCalibrationCampaignStore,
        controller: Any,
        *,
        translation_survey_path: Optional[Path] = None,
    ):
        self.store = store
        self.controller = controller
        self.translation_survey_path = translation_survey_path

    def _next_request(self) -> Optional[Dict[str, Any]]:
        pending = self.store._pending_requests()
        return pending[0] if pending else None

    def step(self) -> Dict[str, Any]:
        request = self._next_request()
        if request is None:
            return self.store.status()
        campaign = self.store._campaign()
        action = str(request["action"])
        try:
            if action == "prepare":
                run_id = "mount-run-%s" % uuid.uuid4().hex[:16]
                run_root = self.store.root / "runs" / run_id
                # A new attempt owns the visible status.  Do not let a failure
                # from an earlier, already handled request remain attached to
                # the healthy preflight that is about to run.
                campaign.pop("failure", None)
                campaign.update(
                    {
                        "state": "preflight_running",
                        "operator": request["operator"],
                        "activeRun": {
                            "runId": run_id,
                            "state": "preflight_running",
                            "startedAt": time.time(),
                            "nominalDurationS": 45.0,
                            "message": _message_for_state(
                                "preflight_running",
                                int(campaign.get("acceptedCaptureCount", 0)),
                            ),
                        },
                    }
                )
                self.store.write_campaign(campaign)
                receipt = self.controller.prepare(run_id=run_id, run_root=run_root)
                campaign["state"] = "awaiting_safety_confirmation"
                campaign["activeRun"].update(
                    {
                        "state": "awaiting_safety_confirmation",
                        "preflight": receipt,
                        "message": _message_for_state(
                            "awaiting_safety_confirmation",
                            int(campaign.get("acceptedCaptureCount", 0)),
                        ),
                    }
                )
            elif action == "arm":
                active = campaign.get("activeRun")
                if not isinstance(active, dict):
                    raise MountCalibrationCampaignError("campaign has no prepared run")
                run_id = _identity(active.get("runId"), "run_id")
                run_root = self.store.root / "runs" / run_id

                def progress(state: str, details: Optional[Mapping[str, Any]] = None) -> None:
                    if state not in {"countdown", "recording", "settling", "analyzing"}:
                        raise MountCalibrationCampaignError("invalid capture progress state")
                    campaign["state"] = state
                    active["state"] = state
                    active["message"] = _message_for_state(
                        state, int(campaign.get("acceptedCaptureCount", 0))
                    )
                    if details:
                        active["progress"] = dict(details)
                    self.store.write_campaign(campaign)

                result = self.controller.capture(
                    run_id=run_id,
                    run_root=run_root,
                    progress=progress,
                )
                progress("analyzing")
                assessment = assess_capture(Path(result["capturePath"]))
                run = {
                    "runId": run_id,
                    "capturePath": str(Path(result["capturePath"]).resolve()),
                    "safetyReceiptPath": str(
                        Path(result["safetyReceiptPath"]).resolve()
                    ),
                    "assessment": assessment,
                    "completedAt": time.time(),
                }
                runs = list(campaign.get("runs", []))
                runs.append(run)
                campaign["runs"] = runs
                capture_paths = [
                    Path(item["capturePath"])
                    for item in runs
                    if item.get("assessment", {}).get("state") == "accepted"
                ]
                campaign_assessment = assess_campaign(
                    capture_paths,
                    self.translation_survey_path,
                )
                campaign["acceptedCaptureCount"] = int(
                    campaign_assessment["acceptedCaptureCount"]
                )
                campaign["campaignAssessment"] = campaign_assessment
                campaign["activeRun"] = None
                campaign["state"] = (
                    "needs_recapture"
                    if assessment.get("state") != "accepted"
                    else campaign_assessment["state"]
                )
                if campaign["state"] == "ready_to_solve":
                    campaign["state"] = "ready_for_independent_validation"
            elif action == "cancel":
                active = campaign.get("activeRun")
                self.controller.cancel(
                    run_id=(str(active.get("runId")) if isinstance(active, dict) else None)
                )
                campaign["state"] = (
                    "collecting"
                    if int(campaign.get("acceptedCaptureCount", 0))
                    else "ready_to_start"
                )
                campaign["activeRun"] = None
            else:
                raise MountCalibrationCampaignError("unsupported worker action")
        except Exception as exc:
            campaign["state"] = "failed"
            campaign["activeRun"] = None
            campaign["failure"] = {
                "stage": action,
                "message": str(exc),
                "occurredAt": time.time(),
            }
            self.store.write_campaign(campaign)
            self.store.mark_handled(request)
            raise
        campaign.pop("failure", None)
        self.store.write_campaign(campaign)
        self.store.mark_handled(request)
        return self.store.status()
