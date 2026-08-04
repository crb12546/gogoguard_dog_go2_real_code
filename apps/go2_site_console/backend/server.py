#!/usr/bin/env python3
"""Local API and production static server for the Go2 Site Console."""

from __future__ import annotations

import argparse
import hmac
import hashlib
import json
import math
import mimetypes
import os
import re
import shutil
import sys
import tempfile
import time
import uuid
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, Optional
from urllib.parse import unquote, urlparse


REPO_ROOT = Path(__file__).resolve().parents[3]
SITE_OPS_ROOT = REPO_ROOT / "src" / "go2_site_ops"
MAPPING_PIPELINE_ROOT = REPO_ROOT / "services" / "go2_mapping_pipeline"
for dependency_root in (SITE_OPS_ROOT, MAPPING_PIPELINE_ROOT):
    if str(dependency_root) not in sys.path:
        sys.path.insert(0, str(dependency_root))

from go2_site_ops.delivery_session import DeliverySession, SessionError  # noqa: E402
from go2_site_ops.release_calibration import ReleaseCalibrationBundle  # noqa: E402
from go2_site_ops.map_store import (  # noqa: E402
    MapStoreError,
    MapVersionStore,
)
from go2_site_ops.review import ReviewQueue, ReviewTask  # noqa: E402
from go2_site_ops.route_contract import (  # noqa: E402
    RouteError,
    parse_route,
    route_payload,
    validate_route_forbidden_regions,
)
from go2_mapping_pipeline.release import ReleaseError, ReleasePipeline  # noqa: E402
from go2_mapping_pipeline.mount_calibration_campaign import (  # noqa: E402
    MountCalibrationCampaignError,
    MountCalibrationCampaignStore,
)


MAPPING_JOB_SCHEMA = "go2.mapping_intake_job.v1"
PREFLIGHT_SCHEMA = "go2.mapping_capture_preflight.v1"
PREPARATION_REQUEST_SCHEMA = "go2.capture_preparation_request.v1"
POTREE_RUNTIME_LOCK_PATH = (
    REPO_ROOT / "apps" / "go2_site_console" / "config" / "potree-runtime-lock.json"
)
POTREE_RUNTIME_MANIFEST = "go2-runtime-manifest.json"
POTREE_REQUIRED_RUNTIME_FILES = {
    "build/potree/potree.js",
    "build/potree/potree.css",
    "libs/three.js/build/three.module.js",
    "go2-vendor-lock.json",
}
SAFE_SESSION_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
INGEST_PATHS = frozenset({"/api/v1/health", "/api/v1/scan"})
INGEST_TOKEN = re.compile(r"^[A-Za-z0-9._~+/=-]{32,512}$")
MAX_LIVE_CLOUD_PREVIEW_POINTS = 1600
LIVE_CLOUD_STALE_AFTER_S = 3.0
MAPPING_JOB_STATES = {
    "recording",
    "sealing",
    "mapping_mode_exit_pending",
    "sealed",
    "glim_prepared",
    "glim_running",
    "glim_complete",
    "reference_route_ready",
    "review_build_ready",
    "building_review_artifacts",
    "review_artifacts_ready",
    "extracting_stability",
    "stability_observations_ready",
    "review_tasks_ready",
    "review_version_published",
    "failed",
}
MAPPING_QUALITY_RESULT_SCHEMA = "go2.map_geometry_quality.v1"
MAPPING_QUALITY_METRICS_SCHEMA = "go2.map_geometry_metrics.v1"
MAPPING_DIAGNOSTIC_JSON_LIMIT = 4 * 1024 * 1024
MAPPING_DIAGNOSTIC_EVENT_LIMIT = 200


def load_ingest_token(path: Path) -> str:
    """Load one operator-installed robot ingest secret without weakening it."""
    requested = Path(path)
    if requested.is_symlink() or not requested.is_file():
        raise ValueError("ingest token file must be a regular non-symlink file")
    if requested.stat().st_mode & 0o077:
        raise ValueError("ingest token file must not be accessible by group or others")
    try:
        token = requested.read_text(encoding="utf-8").strip()
    except OSError as exc:
        raise ValueError("ingest token file cannot be read") from exc
    if not INGEST_TOKEN.fullmatch(token):
        raise ValueError("ingest token must be 32-512 printable token characters")
    return token


def _runtime_file_hash(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        while True:
            chunk = handle.read(1024 * 1024)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def _runtime_identity_hash(source: Dict[str, str], files: list) -> str:
    payload = json.dumps(
        {"source": source, "files": files},
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
        allow_nan=False,
    ).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def validate_potree_runtime(root: Path) -> Path:
    """Verify the pinned, offline Potree tree before enabling review decisions."""
    requested = Path(root)
    if requested.is_symlink() or not requested.is_dir():
        raise ValueError("Potree runtime must be a regular directory")
    resolved = requested.resolve()
    try:
        expected_lock = json.loads(POTREE_RUNTIME_LOCK_PATH.read_text(encoding="utf-8"))
        observed_lock = json.loads(
            (resolved / "go2-vendor-lock.json").read_text(encoding="utf-8")
        )
        manifest = json.loads(
            (resolved / POTREE_RUNTIME_MANIFEST).read_text(encoding="utf-8")
        )
    except (OSError, ValueError) as exc:
        raise ValueError("Potree runtime has no valid provenance manifest") from exc
    if not isinstance(expected_lock, dict) or observed_lock != expected_lock:
        raise ValueError("Potree runtime vendor lock differs from the approved version")
    source = {
        "tag": str(expected_lock.get("tag", "")),
        "commit": str(expected_lock.get("commit", "")),
    }
    if (
        not isinstance(manifest, dict)
        or set(manifest) != {"schema", "source", "files", "contentSha256"}
        or manifest.get("schema") != "go2.potree_runtime_manifest.v1"
        or manifest.get("source") != source
        or not isinstance(manifest.get("files"), list)
    ):
        raise ValueError("Potree runtime manifest contract is invalid")

    records = manifest["files"]
    if not records or records != sorted(records, key=lambda item: str(item.get("path", ""))):
        raise ValueError("Potree runtime manifest file list is empty or unordered")
    listed_paths = set()
    for record in records:
        if not isinstance(record, dict) or set(record) != {"path", "size", "sha256"}:
            raise ValueError("Potree runtime manifest contains an invalid file record")
        relative_text = record.get("path")
        relative = Path(str(relative_text))
        if (
            not isinstance(relative_text, str)
            or not relative_text
            or relative.is_absolute()
            or ".." in relative.parts
            or relative.as_posix() != relative_text
            or relative_text == POTREE_RUNTIME_MANIFEST
            or relative_text in listed_paths
        ):
            raise ValueError("Potree runtime manifest contains an unsafe file path")
        if type(record.get("size")) is not int or int(record["size"]) < 0:
            raise ValueError("Potree runtime manifest contains an invalid file size")
        if not re.fullmatch(r"[0-9a-f]{64}", str(record.get("sha256", ""))):
            raise ValueError("Potree runtime manifest contains an invalid file hash")
        candidate = resolved / relative
        if candidate.is_symlink() or not candidate.is_file():
            raise ValueError("Potree runtime file is missing: %s" % relative_text)
        try:
            candidate.resolve().relative_to(resolved)
        except ValueError as exc:
            raise ValueError("Potree runtime file escapes its root") from exc
        if candidate.stat().st_size != record["size"]:
            raise ValueError("Potree runtime file size differs: %s" % relative_text)
        if _runtime_file_hash(candidate) != record["sha256"]:
            raise ValueError("Potree runtime file hash differs: %s" % relative_text)
        listed_paths.add(relative_text)

    actual_paths = set()
    for candidate in resolved.rglob("*"):
        if candidate.is_symlink():
            raise ValueError("Potree runtime cannot contain symlinks")
        if candidate.is_file():
            relative_text = candidate.relative_to(resolved).as_posix()
            if relative_text != POTREE_RUNTIME_MANIFEST:
                actual_paths.add(relative_text)
        elif not candidate.is_dir():
            raise ValueError("Potree runtime contains a special file")
    if actual_paths != listed_paths:
        raise ValueError("Potree runtime contents differ from its sealed manifest")
    if not POTREE_REQUIRED_RUNTIME_FILES.issubset(listed_paths):
        raise ValueError("Potree runtime is missing a required renderer asset")
    if manifest.get("contentSha256") != _runtime_identity_hash(source, records):
        raise ValueError("Potree runtime manifest identity is invalid")
    return resolved


def operator_error_message(error: Exception) -> str:
    """Keep support detail available without making it the operator's task."""
    detail = str(error).strip()
    if "route crosses forbidden region" in detail:
        return "路线进入了现场确认的禁入区；请调整红色冲突路段后再保存"
    if "route requires at least two" in detail:
        return "路线至少需要起点和终点两个节点"
    if "adjacent waypoints" in detail:
        return "路线中有两个相邻节点太近；请删除其中一个或把它移开"
    if "route frame must be map" in detail:
        return "路线与当前地图坐标不一致，已保持原数据不变；请联系工程人员"
    if "forbidden region" in detail:
        return "禁入区域数据无法核对，已保持原数据不变；请联系工程人员"
    if any("\u4e00" <= character <= "\u9fff" for character in detail):
        return detail
    return "本次操作没有完成，已有数据保持不变；请按页面提示检查，仍无法继续时联系工程人员"


class SiteConsoleApplication:
    def __init__(
        self,
        state_path: Optional[Path] = None,
        demo: bool = False,
        map_root: Optional[Path] = None,
        potree_runtime_root: Optional[Path] = None,
        release_root: Optional[Path] = None,
        mapping_intake_root: Optional[Path] = None,
        mapping_jobs_root: Optional[Path] = None,
        capture_root: Optional[Path] = None,
        release_calibration_bundle: Optional[ReleaseCalibrationBundle] = None,
        mount_calibration_root: Optional[Path] = None,
        robot_id: Optional[str] = None,
        sensor_id: Optional[str] = None,
    ):
        self.state_path = state_path
        self.demo = demo
        self.map_store = MapVersionStore(map_root) if map_root is not None else None
        if release_root is not None and self.map_store is None:
            raise ValueError("release_root requires map_root")
        self.release_pipeline = (
            ReleasePipeline(release_root, self.map_store)
            if release_root is not None and self.map_store is not None
            else None
        )
        self.potree_runtime_root = (
            validate_potree_runtime(potree_runtime_root)
            if potree_runtime_root is not None
            else None
        )
        if mapping_intake_root is not None and Path(mapping_intake_root).is_symlink():
            raise ValueError("mapping_intake_root cannot be a symlink")
        self.mapping_intake_root = (
            Path(mapping_intake_root).resolve()
            if mapping_intake_root is not None
            else None
        )
        if mapping_jobs_root is not None and Path(mapping_jobs_root).is_symlink():
            raise ValueError("mapping_jobs_root cannot be a symlink")
        self.mapping_jobs_root = (
            Path(mapping_jobs_root).resolve()
            if mapping_jobs_root is not None
            else None
        )
        if capture_root is not None and Path(capture_root).is_symlink():
            raise ValueError("capture_root cannot be a symlink")
        self.capture_root = (
            Path(capture_root).resolve() if capture_root is not None else None
        )
        self.release_calibration_bundle = release_calibration_bundle
        self._demo_mount_root = None
        if demo and mount_calibration_root is None:
            self._demo_mount_root = tempfile.TemporaryDirectory(
                prefix="go2-site-console-demo-mount-"
            )
            mount_calibration_root = Path(self._demo_mount_root.name)
            robot_id = robot_id or "demo-go2"
            sensor_id = sensor_id or "demo-mid360"
        if mount_calibration_root is not None:
            if not robot_id or not sensor_id:
                raise ValueError(
                    "mount_calibration_root requires robot_id and sensor_id"
                )
            self.mount_calibration_store = MountCalibrationCampaignStore(
                mount_calibration_root,
                robot_id=robot_id,
                sensor_id=sensor_id,
            )
        else:
            self.mount_calibration_store = None
        self.session = DeliverySession(state_path=state_path)
        # The live cloud is deliberately ephemeral.  It helps an operator see
        # what the LiDAR is seeing now, but it is not map evidence and must not
        # bloat or mutate the persisted delivery session.
        self.live_cloud_preview: Dict[str, Any] = {
            "frame": None,
            "points": [],
            "capturedAt": None,
            "sourcePointCount": 0,
        }
        self.review_version_id = self.session.context.get("reviewVersionId")
        self.review_manifest_hash = self.session.context.get("reviewManifestHash")
        if self.review_version_id and self.map_store is not None:
            restored_manifest = self.map_store.verify(str(self.review_version_id))
            if restored_manifest.get("purpose") != "review":
                raise MapStoreError("persisted review context is not a review map")
            if restored_manifest.get("manifestHash") != self.review_manifest_hash:
                raise MapStoreError("persisted review map manifest no longer matches")
        if demo and not self.session.loaded:
            self._seed_demo()

    def status(self) -> Dict[str, Any]:
        snapshot = self._snapshot_with_host_storage()
        self._decorate_route_discovery(snapshot)
        route_status = self.route_draft_status()
        device = self.device_status(snapshot)
        preparation = self.capture_preparation_status(snapshot)
        if self.demo:
            device = {
                **device,
                "state": "demo",
                "message": "演示数据（未连接真机）",
            }
        snapshot["console"] = {
            "apiVersion": "v1",
            "demo": self.demo,
            "product": "Go2 Site Console",
            "mapStoreConfigured": self.map_store is not None,
            "potreeRuntimeReady": self.potree_runtime_root is not None,
            "reviewVersionId": self.review_version_id,
            "reviewManifestHash": self.review_manifest_hash,
            "device": device,
            "liveCloud": self.live_cloud_status(),
            "captureSetup": self.capture_setup_status(
                snapshot, device, preparation
            ),
            "mapping": self.mapping_status(snapshot),
            "routeDraft": route_status,
            "release": self.release_readiness(route_status),
            "releaseCalibration": (
                self.release_calibration_bundle.summary()
                if self.release_calibration_bundle is not None
                else {
                    "state": "not_configured",
                    "message": "尚未配置并验证这条狗的雷达安装标定",
                }
            ),
            "mountCalibration": self.mount_calibration_status(),
        }
        return snapshot

    def mount_calibration_status(self) -> Dict[str, Any]:
        if self.release_calibration_bundle is not None:
            summary = self.release_calibration_bundle.summary()
            return {
                "schema": "go2.mount_calibration_campaign.v1",
                "available": True,
                "state": "validated",
                "message": "这条机器狗的雷达安装标定已经通过",
                "robotId": summary["robotId"],
                "sensorId": summary["sensorId"],
                "acceptedCaptureCount": 3,
                "requiredAcceptedCaptureCount": 3,
                "runs": [],
                "activeRun": None,
                "translationSurvey": {
                    "state": "complete",
                    "observationCount": 3,
                    "requiredObservationCount": 3,
                },
                "canStart": False,
                "canArm": False,
                "canCancel": False,
                "requiresOperatorMotion": False,
            }
        if self.mount_calibration_store is None:
            return {
                "schema": "go2.mount_calibration_campaign.v1",
                "available": False,
                "state": "unavailable",
                "message": "安装标定后台尚未配置",
                "acceptedCaptureCount": 0,
                "requiredAcceptedCaptureCount": 3,
                "runs": [],
                "activeRun": None,
                "translationSurvey": {
                    "state": "not_started",
                    "observationCount": 0,
                    "requiredObservationCount": 3,
                },
                "canStart": False,
                "canArm": False,
                "canCancel": False,
                "requiresOperatorMotion": False,
            }
        return self.mount_calibration_store.status()

    def live_cloud_status(self) -> Dict[str, Any]:
        points = self.live_cloud_preview.get("points", [])
        captured_at = self.live_cloud_preview.get("capturedAt")
        if not points or captured_at is None:
            return {
                "state": "unavailable",
                "message": "尚未收到三维点云预览",
                "frame": None,
                "capturedAt": None,
                "sourcePointCount": 0,
                "sampledPointCount": 0,
                "bounds": None,
                "points": [],
            }
        age_s = max(0.0, time.time() - float(captured_at))
        state = "demo" if self.demo else (
            "ready" if age_s <= LIVE_CLOUD_STALE_AFTER_S else "stale"
        )
        message = (
            "演示三维点云（未连接真机）"
            if state == "demo"
            else "三维点云正在更新"
            if state == "ready"
            else "三维点云已停止更新，请停在原地检查"
        )
        xs = [point[0] for point in points]
        ys = [point[1] for point in points]
        zs = [point[2] for point in points]
        return {
            "state": state,
            "message": message,
            "frame": self.live_cloud_preview.get("frame"),
            "capturedAt": float(captured_at),
            "sourcePointCount": int(
                self.live_cloud_preview.get("sourcePointCount", len(points))
            ),
            "sampledPointCount": len(points),
            "bounds": {
                "min": [min(xs), min(ys), min(zs)],
                "max": [max(xs), max(ys), max(zs)],
            },
            "points": [list(point) for point in points],
        }

    @staticmethod
    def _parse_live_cloud_preview(payload: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        raw_points = payload.get("previewPoints")
        if raw_points is None:
            return None
        if not isinstance(raw_points, list):
            raise SessionError("previewPoints must be a list")
        if len(raw_points) > MAX_LIVE_CLOUD_PREVIEW_POINTS:
            raise SessionError(
                "previewPoints exceeds %d points" % MAX_LIVE_CLOUD_PREVIEW_POINTS
            )
        points = []
        for point in raw_points:
            if not isinstance(point, (list, tuple)) or len(point) != 3:
                raise SessionError("every preview point must contain x, y, z")
            parsed = tuple(float(value) for value in point)
            if not all(math.isfinite(value) and abs(value) <= 1.0e6 for value in parsed):
                raise SessionError("preview point coordinates must be finite and bounded")
            points.append(parsed)
        frame = str(payload.get("previewFrame", "")).strip()
        if not frame or not SAFE_SESSION_ID.fullmatch(frame):
            raise SessionError("previewFrame must be a safe non-empty frame name")
        source_count = payload.get("sourcePointCount", len(points))
        if type(source_count) is not int or source_count < len(points):
            raise SessionError("sourcePointCount must cover every preview point")
        return {
            "frame": frame,
            "points": points,
            "capturedAt": float(payload.get("timestamp", time.time())),
            "sourcePointCount": source_count,
        }

    def _snapshot_with_host_storage(self) -> Dict[str, Any]:
        snapshot = self.session.snapshot()
        if self.capture_root is not None:
            try:
                if self.capture_root.is_symlink() or not self.capture_root.is_dir():
                    raise OSError("capture root is unavailable")
                free_bytes = shutil.disk_usage(str(self.capture_root)).free
                if free_bytes < 8 * 1024**3:
                    storage = "fault"
                elif free_bytes < 20 * 1024**3:
                    storage = "warning"
                else:
                    storage = "ready"
            except OSError:
                storage = "fault"
            snapshot["health"]["storage"] = storage
            snapshot["healthReady"] = all(
                value == "ready" for value in snapshot["health"].values()
            )
        return snapshot

    @staticmethod
    def device_status(snapshot: Dict[str, Any]) -> Dict[str, Any]:
        """Describe live capture input without confusing it with HTTP reachability."""
        heartbeat = snapshot.get("healthUpdatedAt")
        if heartbeat is None:
            return {
                "state": "waiting",
                "message": "尚未收到机器狗的实时数据",
                "lastHeartbeatAt": None,
                "lastScanAt": snapshot["coverage"]["summary"].get("lastScanAt"),
            }
        age = max(0.0, time.time() - float(heartbeat))
        if age > 4.0:
            state = "disconnected"
            message = "机器狗数据已中断"
        elif any(value == "fault" for value in snapshot["health"].values()):
            state = "fault"
            message = "设备有故障，请先停在原地"
        elif snapshot.get("healthReady") is True:
            state = "ready"
            message = "机器狗采集数据正常"
        else:
            state = "checking"
            message = "正在等待设备检查完成"
        return {
            "state": state,
            "message": message,
            "lastHeartbeatAt": float(heartbeat),
            "lastScanAt": snapshot["coverage"]["summary"].get("lastScanAt"),
        }

    def capture_preparation_status(self, snapshot: Dict[str, Any]) -> Dict[str, Any]:
        request = snapshot.get("context", {}).get("capturePreparation")
        if request is None:
            return {
                "state": "not_requested",
                "message": "尚未连接机器狗的建图数据源",
                "requestId": None,
            }
        if (
            not isinstance(request, dict)
            or request.get("schema") != PREPARATION_REQUEST_SCHEMA
            or not SAFE_SESSION_ID.fullmatch(str(request.get("requestId", "")))
        ):
            return {
                "state": "failed",
                "message": "设备准备记录无法核对，请联系工程人员",
                "requestId": None,
            }
        request_id = str(request["requestId"])
        if self.mapping_intake_root is None:
            return {
                "state": "unavailable",
                "message": "设备准备服务尚未配置",
                "requestId": request_id,
            }
        session_id = str(snapshot.get("sessionId", ""))
        preflight_path = self.mapping_intake_root / session_id / "preflight.json"
        if not preflight_path.exists():
            return {
                "state": "requested",
                "message": "正在安全停止日常巡检并连接雷达",
                "requestId": request_id,
            }
        try:
            if preflight_path.is_symlink() or not preflight_path.is_file():
                raise ValueError("preflight is not a regular file")
            if preflight_path.stat().st_size > 1024 * 1024:
                raise ValueError("preflight is too large")
            preflight = json.loads(preflight_path.read_text(encoding="utf-8"))
            if (
                not isinstance(preflight, dict)
                or preflight.get("schema") != PREFLIGHT_SCHEMA
                or str(preflight.get("sessionId")) != session_id
                or str(preflight.get("requestId")) != request_id
            ):
                raise ValueError("preflight binding changed")
            state = str(preflight.get("state"))
            messages = {
                "entering": "正在安全停止日常巡检并启动建图数据源",
                "ready": "建图数据源已连接，正在完成设备自检",
                "failed": "机器狗没有准备成功；已有系统保持安全状态，可重试",
                "expired": "等待开始超时，机器狗已恢复日常巡检系统",
            }
            if state not in messages:
                raise ValueError("unknown preflight state")
            result = {
                "state": state,
                "message": messages[state],
                "requestId": request_id,
                "updatedAt": preflight.get("updatedAt"),
            }
            failure = preflight.get("failure")
            if state == "failed" and isinstance(failure, dict):
                result["supportStage"] = str(failure.get("stage", "unknown"))
            return result
        except (OSError, ValueError, TypeError):
            return {
                "state": "failed",
                "message": "设备准备记录无法核对，请联系工程人员",
                "requestId": request_id,
                "supportStage": "reading_preflight_record",
            }

    @staticmethod
    def capture_setup_status(
        snapshot: Dict[str, Any],
        device: Dict[str, Any],
        preparation: Dict[str, Any],
    ) -> Dict[str, Any]:
        prepared_route_ready = len(
            snapshot["coverage"]["target"].get("route", [])
        ) >= 2
        target_mode = str(snapshot.get("context", {}).get("captureTargetMode", ""))
        discovery_selected = target_mode == "discover_route"
        target_ready = prepared_route_ready or discovery_selected
        device_ready = device.get("state") == "ready"
        preparation_state = str(preparation.get("state", "not_requested"))
        preparation_ready = preparation_state == "ready"
        can_start = (
            snapshot.get("state") == "new"
            and target_ready
            and preparation_ready
            and device_ready
        )
        if not target_ready:
            reason = "本次要采集的路线或范围还没有同步"
        elif preparation_state == "not_requested":
            reason = "请先连接机器狗并完成自动检查"
        elif preparation_state in {"requested", "entering"}:
            reason = str(preparation.get("message", "正在准备机器狗"))
        elif preparation_state in {"failed", "expired", "unavailable"}:
            reason = str(preparation.get("message", "机器狗没有准备成功"))
        elif not device_ready:
            reason = str(device.get("message", "设备还没有就绪"))
        else:
            reason = "设备和采集范围已就绪"
        return {
            "canStart": can_start,
            "targetReady": target_ready,
            "preparedRouteReady": prepared_route_ready,
            "targetMode": target_mode or (
                "prepared_route" if prepared_route_ready else None
            ),
            "canStartDiscovery": snapshot.get("state") == "new" and device_ready,
            "deviceReady": device_ready,
            "preparation": preparation,
            "preparationReady": preparation_ready,
            "preparing": preparation_state in {"requested", "entering"},
            "canPrepare": (
                snapshot.get("state") == "new"
                and target_ready
                and preparation_state
                in {"not_requested", "failed", "expired"}
            ),
            "reason": reason,
        }

    @staticmethod
    def _route_length(points) -> float:
        return sum(
            math.hypot(right[0] - left[0], right[1] - left[1])
            for left, right in zip(points[:-1], points[1:])
        )

    def _decorate_route_discovery(self, snapshot: Dict[str, Any]) -> None:
        context = snapshot.get("context", {})
        discovery = context.get("routeDiscovery")
        if (
            context.get("captureTargetMode") != "discover_route"
            or not isinstance(discovery, dict)
            or discovery.get("state") != "recording"
        ):
            return
        trace = discovery.get("route", [])
        if not isinstance(trace, list):
            trace = []
        length_m = self._route_length(trace)
        can_finish = len(trace) >= 2 and length_m >= 5.0
        snapshot["coverage"]["target"] = {
            "type": "route_discovery",
            "route": trace,
            "marginM": float(discovery.get("marginM", 6.0)),
        }
        snapshot["coverage"]["guidance"] = {
            "level": "action",
            "stage": "trace",
            "code": "REFERENCE_ROUTE_DISCOVERY",
            "message": (
                "沿着未来希望机器狗巡检的路线继续往前走"
                if trace
                else "从未来巡检路线的起点开始往前走"
            ),
            "reason": "第一遍只确定巡检范围；走完后系统才会逐段安排补采",
            "highlightPath": [],
            "entryPoint": None,
            "exitPoint": None,
            "entryDistanceM": None,
            "tracedLengthM": round(length_m, 1),
            "canFinish": can_finish,
        }

    def _record_route_discovery_pose(
        self,
        sensor_x: float,
        sensor_y: float,
        heading_rad: float,
        timestamp: float,
    ) -> bool:
        context = self.session.context
        if context.get("captureTargetMode") != "discover_route":
            return False
        discovery = context.get("routeDiscovery")
        if not isinstance(discovery, dict) or discovery.get("state") != "recording":
            raise SessionError("route discovery state is invalid")
        trace = [list(point) for point in discovery.get("route", [])]
        samples = [dict(sample) for sample in discovery.get("samples", [])]
        point = [float(sensor_x), float(sensor_y)]
        if trace and math.hypot(point[0] - trace[-1][0], point[1] - trace[-1][1]) < 0.75:
            return False
        if len(trace) >= 5000:
            raise SessionError("reference route contains too many points")
        values = (float(sensor_x), float(sensor_y), float(heading_rad), float(timestamp))
        if not all(math.isfinite(value) for value in values):
            raise SessionError("reference route pose must be finite")
        if samples and values[3] <= float(samples[-1]["timestamp"]):
            raise SessionError("reference route timestamps must increase")
        trace.append(point)
        samples.append(
            {
                "timestamp": values[3],
                "pose": [values[0], values[1], values[2]],
            }
        )
        margin_m = float(discovery.get("marginM", 6.0))
        if len(trace) >= 2:
            self.session.coverage.set_route_target(trace, margin_m=margin_m)
        self.session.context["routeDiscovery"] = {
            **discovery,
            "route": trace,
            "samples": samples,
            "lengthM": round(self._route_length(trace), 3),
            "updatedAt": time.time(),
        }
        return True

    def _finish_route_discovery(self) -> None:
        if self.session.state not in {"capturing", "paused"}:
            raise SessionError("reference route can finish only during capture")
        discovery = self.session.context.get("routeDiscovery")
        if (
            self.session.context.get("captureTargetMode") != "discover_route"
            or not isinstance(discovery, dict)
            or discovery.get("state") != "recording"
        ):
            raise SessionError("reference route discovery is not active")
        trace = discovery.get("route")
        if not isinstance(trace, list) or len(trace) < 2 or self._route_length(trace) < 5.0:
            raise SessionError("请至少沿未来巡检路线向前走 5 米")
        margin_m = float(discovery.get("marginM", 6.0))
        self.session.coverage.set_route_target(trace, margin_m=margin_m)
        self.session.context["captureTargetMode"] = "prepared_route"
        self.session.context["referenceRouteSource"] = "field_trace"
        self.session.context["routeDiscovery"] = {
            **discovery,
            "state": "completed",
            "lengthM": round(self._route_length(trace), 3),
            "completedAt": time.time(),
        }
        self.session.touch()

    def mapping_status(self, snapshot: Dict[str, Any]) -> Dict[str, Any]:
        if self.review_version_id:
            result = {
                "state": "review_ready",
                "message": "审阅地图已生成",
            }
            try:
                job = self._mapping_job(snapshot)
                quality = self._mapping_quality_status(job) if job is not None else None
            except ValueError:
                quality = None
            if quality is not None:
                result["quality"] = quality
            return result
        try:
            job = self._mapping_job(snapshot)
        except ValueError as exc:
            return {
                "state": "mapping_failed",
                "message": "制图任务记录无法核对，请联系工程人员",
                "jobState": "invalid",
                "failureStage": "reading_job_record",
                "supportId": str(snapshot.get("sessionId", "unknown")),
            }
        if job is not None:
            state = str(job["state"])
            quality = self._mapping_quality_status(job)
            labels = {
                "recording": "正在保存本次原始雷达数据",
                "sealing": "正在完整收尾并核对原始数据",
                "mapping_mode_exit_pending": "原始数据已封存，正在恢复日常巡检系统",
                "sealed": "原始数据已校验，正在等待制图",
                "glim_prepared": "原始数据已校验，正在准备制图",
                "glim_running": "GLIM 正在构建地图",
                "glim_complete": "地图几何已生成，正在准备审阅数据",
                "reference_route_ready": "现场路线已注册到新地图，正在准备审阅数据",
                "review_build_ready": "地图几何已生成，正在准备审阅数据",
                "building_review_artifacts": "正在生成三维地图和二维总览",
                # This is intentionally not review_ready. Cross-acquisition
                # stability evidence and field-fact questions still have to
                # be generated before an operator may make decisions.
                "review_artifacts_ready": "地图几何和二维总览已生成，正在生成跨次对照",
                "extracting_stability": "正在对照去程、回程和复访采集",
                "stability_observations_ready": "跨次对照已生成，正在整理需要确认的现场事实",
                "review_tasks_ready": "审阅问题已生成，等待封存审阅地图版本",
                "review_version_published": "审阅地图已准备好，可以开始逐条确认",
            }
            if state == "failed":
                failure = job.get("failure")
                stage = (
                    str(failure.get("stage", "unknown"))
                    if isinstance(failure, dict)
                    else "unknown"
                )
                recovery = job.get("mappingModeRecovery")
                restoring = (
                    isinstance(recovery, dict)
                    and recovery.get("state") == "pending"
                )
                result = {
                    "state": (
                        "mapping_failed_recovering"
                        if restoring
                        else "mapping_failed"
                    ),
                    "message": (
                        "原始数据保存已停止；系统正在恢复日常巡检，请停在原地"
                        if restoring
                        else "制图流程已停止，请保持现有数据不动并联系工程人员"
                    ),
                    "jobState": state,
                    "failureStage": stage,
                    "supportId": str(job["sessionId"]),
                }
                if quality is not None:
                    result["quality"] = quality
                return result
            result = {
                "state": state,
                "message": labels[state],
                "jobState": state,
                "supportId": str(job["sessionId"]),
            }
            if state == "review_version_published":
                result["state"] = "review_available"
                result["reviewVersionId"] = job.get("reviewVersionId")
            if quality is not None:
                result["quality"] = quality
            return result
        if snapshot.get("state") == "ready_to_build":
            return {
                "state": "awaiting_service",
                "message": "原始数据已封存，正在等待制图服务接手",
            }
        if snapshot.get("state") in {"capturing", "paused", "capture_review"}:
            return {
                "state": "recording_starting",
                "message": "采集后台正在接手本次任务",
            }
        return {
            "state": "not_started",
            "message": "采集完成后才会生成审阅地图",
        }

    @staticmethod
    def _read_small_json(path: Path, schema: str) -> Dict[str, Any]:
        if (
            path.is_symlink()
            or not path.is_file()
            or path.stat().st_size > MAPPING_DIAGNOSTIC_JSON_LIMIT
        ):
            raise ValueError("mapping diagnostic JSON is unavailable")
        payload = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(payload, dict) or payload.get("schema") != schema:
            raise ValueError("mapping diagnostic JSON has the wrong schema")
        return payload

    def _mapping_build_root(self, job: Dict[str, Any]) -> Optional[Path]:
        if self.mapping_jobs_root is None:
            return None
        build_id = str(job.get("reviewBuildId", ""))
        if not SAFE_SESSION_ID.fullmatch(build_id):
            return None
        build_root = (self.mapping_jobs_root / "builds" / build_id).resolve()
        try:
            build_root.relative_to(self.mapping_jobs_root)
        except ValueError:
            return None
        if build_root.is_symlink() or not build_root.is_dir():
            return None
        return build_root

    def _mapping_quality_status(
        self, job: Dict[str, Any]
    ) -> Optional[Dict[str, Any]]:
        build_root = self._mapping_build_root(job)
        if build_root is None:
            return None
        quality_root = build_root / "artifacts" / "quality"
        try:
            result = self._read_small_json(
                quality_root / "result.json", MAPPING_QUALITY_RESULT_SCHEMA
            )
            metrics = self._read_small_json(
                quality_root / "metrics.json", MAPPING_QUALITY_METRICS_SCHEMA
            )
        except (OSError, ValueError, TypeError, json.JSONDecodeError):
            return None
        images = {}
        records = metrics.get("diagnosticImages")
        if isinstance(records, dict):
            for name, record in records.items():
                if not isinstance(record, dict):
                    continue
                filename = str(record.get("path", ""))
                if not re.fullmatch(r"[A-Za-z0-9_.-]+\.png", filename):
                    continue
                candidate = quality_root / "images" / filename
                if candidate.is_file() and not candidate.is_symlink():
                    images[str(name)] = (
                        "/api/v1/mapping/diagnostics/quality/images/" + filename
                    )
        events = []
        event_path = build_root / "logs" / "events.jsonl"
        try:
            if (
                not event_path.is_symlink()
                and event_path.is_file()
                and event_path.stat().st_size <= MAPPING_DIAGNOSTIC_JSON_LIMIT
            ):
                for raw in event_path.read_text(encoding="utf-8").splitlines()[
                    -MAPPING_DIAGNOSTIC_EVENT_LIMIT:
                ]:
                    event = json.loads(raw)
                    if not isinstance(event, dict):
                        continue
                    details = event.get("details")
                    safe_details = {}
                    if isinstance(details, dict):
                        for key in (
                            "failureCodes",
                            "poseCount",
                            "submapCount",
                            "trajectoryDistanceM",
                            "taskCount",
                            "visualComparisonPassCount",
                            "comparisonCloudCount",
                            "versionId",
                        ):
                            if key in details:
                                safe_details[key] = details[key]
                    events.append(
                        {
                            "occurredAt": event.get("occurredAt"),
                            "stage": str(event.get("stage", "unknown")),
                            "state": str(event.get("state", "unknown")),
                            "details": safe_details,
                        }
                    )
        except (OSError, ValueError, TypeError, json.JSONDecodeError):
            events = []
        return {
            "state": str(result.get("state", "unknown")),
            "geometryEligible": result.get("geometryEligible") is True,
            "failureCodes": list(result.get("failureCodes", [])),
            "warningCodes": list(result.get("warningCodes", [])),
            "policy": result.get("policy", {}),
            "metrics": {
                "declaredVertexCount": metrics.get("declaredVertexCount"),
                "finiteFraction": metrics.get("finiteFraction"),
                "spanM": metrics.get("spanM"),
                "horizontalSpanM": metrics.get("horizontalSpanM"),
                "density": metrics.get("density"),
                "groundPlaneEstimate": metrics.get("groundPlaneEstimate"),
                "trajectory": metrics.get("trajectory"),
            },
            "images": images,
            "events": events,
            "reportUrl": "/api/v1/mapping/diagnostics/quality/report.html",
        }

    def mapping_diagnostic(self, relative_path: str) -> Path:
        job = self._mapping_job(self._snapshot_with_host_storage())
        if job is None:
            raise ValueError("mapping job is unavailable")
        build_root = self._mapping_build_root(job)
        if build_root is None:
            raise ValueError("mapping build is unavailable")
        allowed = re.fullmatch(
            r"quality/(?:report\.html|result\.json|metrics\.json|manifest\.json|images/[A-Za-z0-9_.-]+\.png)",
            relative_path,
        )
        if allowed is None:
            raise ValueError("mapping diagnostic path is not allowed")
        candidate = (build_root / "artifacts" / relative_path).resolve()
        try:
            candidate.relative_to(build_root / "artifacts")
        except ValueError as exc:
            raise ValueError("mapping diagnostic path escapes its build") from exc
        if candidate.is_symlink() or not candidate.is_file():
            raise ValueError("mapping diagnostic is unavailable")
        return candidate

    def _mapping_job(self, snapshot: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        if self.mapping_intake_root is None:
            return None
        session_id = str(snapshot.get("sessionId", ""))
        if not SAFE_SESSION_ID.fullmatch(session_id):
            raise ValueError("invalid delivery session id")
        job_directory = self.mapping_intake_root / session_id
        job_path = job_directory / "job.json"
        if not job_path.exists():
            return None
        if job_directory.is_symlink() or job_path.is_symlink() or not job_path.is_file():
            raise ValueError("mapping job record is not a regular file")
        try:
            if job_path.stat().st_size > 1024 * 1024:
                raise ValueError("mapping job record is too large")
            job = json.loads(job_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise ValueError("invalid mapping job record: %s" % exc)
        if not isinstance(job, dict) or job.get("schema") != MAPPING_JOB_SCHEMA:
            raise ValueError("unsupported mapping job schema")
        for key in ("sessionId", "siteId", "operator"):
            if str(job.get(key, "")) != str(snapshot.get(key, "")):
                raise ValueError("mapping job belongs to another delivery %s" % key)
        if job.get("state") not in MAPPING_JOB_STATES:
            raise ValueError("unsupported mapping job state")
        return job

    def release_readiness(self, route_status: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        release_job_id = self.session.context.get("releaseJobId")
        if release_job_id and self.release_pipeline is not None:
            try:
                job = self.release_pipeline.status(str(release_job_id))
                if (
                    job.get("reviewVersionId") == self.review_version_id
                    and job.get("reviewManifestHash") == self.review_manifest_hash
                    and job.get("state") != "cancelled"
                ):
                    last_validation = job.get("lastValidationRun")
                    validation_failed = (
                        isinstance(last_validation, dict)
                        and last_validation.get("passed") is False
                    )
                    labels = {
                        "prepared": "候选版本已冻结，等待生成定位地图",
                        "localization_map_ready": "定位地图已生成，等待自动回放验证",
                        "validated": "自动验证已通过，等待封存 release 版本",
                        "published": "release 版本已封存，等待受控激活",
                        "active": "这版地图已在真机激活，并封存静态安全回执",
                        "localization_map_failed": "定位地图生成失败，需要工程处理",
                    }
                    rollout_reader = getattr(
                        self.release_pipeline, "robot_rollout_status", None
                    )
                    rollout = (
                        rollout_reader(str(release_job_id))
                        if callable(rollout_reader)
                        else None
                    )
                    deployment = {
                        "state": "not_requested",
                        "message": "验证版本已封存，等待现场确认下发",
                    }
                    if rollout is not None:
                        rollout_state = str(rollout.get("state"))
                        rollout_labels = {
                            "queued": "下发任务已排队，请保持机器狗停在安全区域",
                            "running": "正在核对并下发到当前机器狗，请勿移动机器狗",
                            "completed": "狗端已激活精确版本，并通过静态零运动检查",
                            "failed": "本次下发没有完成，请保持现状并联系工程人员",
                        }
                        deployment = {
                            "state": rollout_state,
                            "message": rollout_labels[rollout_state],
                            "requestId": rollout.get("requestId"),
                            "requestedAt": rollout.get("requestedAt"),
                            "requestedBy": rollout.get("requestedBy"),
                            "staticCommissioningReceiptHash": job.get(
                                "staticCommissioningReceiptHash"
                            ),
                        }
                    if validation_failed:
                        failed_gates = set(
                            str(name)
                            for name in last_validation.get("failures", {})
                        )
                        plain_reasons = []
                        if "reviewComplete" in failed_gates:
                            plain_reasons.append("现场事实证据不完整")
                        if "localizationValidated" in failed_gates:
                            plain_reasons.append("定位在部分起点或路段不稳定")
                        if "routeValidated" in failed_gates:
                            plain_reasons.append("路线精度或沿途测量检查点不足")
                        if "safetyGatePassed" in failed_gates:
                            plain_reasons.append("绕障、停车或算力验证未通过")
                        if "validationInfrastructure" in failed_gates:
                            plain_reasons.append("回放数据或验证程序需要工程检查")
                        return {
                            "state": "job_validation_failed",
                            "ready": False,
                            "reason": "；".join(plain_reasons) or "自动工程验证未通过",
                            "jobId": job.get("jobId"),
                            "jobState": job.get("state"),
                            "lastValidation": last_validation,
                            "releaseVersionId": job.get("releaseVersionId"),
                            "deployment": deployment,
                        }
                    return {
                        "state": "job_" + str(job.get("state")),
                        "ready": job.get("state") in {"validated", "published", "active"},
                        "reason": labels.get(
                            str(job.get("state")),
                            "发布任务正在由工程服务处理",
                        ),
                        "jobId": job.get("jobId"),
                        "jobState": job.get("state"),
                        "lastValidation": last_validation,
                        "releaseVersionId": job.get("releaseVersionId"),
                        "deployment": deployment,
                    }
            except ReleaseError:
                pass
        summary = self.session.review.summary()
        if not self.review_version_id or not self.review_manifest_hash:
            return {
                "state": "needs_review_map",
                "ready": False,
                "reason": "还没有打开经过封存的审阅地图",
            }
        if summary["pending"]:
            return {
                "state": "needs_field_review",
                "ready": False,
                "reason": "还有 %d 条现场事实没有回答" % summary["pending"],
            }
        if summary["deferred"]:
            return {
                "state": "needs_more_evidence",
                "ready": False,
                "reason": "有 %d 处选择了无法确认，需要补采或工程复核"
                % summary["deferred"],
            }
        route_status = route_status or self.route_draft_status()
        if route_status.get("ready") is not True:
            return {
                "state": "needs_route",
                "ready": False,
                "reason": str(route_status.get("reason", "请先确认巡检路线")),
            }
        if self.release_pipeline is None:
            return {
                "state": "validation_service_unavailable",
                "ready": False,
                "reason": "工程验证服务尚未配置，路线已保存但不能发布",
            }
        if self.release_calibration_bundle is None:
            return {
                "state": "calibration_not_ready",
                "ready": False,
                "reason": "这条狗的雷达安装角度和位置尚未通过验证，当前地图可以审阅但不能发布",
            }
        return {
            "state": "ready_for_validation",
            "ready": True,
            "reason": "审阅证据和路线已经齐全，可以开始自动工程验证",
        }

    def _invalidate_release(self, reason: str) -> None:
        job_id = self.session.context.get("releaseJobId")
        if job_id and self.release_pipeline is not None:
            try:
                job = self.release_pipeline.status(str(job_id))
                if job.get("state") != "active":
                    self.release_pipeline.cancel(
                        str(job_id),
                        cancelled_by=self.session.operator or "site-console",
                        reason=reason,
                    )
            except ReleaseError:
                pass
        self.session.update_context({"releaseJobId": None})

    def request_release_validation(self) -> None:
        if self.release_pipeline is None:
            raise SessionError("engineering validation service is not configured")
        route_status = self.route_draft_status()
        readiness = self.release_readiness(route_status)
        if readiness.get("state", "").startswith("job_"):
            return
        if readiness.get("ready") is not True:
            raise SessionError(str(readiness.get("reason", "release inputs are not ready")))
        audit = self.review_audit()
        route = self.route_artifact()
        route_hash = hashlib.sha256(
            json.dumps(
                route,
                ensure_ascii=False,
                sort_keys=True,
                separators=(",", ":"),
            ).encode("utf-8")
        ).hexdigest()
        job_id = "release-%s-%s" % (audit["auditHash"][:12], route_hash[:12])
        self.release_pipeline.prepare(
            job_id=job_id,
            review_version_id=str(self.review_version_id),
            review_audit=audit,
            route=route,
            calibration_bundle=self.release_calibration_bundle.to_dict(),
            created_by=self.session.operator,
        )
        self.session.update_context({"releaseJobId": job_id})

    def request_release_activation(self, payload: Dict[str, Any]) -> None:
        if self.release_pipeline is None:
            raise SessionError("robot rollout service is not configured")
        readiness = self.release_readiness()
        if readiness.get("jobState") != "published":
            raise SessionError("only a published validated version can be sent")
        version_id = self._required_text(payload, "versionId")
        if version_id != readiness.get("releaseVersionId"):
            raise SessionError("activation version does not match the visible release")
        if payload.get("stationaryConfirmed") is not True:
            raise SessionError("confirm that the robot is stationary in a safe area")
        self.release_pipeline.request_robot_rollout(
            str(readiness["jobId"]),
            requested_by=self.session.operator,
            stationary_confirmed=True,
        )

    def map_manifest(self, version_id: str) -> Dict[str, Any]:
        if self.map_store is None:
            raise MapStoreError("map store is not configured")
        return self.map_store.verify(version_id)

    def map_artifact(
        self,
        version_id: str,
        artifact_name: str,
        relative_path: str,
    ) -> Path:
        if self.map_store is None:
            raise MapStoreError("map store is not configured")
        return self.map_store.resolve_artifact(
            version_id,
            artifact_name,
            relative_path,
        )

    def review_audit(self) -> Dict[str, Any]:
        if not self.review_version_id or not self.review_manifest_hash:
            raise SessionError("no immutable review map is open")
        summary = self.session.review.summary()
        if summary["pending"]:
            raise SessionError(
                "review still has %d unanswered task(s)" % summary["pending"]
            )
        records = []
        for task in sorted(
            self.session.review.tasks.values(), key=lambda item: item.task_id
        ):
            records.append(
                {
                    "taskId": task.task_id,
                    "kind": task.kind,
                    "decision": task.decision,
                    "state": task.state,
                    "note": task.note,
                    "decidedBy": task.decided_by,
                    "decidedAt": task.decided_at,
                    "decisionHistory": [dict(item) for item in task.decision_history],
                }
            )
        audit = {
            "schema": "go2.review_audit.v1",
            "siteId": self.session.site_id,
            "sourceReviewVersionId": self.review_version_id,
            "sourceReviewManifestHash": self.review_manifest_hash,
            "operator": self.session.operator,
            # Stable until another reviewed fact changes, so this JSON can be
            # hashed and used as release evidence without a timing race.
            "exportedAt": self.session.updated_at,
            "summary": summary,
            "decisions": records,
        }
        audit["auditHash"] = hashlib.sha256(
            json.dumps(
                audit,
                ensure_ascii=False,
                sort_keys=True,
                separators=(",", ":"),
            ).encode("utf-8")
        ).hexdigest()
        return audit

    def _forbidden_review_regions(self):
        return [
            task.to_dict()
            for task in self.session.review.tasks.values()
            if task.kind == "traversability" and task.decision == "forbid"
        ]

    def route_draft_status(self) -> Dict[str, Any]:
        draft = self.session.context.get("routeDraft")
        if not isinstance(draft, dict):
            return {
                "state": "not_created",
                "ready": False,
                "reason": "请先在已审阅地图上确认巡检路线",
                "route": None,
            }
        try:
            if not self.review_version_id:
                raise RouteError("no review map is open")
            if draft.get("reviewVersionId") != self.review_version_id:
                raise RouteError("route draft belongs to another review map")
            if self.session.review.summary()["pending"]:
                raise RouteError("现场事实审阅尚未完成")
            route = parse_route(draft.get("route"))
            validate_route_forbidden_regions(
                route,
                self._forbidden_review_regions(),
                clearance_m=0.45,
            )
            return {
                "state": "ready_for_validation",
                "ready": True,
                "reason": "路线已保存，下一步由系统自动验证定位与安全",
                "route": draft["route"],
                "routeLengthM": round(route.length_m, 3),
                "updatedAt": draft.get("updatedAt"),
                "updatedBy": draft.get("updatedBy"),
            }
        except (RouteError, TypeError, ValueError) as exc:
            return {
                "state": "needs_attention",
                "ready": False,
                "reason": str(exc),
                "route": draft.get("route"),
                "updatedAt": draft.get("updatedAt"),
                "updatedBy": draft.get("updatedBy"),
            }

    def save_route_draft(self, payload: Dict[str, Any]) -> None:
        if not self.review_version_id or not self.review_manifest_hash:
            raise SessionError("open an immutable review map before editing a route")
        if self.session.review.summary()["pending"]:
            raise SessionError("finish the guided field-fact review before editing a route")
        requested_version = self._required_text(payload, "reviewVersionId")
        if requested_version != self.review_version_id:
            raise SessionError("route draft reviewVersionId is not the open map")
        points = payload.get("points")
        if not isinstance(points, list):
            raise SessionError("route points must be an array")
        artifact = route_payload(self._required_text(payload, "routeId"), points)
        route = parse_route(artifact)
        validate_route_forbidden_regions(
            route,
            self._forbidden_review_regions(),
            clearance_m=0.45,
        )
        if route.length_m < 1.0:
            raise SessionError("route must be at least 1m long")
        self._invalidate_release("巡检路线被现场人员修改")
        self.session.update_context(
            {
                "routeDraft": {
                    "schema": "go2.route_draft.v1",
                    "reviewVersionId": self.review_version_id,
                    "reviewManifestHash": self.review_manifest_hash,
                    "route": artifact,
                    "updatedAt": time.time(),
                    "updatedBy": self.session.operator,
                }
            }
        )

    def route_artifact(self) -> Dict[str, Any]:
        status = self.route_draft_status()
        if status.get("ready") is not True:
            raise SessionError("route artifact is not ready: %s" % status.get("reason"))
        return dict(status["route"])

    def mutate(self, path: str, payload: Dict[str, Any]) -> Dict[str, Any]:
        if path == "/api/v1/calibration/start":
            if self.mount_calibration_store is None:
                raise SessionError("安装标定后台尚未配置")
            self.mount_calibration_store.request("prepare", payload)
        elif path == "/api/v1/calibration/arm":
            if self.mount_calibration_store is None:
                raise SessionError("安装标定后台尚未配置")
            self.mount_calibration_store.request("arm", payload)
        elif path == "/api/v1/calibration/cancel":
            if self.mount_calibration_store is None:
                raise SessionError("安装标定后台尚未配置")
            self.mount_calibration_store.request("cancel", payload)
        elif path == "/api/v1/session/prepare":
            if self.session.state != "new":
                raise SessionError("设备只能在新采集开始前准备")
            requested_mode = str(payload.get("targetMode", "")).strip()
            if requested_mode == "prepared_route":
                if len(self.session.coverage.target_route) < 2:
                    raise SessionError("本次要采集的路线或范围还没有同步")
            elif requested_mode != "discover_route":
                raise SessionError("请选择使用已有路线，或这是全新场地")
            self.session.update_context(
                {
                    "captureTargetMode": requested_mode,
                    "captureDraft": {
                        "siteId": self._required_text(payload, "siteId"),
                        "operator": self._required_text(payload, "operator"),
                        "targetMode": requested_mode,
                    },
                    "capturePreparation": {
                        "schema": PREPARATION_REQUEST_SCHEMA,
                        "requestId": "prepare-" + uuid.uuid4().hex,
                        "requestedAt": time.time(),
                    },
                }
            )
        elif path == "/api/v1/session/start":
            requested_mode = str(payload.get("targetMode", "")).strip()
            prepared_mode = str(
                self.session.context.get("captureTargetMode", "")
            ).strip()
            if requested_mode and prepared_mode and requested_mode != prepared_mode:
                raise SessionError("采集范围在设备准备后发生了变化，请重新准备")
            requested_mode = requested_mode or prepared_mode
            if requested_mode == "discover_route":
                if self.session.state != "new":
                    raise SessionError("route discovery must be selected before capture")
                self.session.update_context(
                    {
                        "captureTargetMode": "discover_route",
                        "routeDiscovery": {
                            "schema": "go2.reference_route_discovery.v1",
                            "state": "recording",
                            "route": [],
                            "samples": [],
                            "marginM": 6.0,
                            "minimumFinishLengthM": 5.0,
                        },
                    }
                )
            elif requested_mode == "prepared_route":
                self.session.update_context({"captureTargetMode": "prepared_route"})
            elif len(self.session.coverage.target_route) >= 2:
                self.session.update_context({"captureTargetMode": "prepared_route"})
            live_snapshot = self._snapshot_with_host_storage()
            setup = self.capture_setup_status(
                live_snapshot,
                self.device_status(live_snapshot),
                self.capture_preparation_status(live_snapshot),
            )
            if setup["canStart"] is not True:
                raise SessionError(str(setup["reason"]))
            self.session.start(
                self._required_text(payload, "siteId"),
                self._required_text(payload, "operator"),
            )
        elif path == "/api/v1/session/pause":
            self.session.transition("paused")
        elif path == "/api/v1/session/resume":
            self.session.transition("capturing")
        elif path == "/api/v1/session/capture-review":
            if self.session.context.get("captureTargetMode") == "discover_route":
                raise SessionError("请先完成第一遍参考路线")
            self.session.transition("capture_review")
        elif path == "/api/v1/target/discovery/finish":
            self._finish_route_discovery()
        elif path == "/api/v1/session/ready-to-build":
            self.session.transition("ready_to_build")
        elif path == "/api/v1/health":
            health = payload.get("health")
            if not isinstance(health, dict):
                raise SessionError("health must be an object")
            self.session.update_health(health)
        elif path == "/api/v1/target/route":
            route = payload.get("route")
            if not isinstance(route, list):
                raise SessionError("route must be a list")
            parsed = [(float(point[0]), float(point[1])) for point in route]
            self.session.coverage.set_route_target(
                parsed,
                margin_m=float(payload.get("marginM", 6.0)),
            )
            self.session.update_context(
                {
                    "captureTargetMode": "prepared_route",
                    "referenceRouteSource": "project_route",
                }
            )
        elif path == "/api/v1/scan":
            if self.session.state != "capturing":
                raise SessionError("scan accepted only while capturing")
            if self.mapping_intake_root is not None:
                job = self._mapping_job(self.session.snapshot())
                if job is None or job.get("state") != "recording":
                    raise SessionError("采集后台尚未确认原始数据正在保存")
            observed = payload.get("observedPoints")
            if not isinstance(observed, list):
                raise SessionError("observedPoints must be a list")
            sensor_x = float(payload["sensorX"])
            sensor_y = float(payload["sensorY"])
            heading_rad = float(payload["headingRad"])
            timestamp = float(payload.get("timestamp", time.time()))
            live_cloud_preview = self._parse_live_cloud_preview(payload)
            discovery_changed = self._record_route_discovery_pose(
                sensor_x,
                sensor_y,
                heading_rad,
                timestamp,
            )
            self.session.coverage.record_scan(
                sensor_x=sensor_x,
                sensor_y=sensor_y,
                heading_rad=heading_rad,
                observed_points=[(float(point[0]), float(point[1])) for point in observed],
                pass_id=self._required_text(payload, "passId"),
                timestamp=timestamp,
                overlap=float(payload.get("overlap", 0.0)),
                information=float(payload.get("information", 0.0)),
                dynamic_fraction=(
                    None
                    if payload.get("dynamicFraction") is None
                    else float(payload["dynamicFraction"])
                ),
                speed_mps=float(payload.get("speedMps", 0.0)),
            )
            if live_cloud_preview is not None:
                # Use the already parsed event timestamp so the preview and the
                # 2D coverage decision describe the exact same LiDAR frame.
                live_cloud_preview["capturedAt"] = timestamp
                self.live_cloud_preview = live_cloud_preview
            if discovery_changed:
                self.session.update_context(
                    {"routeDiscovery": self.session.context["routeDiscovery"]}
                )
            else:
                self.session.touch()
        elif path == "/api/v1/review/decision":
            self.session.review.decide(
                task_id=self._required_text(payload, "taskId"),
                decision=self._required_text(payload, "decision"),
                operator=self.session.operator,
                note=str(payload.get("note", "")),
            )
            self._invalidate_release("现场事实审阅结果被修改")
            self.session.touch()
        elif path == "/api/v1/review/open-map":
            self.open_review_version(
                self._required_text(payload, "versionId"),
                self._required_text(payload, "operator"),
            )
        elif path == "/api/v1/review/reopen":
            self.session.review.reopen(
                task_id=self._required_text(payload, "taskId"),
                operator=self.session.operator,
                reason=str(payload.get("reason", "撤回上一次现场事实判断")),
            )
            self._invalidate_release("现场事实审阅结果被撤回")
            self.session.touch()
        elif path == "/api/v1/route/draft":
            self.save_route_draft(payload)
        elif path == "/api/v1/release/request":
            self.request_release_validation()
        elif path == "/api/v1/release/activate":
            self.request_release_activation(payload)
        elif path == "/api/v1/demo/reset":
            if not self.demo:
                raise SessionError("demo reset is disabled")
            self._invalidate_release("演示会话被重置")
            # A demo reset intentionally starts a new session even when the
            # previous demo was persisted.  The first seed write atomically
            # replaces that file; loading it here would make start() reject
            # the reset as "session has already started".
            self.session = DeliverySession(
                state_path=self.state_path,
                restore_existing=False,
            )
            self._seed_demo()
        elif path == "/api/v1/demo/complete-capture":
            if not self.demo:
                raise SessionError("demo capture completion is disabled")
            if self.session.state not in {
                "capturing",
                "paused",
                "capture_review",
            }:
                raise SessionError("demo capture is not open")
            self._complete_demo_coverage()
        else:
            raise KeyError(path)
        if path in {"/api/v1/health", "/api/v1/scan"}:
            return {
                "schema": "go2.site_console_ingest_ack.v1",
                "accepted": True,
                "sessionId": self.session.session_id,
                "updatedAt": self.session.updated_at,
            }
        return self.status()

    def open_review_version(self, version_id: str, operator: str) -> None:
        if self.map_store is None:
            raise MapStoreError("map store is not configured")
        manifest = self.map_store.verify(version_id)
        if manifest["purpose"] != "review":
            raise MapStoreError("site console can only open a review map")
        self._invalidate_release("打开了新的审阅地图版本")
        tasks_path = self.map_store.resolve_artifact(version_id, "review_tasks")
        try:
            task_payload = json.loads(tasks_path.read_text(encoding="utf-8"))
            queue = ReviewQueue.from_dict(task_payload)
        except (OSError, ValueError) as exc:
            raise MapStoreError("review task artifact cannot be opened: %s" % exc)
        normalized_operator = operator.strip()
        if self.session.state == "new":
            self.session.start(manifest["siteId"], normalized_operator)
        elif self.session.site_id != manifest["siteId"]:
            raise SessionError("review map belongs to another site")
        elif self.session.operator != normalized_operator:
            raise SessionError("another operator already owns this delivery session")
        self.session.review = queue
        reference_record = manifest.get("artifacts", {}).get("reference_route")
        if isinstance(reference_record, dict):
            reference_path = self.map_store.resolve_artifact(
                version_id, "reference_route"
            )
            try:
                reference_payload = json.loads(
                    reference_path.read_text(encoding="utf-8")
                )
                waypoints = reference_payload["waypoints"]
                reference_points = [
                    (float(point["x"]), float(point["y"])) for point in waypoints
                ]
                corridor_margin = float(
                    reference_payload.get("corridorMarginM", 6.0)
                )
            except (KeyError, OSError, TypeError, ValueError) as exc:
                raise MapStoreError(
                    "map reference route cannot be opened: %s" % exc
                )
            self.session.coverage.set_route_target(
                reference_points, margin_m=corridor_margin
            )
            self.session.update_context(
                {
                    "referenceRouteSource": "registered_field_trace",
                    "referenceRouteArtifactSha256": reference_payload.get(
                        "artifactSha256"
                    ),
                }
            )
        self.review_version_id = manifest["versionId"]
        self.review_manifest_hash = manifest["manifestHash"]
        self.session.update_context(
            {
                "reviewVersionId": self.review_version_id,
                "reviewManifestHash": self.review_manifest_hash,
            }
        )

    @staticmethod
    def _required_text(payload: Dict[str, Any], key: str) -> str:
        value = payload.get(key)
        if not isinstance(value, str) or not value.strip():
            raise SessionError("%s is required" % key)
        return value.strip()

    @staticmethod
    def _demo_live_cloud(route) -> Dict[str, Any]:
        """Build an unmistakably 3D, deterministic preview for product demos."""
        samples = []
        for start, end in zip(route[:-1], route[1:]):
            dx = end[0] - start[0]
            dy = end[1] - start[1]
            length = math.hypot(dx, dy)
            if length <= 1.0e-9:
                continue
            steps = max(1, int(math.ceil(length / 0.8)))
            forward = (dx / length, dy / length)
            side = (-forward[1], forward[0])
            for index in range(steps):
                ratio = index / steps
                center = (start[0] + dx * ratio, start[1] + dy * ratio)
                samples.append((center, side))
        samples.append((route[-1], samples[-1][1]))

        points = []
        for index, (center, side) in enumerate(samples):
            # Road surface plus small height variation makes rotation obvious.
            for lateral in (-4.0, -2.0, 0.0, 2.0, 4.0):
                points.append(
                    (
                        round(center[0] + side[0] * lateral, 3),
                        round(center[1] + side[1] * lateral, 3),
                        round(0.025 * math.sin(index * 0.31 + lateral), 3),
                    )
                )
            # Sparse vertical structures stand in for walls, curbs and fences.
            if index % 2 == 0:
                for lateral in (-4.6, 4.6):
                    for z in (0.18, 0.48, 0.82, 1.18, 1.58, 2.02):
                        points.append(
                            (
                                round(center[0] + side[0] * lateral, 3),
                                round(center[1] + side[1] * lateral, 3),
                                z,
                            )
                        )

        # A few pole-like fixed objects make the height structure legible.
        for sample_index in (22, 55, 82):
            if sample_index >= len(samples):
                continue
            center, side = samples[sample_index]
            pole_x = center[0] + side[0] * 3.5
            pole_y = center[1] + side[1] * 3.5
            for z_index in range(14):
                z = z_index * 0.22
                for angle_index in range(4):
                    angle = angle_index * math.pi / 2.0
                    points.append(
                        (
                            round(pole_x + math.cos(angle) * 0.09, 3),
                            round(pole_y + math.sin(angle) * 0.09, 3),
                            round(z, 3),
                        )
                    )

        if len(points) > MAX_LIVE_CLOUD_PREVIEW_POINTS:
            points = points[:MAX_LIVE_CLOUD_PREVIEW_POINTS]
        return {
            "frame": "odom",
            "points": points,
            "capturedAt": time.time(),
            "sourcePointCount": 148320,
        }

    def _seed_demo(self) -> None:
        self.session.start("园区-A-巡检走廊", "现场交付员")
        self.review_version_id = "demo-review-v1"
        self.review_manifest_hash = hashlib.sha256(
            b"go2-site-console-demo-review-v1"
        ).hexdigest()
        self.session.update_context(
            {
                "reviewVersionId": self.review_version_id,
                "reviewManifestHash": self.review_manifest_hash,
            }
        )
        route = [
            (0.0, 0.0),
            (18.0, 0.0),
            (30.0, 7.0),
            (48.0, 7.0),
            (62.0, -1.0),
            (78.0, -1.0),
        ]
        self.session.coverage.set_route_target(route, margin_m=5.0)
        self.session.update_health(
            {
                "lidar": "ready",
                "imu": "ready",
                "timeSync": "ready",
                "storage": "ready",
                "network": "ready",
            }
        )

        # Seed a believable partial acquisition.  The first section has two
        # opposing views, the middle one has one pass, and the last remains
        # untouched so the console can demonstrate one actionable highlight.
        cells = list(self.session.coverage.cells.values())
        stamp = time.time() - 30.0
        for index, cell in enumerate(cells):
            x, y = cell.center
            if x < 32.0:
                for pass_id, sensor_x, heading in (
                    ("outbound", x - 4.5, 0.0),
                    ("return", x + 4.5, 3.141592653589793),
                ):
                    self.session.coverage.record_scan(
                        sensor_x=sensor_x,
                        sensor_y=y,
                        heading_rad=heading,
                        observed_points=[(x, y)],
                        pass_id=pass_id,
                        timestamp=stamp + index * 0.01,
                        overlap=0.72,
                        information=0.78,
                        dynamic_fraction=0.04,
                        speed_mps=0.34,
                    )
            elif x < 46.0:
                self.session.coverage.record_scan(
                    sensor_x=x - 4.5,
                    sensor_y=y,
                    heading_rad=0.0,
                    observed_points=[(x, y)],
                    pass_id="outbound",
                    timestamp=stamp + index * 0.01,
                    overlap=0.58,
                    information=0.64,
                    dynamic_fraction=0.08,
                    speed_mps=0.34,
                )

        # The seeded scans above deliberately touch cells across the corridor.
        # Keep the demo robot marker on the route instead of inheriting the
        # sensor pose of whichever grid cell happened to be seeded last.
        self.session.coverage.robot_pose = (35.0, 7.0, 0.0)
        self.session.coverage.last_speed_mps = 0.34
        self.live_cloud_preview = self._demo_live_cloud(route)

        demo_algorithm = {
            "schema": "go2.dynamic_map_engine_contract.v1",
            "id": "dufomap",
            "name": "DUFOMap",
            "version": "1.1.1",
            "sourceUrl": "https://github.com/KTH-RPL/dufomap",
            "publicationDoi": "10.1109/LRA.2024.3387658",
            "license": "BSD-3-Clause",
            "registrationProvider": "GLIM",
            "inputPointFrame": "map",
            "inputPoseFrame": "map_to_lidar_link",
            "classificationMeaning": {
                "static": "demo static geometry",
                "dynamic": "demo dynamic geometry",
                "unknown": "demo insufficient evidence",
            },
            "parameters": {
                "mapResolutionM": 0.1,
                "reviewResolutionM": 0.25,
                "inflateHitsDistanceM": 0.2,
                "inflateUnknownDepth": 2,
            },
            "runtime": {"pythonPackage": "dufomap==1.1.1"},
        }
        demo_algorithm["contractSha256"] = hashlib.sha256(
            json.dumps(
                demo_algorithm,
                ensure_ascii=False,
                sort_keys=True,
                separators=(",", ":"),
                allow_nan=False,
            ).encode("utf-8")
        ).hexdigest()

        self.session.review.add(
            ReviewTask(
                kind="object_persistence",
                title="多次扫描不一致的区域",
                question="请核对现场：这块几何是场地的长期结构，还是本次采集才出现？",
                map_center=(25.4, 4.8, 0.9),
                bounds_min=(24.2, 3.9, 0.0),
                bounds_max=(26.7, 5.8, 1.8),
                evidence={
                    "seenSessions": 1,
                    "totalSessions": 3,
                    "confidence": 0.91,
                    "preview": "/demo/review-object-1",
                    "decisionBasis": "dufomap_static_dynamic_plus_observable_absence",
                    "algorithmContract": demo_algorithm,
                    "algorithmArtifacts": {
                        "cleanMap": {
                            "path": "clean_map.pcd",
                            "frame": "map",
                            "pointCount": 284320,
                            "sha256": "7" * 64,
                        },
                        "dynamicMap": {
                            "path": "dynamic_map.pcd",
                            "frame": "map",
                            "pointCount": 2840,
                            "sha256": "8" * 64,
                        },
                    },
                    "acquisitionComparison": [
                        {
                            "acquisitionId": "outbound-1",
                            "state": "present",
                            "observableVoxelCount": 42,
                            "hitVoxelCount": 39,
                            "componentVoxelCount": 42,
                        },
                        {
                            "acquisitionId": "return-1",
                            "state": "clear",
                            "observableVoxelCount": 42,
                            "hitVoxelCount": 0,
                            "componentVoxelCount": 42,
                        },
                        {
                            "acquisitionId": "return-2",
                            "state": "clear",
                            "observableVoxelCount": 42,
                            "hitVoxelCount": 0,
                            "componentVoxelCount": 42,
                        },
                    ],
                    "visualComparison": {
                        "schema": "go2.review_visual_comparison.v1",
                        "frame": "map",
                        "cameraContract": "same_task_bounds_v1",
                        "present": {
                            "acquisitionId": "outbound-1",
                            "artifact": "potree",
                            "metadataPath": "comparisons/outbound-1/metadata.json",
                            "metadataSha256": "1" * 64,
                            "provenancePath": "comparisons/outbound-1/provenance.json",
                            "provenanceSha256": "5" * 64,
                            "sourcePlySha256": "2" * 64,
                            "pointCount": 12000,
                        },
                        "clear": {
                            "acquisitionId": "return-1",
                            "artifact": "potree",
                            "metadataPath": "comparisons/return-1/metadata.json",
                            "metadataSha256": "3" * 64,
                            "provenancePath": "comparisons/return-1/provenance.json",
                            "provenanceSha256": "6" * 64,
                            "sourcePlySha256": "4" * 64,
                            "pointCount": 11800,
                        },
                    },
                },
                priority=92,
            )
        )
        self.session.review.add(
            ReviewTask(
                kind="traversability",
                title="现场人员圈出了一处可能禁入区域",
                question="这里是否属于机器狗长期禁止进入的范围？",
                map_center=(53.0, 3.0, 0.0),
                bounds_min=(49.0, 0.0, -0.2),
                bounds_max=(57.0, 6.0, 2.0),
                evidence={
                    "source": "operator_boundary_check",
                    "sourceLabel": "本次交付的现场范围核对",
                },
                priority=65,
            )
        )
        self.session.touch()

    def _complete_demo_coverage(self) -> None:
        """Add believable opposing demo passes without bypassing coverage rules."""
        stamp = time.time()
        for index, cell in enumerate(
            sorted(self.session.coverage.cells.values(), key=lambda item: item.key)
        ):
            x, y = cell.center
            for suffix, sensor_x, heading in (
                ("outbound", x - 4.5, 0.0),
                ("return", x + 4.5, math.pi),
            ):
                self.session.coverage.record_scan(
                    sensor_x=sensor_x,
                    sensor_y=y,
                    heading_rad=heading,
                    observed_points=[(x, y)],
                    pass_id="demo-complete-%s" % suffix,
                    timestamp=stamp + index * 0.01,
                    overlap=0.82,
                    information=0.84,
                    dynamic_fraction=0.02,
                    speed_mps=0.0,
                )
        self.session.coverage.last_speed_mps = 0.0
        self.session.touch()


class SiteConsoleHandler(BaseHTTPRequestHandler):
    server_version = "Go2SiteConsole/0.2"

    @property
    def application(self) -> SiteConsoleApplication:
        return self.server.application  # type: ignore[attr-defined]

    @property
    def static_root(self) -> Optional[Path]:
        return self.server.static_root  # type: ignore[attr-defined]

    @property
    def ingest_token(self) -> Optional[str]:
        return getattr(self.server, "ingest_token", None)

    def do_GET(self):
        self._dispatch_get(head_only=False)

    def do_HEAD(self):
        self._dispatch_get(head_only=True)

    def _dispatch_get(self, head_only: bool) -> None:
        path = unquote(urlparse(self.path).path)
        if path == "/api/v1/status":
            self._json(HTTPStatus.OK, self.application.status(), head_only=head_only)
            return
        if path == "/api/v1/review/audit":
            try:
                audit = self.application.review_audit()
            except (MapStoreError, SessionError, ValueError) as exc:
                self._json(
                    HTTPStatus.CONFLICT,
                    {"error": "review_audit_unavailable", "detail": str(exc)},
                    head_only=head_only,
                )
                return
            self._json(HTTPStatus.OK, audit, head_only=head_only)
            return
        if path == "/api/v1/route/artifact":
            try:
                artifact = self.application.route_artifact()
            except (RouteError, SessionError, ValueError) as exc:
                self._json(
                    HTTPStatus.CONFLICT,
                    {"error": "route_unavailable", "detail": str(exc)},
                    head_only=head_only,
                )
                return
            self._json(HTTPStatus.OK, artifact, head_only=head_only)
            return
        if path == "/healthz":
            self._json(HTTPStatus.OK, {"ok": True}, head_only=head_only)
            return
        diagnostic_prefix = "/api/v1/mapping/diagnostics/"
        if path.startswith(diagnostic_prefix):
            try:
                diagnostic = self.application.mapping_diagnostic(
                    path[len(diagnostic_prefix):]
                )
            except (OSError, ValueError) as exc:
                self._json(
                    HTTPStatus.NOT_FOUND,
                    {"error": "mapping_diagnostic_unavailable", "detail": str(exc)},
                    head_only=head_only,
                )
                return
            self._serve_file(diagnostic, head_only=head_only, immutable=False)
            return
        if self._serve_map(path, head_only=head_only):
            return
        if self._serve_potree_runtime(path, head_only=head_only):
            return
        self._serve_static(path, head_only=head_only)

    def do_POST(self):
        path = urlparse(self.path).path
        if path in INGEST_PATHS and not self._ingest_authorized():
            self._unauthorized_ingest()
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length > 10 * 1024 * 1024:
                raise SessionError("request body exceeds 10 MiB")
            raw = self.rfile.read(length)
            payload = json.loads(raw.decode("utf-8")) if raw else {}
            if not isinstance(payload, dict):
                raise SessionError("request body must be an object")
            response = self.application.mutate(path, payload)
        except KeyError as exc:
            self._json(HTTPStatus.NOT_FOUND, {"error": "not_found", "detail": str(exc)})
            return
        except (
            MapStoreError,
            MountCalibrationCampaignError,
            ReleaseError,
            RouteError,
            SessionError,
            ValueError,
            TypeError,
            json.JSONDecodeError,
        ) as exc:
            self._json(
                HTTPStatus.CONFLICT,
                {
                    "error": "rejected",
                    "detail": str(exc),
                    "operatorMessage": operator_error_message(exc),
                },
            )
            return
        self._json(HTTPStatus.OK, response)

    def _ingest_authorized(self) -> bool:
        expected = self.ingest_token
        if expected is None:
            return True
        authorization = self.headers.get("Authorization", "")
        prefix = "Bearer "
        if not authorization.startswith(prefix):
            return False
        supplied = authorization[len(prefix):]
        return hmac.compare_digest(supplied, expected)

    def _unauthorized_ingest(self) -> None:
        payload = json.dumps(
            {"error": "unauthorized_ingest"},
            ensure_ascii=False,
            sort_keys=True,
        ).encode("utf-8")
        self.send_response(HTTPStatus.UNAUTHORIZED)
        self.send_header("WWW-Authenticate", 'Bearer realm="go2-site-console-ingest"')
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(payload)

    def _serve_map(self, path: str, head_only: bool) -> bool:
        parts = path.split("/")
        if len(parts) < 5 or parts[1:4] != ["api", "v1", "maps"]:
            return False
        version_id = parts[4]
        try:
            if len(parts) == 5:
                self._json(
                    HTTPStatus.OK,
                    self.application.map_manifest(version_id),
                    head_only=head_only,
                )
                return True
            if len(parts) >= 7 and parts[5] == "artifacts":
                artifact_name = parts[6]
                relative_path = "/".join(parts[7:])
                artifact = self.application.map_artifact(
                    version_id,
                    artifact_name,
                    relative_path,
                )
                self._serve_file(
                    artifact,
                    head_only=head_only,
                    immutable=True,
                )
                return True
            raise MapStoreError("unknown map resource")
        except MapStoreError as exc:
            self._json(
                HTTPStatus.NOT_FOUND,
                {"error": "map_unavailable", "detail": str(exc)},
                head_only=head_only,
            )
            return True

    def _serve_static(self, path: str, head_only: bool = False) -> None:
        if self.static_root is None:
            self.send_error(HTTPStatus.NOT_FOUND, "frontend not configured")
            return
        relative = "index.html" if path == "/" else path.lstrip("/")
        candidate = (self.static_root / relative).resolve()
        try:
            candidate.relative_to(self.static_root)
        except ValueError:
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        if not candidate.is_file():
            # SPA routes resolve to index.html, but missing assets remain 404.
            if "." not in Path(relative).name:
                candidate = self.static_root / "index.html"
            if not candidate.is_file():
                self.send_error(HTTPStatus.NOT_FOUND)
                return
        self._serve_file(candidate, head_only=head_only, immutable=False)

    def _serve_potree_runtime(self, path: str, head_only: bool) -> bool:
        prefix = "/vendor/potree/"
        if not path.startswith(prefix):
            return False
        root = self.application.potree_runtime_root
        if root is None:
            self.send_error(HTTPStatus.NOT_FOUND, "Potree runtime not configured")
            return True
        relative = Path(path[len(prefix):])
        if relative.is_absolute() or ".." in relative.parts:
            self.send_error(HTTPStatus.NOT_FOUND)
            return True
        candidate = (root / relative).resolve()
        try:
            candidate.relative_to(root)
        except ValueError:
            self.send_error(HTTPStatus.NOT_FOUND)
            return True
        if candidate.is_symlink() or not candidate.is_file():
            self.send_error(HTTPStatus.NOT_FOUND)
            return True
        self._serve_file(candidate, head_only=head_only, immutable=True)
        return True

    def _serve_file(self, path: Path, *, head_only: bool, immutable: bool) -> None:
        size = path.stat().st_size
        start = 0
        end = size - 1
        status = HTTPStatus.OK
        range_header = self.headers.get("Range")
        if range_header:
            match = re.fullmatch(r"bytes=(\d*)-(\d*)", range_header.strip())
            if match is None or (not match.group(1) and not match.group(2)):
                self._range_not_satisfiable(size)
                return
            if not match.group(1):
                suffix = int(match.group(2))
                if suffix <= 0:
                    self._range_not_satisfiable(size)
                    return
                start = max(0, size - suffix)
            else:
                start = int(match.group(1))
                if match.group(2):
                    end = min(size - 1, int(match.group(2)))
            if start >= size or start > end:
                self._range_not_satisfiable(size)
                return
            status = HTTPStatus.PARTIAL_CONTENT

        length = max(0, end - start + 1)
        content_type = mimetypes.guess_type(str(path))[0] or "application/octet-stream"
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(length))
        self.send_header("Accept-Ranges", "bytes")
        if status == HTTPStatus.PARTIAL_CONTENT:
            self.send_header("Content-Range", "bytes %d-%d/%d" % (start, end, size))
        self.send_header(
            "Cache-Control",
            "public, max-age=31536000, immutable" if immutable else "no-store",
        )
        self.end_headers()
        if head_only or length == 0:
            return
        with path.open("rb") as handle:
            handle.seek(start)
            remaining = length
            while remaining:
                chunk = handle.read(min(1024 * 1024, remaining))
                if not chunk:
                    break
                self.wfile.write(chunk)
                remaining -= len(chunk)

    def _range_not_satisfiable(self, size: int) -> None:
        self.send_response(HTTPStatus.REQUESTED_RANGE_NOT_SATISFIABLE)
        self.send_header("Content-Range", "bytes */%d" % size)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def _json(
        self,
        status: HTTPStatus,
        payload: Dict[str, Any],
        *,
        head_only: bool = False,
    ) -> None:
        data = json.dumps(payload, ensure_ascii=False, sort_keys=True).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if not head_only:
            self.wfile.write(data)

    def log_message(self, format_string, *args):
        print("%s - %s" % (self.address_string(), format_string % args))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--state-path", type=Path)
    parser.add_argument("--static-root", type=Path)
    parser.add_argument("--map-root", type=Path)
    parser.add_argument("--release-root", type=Path)
    parser.add_argument("--mapping-intake-root", type=Path)
    parser.add_argument("--mapping-jobs-root", type=Path)
    parser.add_argument("--capture-root", type=Path)
    parser.add_argument("--mount-calibration-root", type=Path)
    parser.add_argument("--potree-runtime-root", type=Path)
    parser.add_argument(
        "--ingest-token-file",
        type=Path,
        default=(
            Path(os.environ["GO2_SITE_CONSOLE_TOKEN_FILE"])
            if os.environ.get("GO2_SITE_CONSOLE_TOKEN_FILE")
            else None
        ),
    )
    parser.add_argument(
        "--coordinate-contract",
        type=Path,
        default=REPO_ROOT / "src" / "go2_site_ops" / "config" / "coordinate_contract.json",
    )
    parser.add_argument(
        "--sensor-internal-calibration",
        type=Path,
        default=(
            REPO_ROOT
            / "services"
            / "go2_mapping_pipeline"
            / "config"
            / "mid360_internal_calibration.json"
        ),
    )
    parser.add_argument(
        "--mount-calibration",
        type=Path,
        default=(Path(os.environ["GO2_MOUNT_CALIBRATION"]) if os.environ.get("GO2_MOUNT_CALIBRATION") else None),
    )
    parser.add_argument("--robot-id", default=os.environ.get("GO2_ROBOT_ID"))
    parser.add_argument("--sensor-id", default=os.environ.get("GO2_LIDAR_SENSOR_ID"))
    parser.add_argument("--review-version")
    parser.add_argument("--operator")
    parser.add_argument("--demo", action="store_true")
    args = parser.parse_args()

    if not args.demo and args.host in {"", "0.0.0.0", "::"}:
        parser.error("production Site Console must bind one explicit interface address")
    if not args.demo and args.ingest_token_file is None:
        parser.error("--ingest-token-file is required outside demo mode")
    try:
        ingest_token = (
            load_ingest_token(args.ingest_token_file)
            if args.ingest_token_file is not None
            else None
        )
    except ValueError as exc:
        parser.error(str(exc))

    static_root = args.static_root.resolve() if args.static_root else None
    if static_root is not None and not static_root.is_dir():
        parser.error("static root does not exist: %s" % static_root)
    potree_runtime_root = args.potree_runtime_root

    release_calibration_bundle = None
    supplied_calibration_identity = bool(args.robot_id or args.sensor_id)
    if args.mount_calibration is not None:
        if not args.robot_id or not args.sensor_id:
            parser.error("--robot-id and --sensor-id are required with --mount-calibration")
        try:
            release_calibration_bundle = ReleaseCalibrationBundle.load(
                coordinate_contract_path=args.coordinate_contract,
                mount_calibration_path=args.mount_calibration,
                sensor_internal_calibration_path=args.sensor_internal_calibration,
                robot_id=args.robot_id,
                sensor_id=args.sensor_id,
            )
        except ValueError as exc:
            parser.error("release calibration is invalid: %s" % exc)
    elif supplied_calibration_identity and args.mount_calibration_root is None:
        parser.error("--mount-calibration is required with robot/sensor identity")
    if args.mount_calibration_root is not None and (
        not args.robot_id or not args.sensor_id
    ):
        parser.error(
            "--robot-id and --sensor-id are required with --mount-calibration-root"
        )

    try:
        application = SiteConsoleApplication(
            args.state_path,
            demo=args.demo,
            map_root=args.map_root,
            potree_runtime_root=potree_runtime_root,
            release_root=args.release_root,
            mapping_intake_root=args.mapping_intake_root,
            mapping_jobs_root=args.mapping_jobs_root,
            capture_root=args.capture_root,
            release_calibration_bundle=release_calibration_bundle,
            mount_calibration_root=args.mount_calibration_root,
            robot_id=args.robot_id,
            sensor_id=args.sensor_id,
        )
    except ValueError as exc:
        parser.error(str(exc))
    if args.review_version:
        if args.demo:
            parser.error("--review-version cannot be combined with --demo")
        if not args.operator:
            parser.error("--operator is required with --review-version")
        try:
            application.open_review_version(args.review_version, args.operator)
        except (MapStoreError, SessionError) as exc:
            parser.error(str(exc))

    server = ThreadingHTTPServer((args.host, args.port), SiteConsoleHandler)
    server.application = application  # type: ignore[attr-defined]
    server.static_root = static_root  # type: ignore[attr-defined]
    server.ingest_token = ingest_token  # type: ignore[attr-defined]
    print("Go2 Site Console API: http://%s:%d" % (args.host, args.port))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
