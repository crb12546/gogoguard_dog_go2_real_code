import json
import sys
import tempfile
import time
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
CONSOLE_ROOT = ROOT / "apps" / "go2_site_console"
for path in (SITE_OPS_ROOT, CONSOLE_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from backend.server import SiteConsoleApplication, operator_error_message  # noqa: E402
from go2_site_ops.delivery_session import DeliverySession  # noqa: E402


class SiteConsoleApplicationTest(unittest.TestCase):
    @staticmethod
    def _prepare_ready(application, intake_root: Path, target_mode: str) -> None:
        prepared = application.mutate(
            "/api/v1/session/prepare",
            {
                "targetMode": target_mode,
                "siteId": "测试现场",
                "operator": "测试员",
            },
        )
        request = prepared["context"]["capturePreparation"]
        directory = intake_root / prepared["sessionId"]
        directory.mkdir(parents=True, exist_ok=True)
        (directory / "preflight.json").write_text(
            json.dumps(
                {
                    "schema": "go2.mapping_capture_preflight.v1",
                    "sessionId": prepared["sessionId"],
                    "requestId": request["requestId"],
                    "state": "ready",
                    "createdAt": time.time(),
                    "updatedAt": time.time(),
                    "readyAt": time.time(),
                    "source": {},
                    "failure": None,
                }
            ),
            encoding="utf-8",
        )

    @staticmethod
    def _write_recording_job(application, intake_root: Path) -> None:
        snapshot = application.status()
        directory = intake_root / snapshot["sessionId"]
        directory.mkdir(parents=True, exist_ok=True)
        (directory / "job.json").write_text(
            json.dumps(
                {
                    "schema": "go2.mapping_intake_job.v1",
                    "sessionId": snapshot["sessionId"],
                    "siteId": snapshot["siteId"],
                    "operator": snapshot["operator"],
                    "state": "recording",
                }
            ),
            encoding="utf-8",
        )

    def test_operator_errors_do_not_require_reading_engineering_terms(self):
        self.assertEqual(
            operator_error_message(ValueError("route crosses forbidden region task-123")),
            "路线进入了现场确认的禁入区；请调整红色冲突路段后再保存",
        )
        self.assertNotIn(
            "internal mapper invariant",
            operator_error_message(ValueError("internal mapper invariant failed")),
        )

    def test_mount_calibration_is_a_durable_gated_console_workflow(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "mount-calibration"
            application = SiteConsoleApplication(
                mount_calibration_root=root,
                robot_id="go2-001",
                sensor_id="mid360-001",
            )
            initial = application.status()["console"]["mountCalibration"]
            self.assertTrue(initial["available"])
            self.assertEqual(initial["state"], "ready_to_start")
            self.assertTrue(initial["canStart"])
            self.assertEqual(initial["acceptedCaptureCount"], 0)

            requested = application.mutate(
                "/api/v1/calibration/start",
                {"operator": "现场交付员"},
            )["console"]["mountCalibration"]
            self.assertEqual(requested["state"], "preflight_requested")
            self.assertFalse(requested["canStart"])

            store = application.mount_calibration_store
            request = store._pending_requests()[0]
            campaign = store._campaign()
            campaign.update(
                {
                    "state": "awaiting_safety_confirmation",
                    "activeRun": {
                        "runId": "mount-run-001",
                        "state": "awaiting_safety_confirmation",
                    },
                }
            )
            store.write_campaign(campaign)
            store.mark_handled(request)
            ready = application.status()["console"]["mountCalibration"]
            self.assertTrue(ready["canArm"])

            with self.assertRaisesRegex(ValueError, "站稳"):
                application.mutate(
                    "/api/v1/calibration/arm",
                    {
                        "operator": "现场交付员",
                        "dogStandingConfirmed": False,
                        "siteSafeConfirmed": True,
                    },
                )
            armed = application.mutate(
                "/api/v1/calibration/arm",
                {
                    "operator": "现场交付员",
                    "dogStandingConfirmed": True,
                    "siteSafeConfirmed": True,
                },
            )["console"]["mountCalibration"]
            self.assertEqual(armed["state"], "arm_requested")
            sealed_request = store._pending_requests()[0]
            self.assertEqual(sealed_request["action"], "arm")
            self.assertNotIn("cmd_vel", json.dumps(sealed_request))
            self.assertNotIn("motionCommand", sealed_request)

            campaign = store._campaign()
            campaign.update(
                {
                    "state": "countdown",
                    "activeRun": {
                        "runId": "mount-run-001",
                        "state": "countdown",
                        "progress": {"countdownRemainingS": 4.0},
                    },
                }
            )
            store.write_campaign(campaign)
            countdown = application.status()["console"]["mountCalibration"]
            self.assertEqual(countdown["state"], "countdown")
            self.assertEqual(
                countdown["activeRun"]["progress"]["countdownRemainingS"],
                4.0,
            )

    def test_live_cloud_preview_preserves_height_without_persisting_map_evidence(self):
        application = SiteConsoleApplication(demo=True)
        timestamp = time.time()
        application.mutate(
            "/api/v1/scan",
            {
                "sensorX": 35.0,
                "sensorY": 7.0,
                "headingRad": 0.0,
                "observedPoints": [[36.0, 7.0], [36.0, 8.0]],
                "previewPoints": [[36.0, 7.0, -0.1], [36.0, 8.0, 1.8]],
                "previewFrame": "odom",
                "sourcePointCount": 48000,
                "passId": "preview-test",
                "timestamp": timestamp,
                "overlap": 0.8,
                "information": 0.8,
                "speedMps": 0.2,
            },
        )
        cloud = application.status()["console"]["liveCloud"]
        self.assertEqual(cloud["state"], "demo")
        self.assertEqual(cloud["frame"], "odom")
        self.assertEqual(cloud["points"], [[36.0, 7.0, -0.1], [36.0, 8.0, 1.8]])
        self.assertEqual(cloud["sourcePointCount"], 48000)
        self.assertEqual(cloud["bounds"]["min"][2], -0.1)
        self.assertEqual(cloud["bounds"]["max"][2], 1.8)
        self.assertNotIn("liveCloud", application.session.snapshot())

        invalid = dict(
            sensorX=35.0,
            sensorY=7.0,
            headingRad=0.0,
            observedPoints=[[36.0, 7.0]],
            previewPoints=[[36.0, 7.0, float("nan")]],
            previewFrame="odom",
            passId="invalid-preview",
        )
        with self.assertRaisesRegex(ValueError, "finite"):
            application.mutate("/api/v1/scan", invalid)

    def test_new_capture_requires_live_device_and_a_prepared_target(self):
        with tempfile.TemporaryDirectory() as directory:
            intake_root = Path(directory) / "intake"
            application = SiteConsoleApplication(mapping_intake_root=intake_root)
            snapshot = application.status()
            self.assertEqual(snapshot["console"]["device"]["state"], "waiting")
            self.assertFalse(snapshot["console"]["captureSetup"]["canStart"])
            with self.assertRaisesRegex(ValueError, "范围"):
                application.mutate(
                    "/api/v1/session/start",
                    {"siteId": "园区-A", "operator": "交付员"},
                )

            application.mutate(
                "/api/v1/target/route",
                {"route": [[0.0, 0.0], [10.0, 0.0]], "marginM": 4.0},
            )
            application.mutate(
                "/api/v1/health",
                {
                    "health": {
                        "lidar": "ready",
                        "imu": "ready",
                        "timeSync": "ready",
                        "storage": "ready",
                        "network": "ready",
                    }
                }
            )
            waiting = application.status()
            self.assertTrue(waiting["console"]["captureSetup"]["canPrepare"])
            self.assertFalse(waiting["console"]["captureSetup"]["canStart"])
            self._prepare_ready(application, intake_root, "prepared_route")
            ready = application.status()
            self.assertEqual(ready["console"]["device"]["state"], "ready")
            self.assertTrue(ready["console"]["captureSetup"]["canStart"])
            started = application.mutate(
                "/api/v1/session/start",
                {"siteId": "园区-A", "operator": "交付员"},
            )
            self.assertEqual(started["state"], "capturing")
            with self.assertRaisesRegex(ValueError, "原始数据正在保存"):
                application.mutate(
                    "/api/v1/scan",
                    {
                        "sensorX": 0.0,
                        "sensorY": 0.0,
                        "headingRad": 0.0,
                        "observedPoints": [[1.0, 0.0]],
                        "passId": "too-early",
                    },
                )

    def test_new_site_can_walk_a_reference_route_before_coverage_guidance(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        intake_root = Path(temporary.name) / "intake"
        application = SiteConsoleApplication(mapping_intake_root=intake_root)
        application.mutate(
            "/api/v1/health",
            {
                "health": {
                    "lidar": "ready",
                    "imu": "ready",
                    "timeSync": "ready",
                    "storage": "ready",
                    "network": "ready",
                }
            },
        )
        self._prepare_ready(application, intake_root, "discover_route")
        started = application.mutate(
            "/api/v1/session/start",
            {
                "siteId": "新园区",
                "operator": "交付员",
                "targetMode": "discover_route",
            },
        )
        self.assertEqual(started["coverage"]["target"]["type"], "route_discovery")
        self.assertEqual(started["coverage"]["guidance"]["stage"], "trace")
        self._write_recording_job(application, intake_root)

        def scan(x):
            application.mutate(
                "/api/v1/scan",
                {
                    "sensorX": x,
                    "sensorY": 0.0,
                    "headingRad": 0.0,
                    "observedPoints": [[x + 1.0, -1.0], [x + 1.0, 1.0]],
                    "passId": "first-pass",
                    "timestamp": 100.0 + x,
                    "overlap": 0.8,
                    "information": 0.8,
                    "speedMps": 0.3,
                },
            )
            return application.status()

        scan(0.0)
        short = scan(2.0)
        self.assertFalse(short["coverage"]["guidance"]["canFinish"])
        with self.assertRaisesRegex(ValueError, "5 米"):
            application.mutate("/api/v1/target/discovery/finish", {})

        long_enough = scan(6.0)
        self.assertTrue(long_enough["coverage"]["guidance"]["canFinish"])
        self.assertEqual(long_enough["coverage"]["guidance"]["tracedLengthM"], 6.0)

        finished = application.mutate("/api/v1/target/discovery/finish", {})
        self.assertEqual(finished["coverage"]["target"]["type"], "route_corridor")
        self.assertNotEqual(finished["coverage"]["guidance"]["stage"], "trace")
        self.assertEqual(finished["context"]["referenceRouteSource"], "field_trace")

    def test_console_never_claims_glim_is_running_without_a_mapping_job(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        intake_root = Path(temporary.name) / "intake"
        application = SiteConsoleApplication(mapping_intake_root=intake_root)
        application.session.coverage.set_route_target(
            [(0.0, 0.0), (10.0, 0.0)], margin_m=4.0
        )
        application.session.update_health(
            {
                "lidar": "ready",
                "imu": "ready",
                "timeSync": "ready",
                "storage": "ready",
                "network": "ready",
            }
        )
        self._prepare_ready(application, intake_root, "prepared_route")
        application.mutate(
            "/api/v1/session/start",
            {"siteId": "园区-A", "operator": "交付员"},
        )
        application.session.coverage.cells.clear()
        application.session.transition("capture_review")
        sealed = application.mutate("/api/v1/session/ready-to-build", {})
        self.assertEqual(sealed["console"]["mapping"]["state"], "awaiting_service")
        self.assertNotIn("GLIM", sealed["console"]["mapping"]["message"])

    def test_console_reports_durable_mapping_worker_state(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            state_path = root / "site-console" / "session.json"
            intake_root = root / "mapping-intake"
            application = SiteConsoleApplication(
                state_path=state_path,
                mapping_intake_root=intake_root,
            )
            application.session.coverage.set_route_target(
                [(0.0, 0.0), (10.0, 0.0)], margin_m=4.0
            )
            application.session.update_health(
                {
                    "lidar": "ready",
                    "imu": "ready",
                    "timeSync": "ready",
                    "storage": "ready",
                    "network": "ready",
                }
            )
            self._prepare_ready(application, intake_root, "prepared_route")
            application.mutate(
                "/api/v1/session/start",
                {"siteId": "site-a", "operator": "operator-a"},
            )
            snapshot = application.status()
            job_directory = intake_root / snapshot["sessionId"]
            job_directory.mkdir(parents=True, exist_ok=True)
            job = {
                "schema": "go2.mapping_intake_job.v1",
                "sessionId": snapshot["sessionId"],
                "siteId": "site-a",
                "operator": "operator-a",
                "state": "glim_running",
            }
            (job_directory / "job.json").write_text(
                json.dumps(job), encoding="utf-8"
            )

            mapping = application.status()["console"]["mapping"]
            self.assertEqual(mapping["state"], "glim_running")
            self.assertIn("GLIM", mapping["message"])
            self.assertEqual(mapping["supportId"], snapshot["sessionId"])

            job["state"] = "review_version_published"
            job["reviewVersionId"] = "review-ready-001"
            (job_directory / "job.json").write_text(
                json.dumps(job), encoding="utf-8"
            )
            available = application.status()["console"]["mapping"]
            self.assertEqual(available["state"], "review_available")
            self.assertEqual(available["reviewVersionId"], "review-ready-001")

    def test_console_exposes_sanitized_map_quality_dashboard(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            intake_root = root / "mapping-intake"
            jobs_root = root / "mapping-jobs"
            application = SiteConsoleApplication(
                mapping_intake_root=intake_root,
                mapping_jobs_root=jobs_root,
            )
            application.session.site_id = "site-a"
            application.session.operator = "operator-a"
            job_directory = intake_root / application.session.session_id
            job_directory.mkdir(parents=True)
            build_id = "review-build-001"
            (job_directory / "job.json").write_text(
                json.dumps(
                    {
                        "schema": "go2.mapping_intake_job.v1",
                        "sessionId": application.session.session_id,
                        "siteId": "site-a",
                        "operator": "operator-a",
                        "state": "failed",
                        "reviewBuildId": build_id,
                        "failure": {
                            "stage": "building_review_artifacts",
                            "message": "private /opt/path --token secret",
                        },
                    }
                ),
                encoding="utf-8",
            )
            build_root = jobs_root / "builds" / build_id
            quality_root = build_root / "artifacts" / "quality"
            images_root = quality_root / "images"
            images_root.mkdir(parents=True)
            (quality_root / "result.json").write_text(
                json.dumps(
                    {
                        "schema": "go2.map_geometry_quality.v1",
                        "state": "failed",
                        "geometryEligible": False,
                        "failureCodes": ["MAP_VERTEX_COUNT_TOO_LOW"],
                        "warningCodes": [],
                        "policy": {"minimum_vertex_count": 10000},
                    }
                ),
                encoding="utf-8",
            )
            (quality_root / "metrics.json").write_text(
                json.dumps(
                    {
                        "schema": "go2.map_geometry_metrics.v1",
                        "declaredVertexCount": 573,
                        "finiteFraction": 1.0,
                        "spanM": [6.7, 8.6, 3.9],
                        "horizontalSpanM": 8.6,
                        "density": {
                            "occupiedCellCount": 186,
                            "pointsPerOccupiedCellP50": 2.0,
                        },
                        "groundPlaneEstimate": {"tiltDeg": 4.1},
                        "trajectory": {"distanceM": 12.3, "poseCount": 50},
                        "diagnosticImages": {
                            "topDensity": {"path": "top_density.png"}
                        },
                    }
                ),
                encoding="utf-8",
            )
            (quality_root / "report.html").write_text("<h1>quality</h1>")
            (images_root / "top_density.png").write_bytes(b"\x89PNG\r\n\x1a\n")
            log_root = build_root / "logs"
            log_root.mkdir()
            (log_root / "events.jsonl").write_text(
                json.dumps(
                    {
                        "occurredAt": 10.0,
                        "stage": "map_geometry_quality",
                        "state": "failed",
                        "details": {
                            "failureCodes": ["MAP_VERTEX_COUNT_TOO_LOW"],
                            "message": "private /opt/path --token secret",
                        },
                    }
                )
                + "\n",
                encoding="utf-8",
            )

            mapping = application.status()["console"]["mapping"]
            quality = mapping["quality"]
            self.assertEqual(quality["state"], "failed")
            self.assertEqual(quality["metrics"]["declaredVertexCount"], 573)
            self.assertIn("topDensity", quality["images"])
            self.assertNotIn("secret", json.dumps(quality, ensure_ascii=False))
            self.assertEqual(
                application.mapping_diagnostic("quality/report.html").name,
                "report.html",
            )
            with self.assertRaisesRegex(ValueError, "not allowed"):
                application.mapping_diagnostic("../job.json")

    def test_console_exposes_safe_failure_without_leaking_worker_diagnostics(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            intake_root = root / "mapping-intake"
            application = SiteConsoleApplication(mapping_intake_root=intake_root)
            application.session.site_id = "site-a"
            application.session.operator = "operator-a"
            job_directory = intake_root / application.session.session_id
            job_directory.mkdir(parents=True)
            secret_diagnostic = "/opt/private/bin crashed with --token secret"
            (job_directory / "job.json").write_text(
                json.dumps(
                    {
                        "schema": "go2.mapping_intake_job.v1",
                        "sessionId": application.session.session_id,
                        "siteId": "site-a",
                        "operator": "operator-a",
                        "state": "failed",
                        "failure": {
                            "stage": "glim_running",
                            "message": secret_diagnostic,
                        },
                    }
                ),
                encoding="utf-8",
            )

            mapping = application.status()["console"]["mapping"]
            self.assertEqual(mapping["state"], "mapping_failed")
            self.assertEqual(mapping["failureStage"], "glim_running")
            self.assertNotIn(secret_diagnostic, json.dumps(mapping, ensure_ascii=False))

    def test_demo_has_one_plain_language_action_and_continuous_path(self):
        application = SiteConsoleApplication(demo=True)
        snapshot = application.status()
        guidance = snapshot["coverage"]["guidance"]
        self.assertIn(
            guidance["code"],
            {"COVERAGE_APPROACH_ENTRY", "COVERAGE_ACTION_REQUIRED"},
        )
        self.assertGreaterEqual(len(guidance["highlightPath"]), 2)
        self.assertNotIn("重叠率", guidance["message"])
        self.assertNotIn("Hessian", guidance["message"])
        self.assertTrue(snapshot["healthReady"])

    def test_review_decision_accepts_uncertainty_without_deletion(self):
        application = SiteConsoleApplication(demo=True)
        task = application.status()["review"]["current"]
        snapshot = application.mutate(
            "/api/v1/review/decision",
            {
                "taskId": task["taskId"],
                "decision": "defer",
                "note": "现场看不清",
            },
        )
        decided = next(
            item for item in snapshot["review"]["tasks"]
            if item["taskId"] == task["taskId"]
        )
        self.assertEqual(decided["state"], "deferred")
        self.assertEqual(decided["decision"], "defer")
        while snapshot["review"]["current"] is not None:
            current = snapshot["review"]["current"]
            fallback = "allow" if current["kind"] == "traversability" else "keep_fixed"
            snapshot = application.mutate(
                "/api/v1/review/decision",
                {"taskId": current["taskId"], "decision": fallback},
            )
        self.assertEqual(snapshot["console"]["release"]["state"], "needs_more_evidence")
        self.assertFalse(snapshot["console"]["release"]["ready"])

    def test_review_decision_can_be_reopened_through_api(self):
        application = SiteConsoleApplication(demo=True)
        task = application.status()["review"]["current"]
        application.mutate(
            "/api/v1/review/decision",
            {"taskId": task["taskId"], "decision": "remove_temporary"},
        )
        snapshot = application.mutate(
            "/api/v1/review/reopen",
            {"taskId": task["taskId"], "reason": "点错了"},
        )
        reopened = next(
            item for item in snapshot["review"]["tasks"]
            if item["taskId"] == task["taskId"]
        )
        self.assertEqual(reopened["state"], "pending")
        self.assertIsNone(reopened["decision"])
        self.assertEqual(reopened["decisionHistory"][-1]["action"], "reopen")

    def test_capture_review_returns_to_collection_until_coverage_is_complete(self):
        application = SiteConsoleApplication(demo=True)
        snapshot = application.mutate("/api/v1/session/capture-review", {})
        self.assertEqual(snapshot["state"], "capture_review")
        with self.assertRaisesRegex(ValueError, "coverage is not ready"):
            application.mutate("/api/v1/session/ready-to-build", {})

        resumed = application.mutate("/api/v1/session/resume", {})
        self.assertEqual(resumed["state"], "capturing")

    def test_unknown_algorithm_decision_is_rejected(self):
        application = SiteConsoleApplication(demo=True)
        task = application.status()["review"]["current"]
        with self.assertRaisesRegex(ValueError, "unsupported decision"):
            application.mutate(
                "/api/v1/review/decision",
                {
                    "taskId": task["taskId"],
                    "decision": "accept_loop_closure",
                },
            )

    def test_route_editor_unlocks_only_after_review_and_rechecks_no_go_area(self):
        application = SiteConsoleApplication(demo=True)
        with self.assertRaisesRegex(ValueError, "finish the guided"):
            application.mutate(
                "/api/v1/route/draft",
                {
                    "reviewVersionId": "demo-review-v1",
                    "routeId": "main-route",
                    "points": [[0.0, 0.0], [10.0, 0.0]],
                },
            )

        while application.status()["review"]["current"] is not None:
            task = application.status()["review"]["current"]
            decision = "forbid" if task["kind"] == "traversability" else "keep_fixed"
            application.mutate(
                "/api/v1/review/decision",
                {"taskId": task["taskId"], "decision": decision},
            )

        with self.assertRaisesRegex(ValueError, "forbidden region"):
            application.mutate(
                "/api/v1/route/draft",
                {
                    "reviewVersionId": "demo-review-v1",
                    "routeId": "main-route",
                    "points": [[0.0, 0.0], [53.0, 3.0], [78.0, -1.0]],
                },
            )

        snapshot = application.mutate(
            "/api/v1/route/draft",
            {
                "reviewVersionId": "demo-review-v1",
                "routeId": "main-route",
                "points": [[0.0, 0.0], [48.0, 8.0], [58.0, 8.0], [78.0, -1.0]],
            },
        )
        self.assertTrue(snapshot["console"]["routeDraft"]["ready"])

    def test_persisted_demo_snapshot_is_written(self):
        with tempfile.TemporaryDirectory() as directory:
            state_path = Path(directory) / "session.json"
            SiteConsoleApplication(state_path=state_path, demo=True)
            self.assertTrue(state_path.is_file())
            self.assertIn("园区-A-巡检走廊", state_path.read_text())

    def test_persisted_demo_can_be_reset_to_a_fresh_seed(self):
        with tempfile.TemporaryDirectory() as directory:
            state_path = Path(directory) / "session.json"
            application = SiteConsoleApplication(state_path=state_path, demo=True)
            original = application.status()
            current = original["review"]["current"]
            application.mutate(
                "/api/v1/review/decision",
                {"taskId": current["taskId"], "decision": "remove_temporary"},
            )

            reset = application.mutate("/api/v1/demo/reset", {})

            self.assertNotEqual(reset["sessionId"], original["sessionId"])
            self.assertEqual(reset["state"], "capturing")
            self.assertEqual(reset["review"]["summary"]["pending"], 2)
            restored = DeliverySession(state_path=state_path)
            self.assertEqual(restored.session_id, reset["sessionId"])
            self.assertEqual(restored.review.summary()["pending"], 2)

    def test_demo_completion_uses_real_coverage_rules_before_sealing(self):
        application = SiteConsoleApplication(demo=True)
        application.mutate("/api/v1/session/capture-review", {})

        completed = application.mutate("/api/v1/demo/complete-capture", {})

        self.assertEqual(completed["state"], "capture_review")
        self.assertEqual(completed["coverage"]["summary"]["missingCells"], 0)
        self.assertEqual(completed["coverage"]["summary"]["weakCells"], 0)
        self.assertEqual(completed["coverage"]["summary"]["reviewCells"], 0)
        sealed = application.mutate("/api/v1/session/ready-to-build", {})
        self.assertEqual(sealed["state"], "ready_to_build")

    def test_failed_engineering_validation_is_not_reported_as_still_running(self):
        application = SiteConsoleApplication(demo=True)
        application.session.update_context({"releaseJobId": "release-failed"})

        class FailedPipeline:
            @staticmethod
            def status(_job_id):
                return {
                    "jobId": "release-failed",
                    "reviewVersionId": application.review_version_id,
                    "reviewManifestHash": application.review_manifest_hash,
                    "state": "localization_map_ready",
                    "lastValidationRun": {
                        "runId": "run-001",
                        "completedAt": 1.0,
                        "passed": False,
                        "datasetHash": None,
                        "failures": {
                            "localizationValidated": ["startup yaw error exceeded policy"],
                            "validationInfrastructure": ["reference trace is incomplete"],
                        },
                    },
                }

        application.release_pipeline = FailedPipeline()
        release = application.status()["console"]["release"]

        self.assertEqual(release["state"], "job_validation_failed")
        self.assertFalse(release["ready"])
        self.assertIn("定位", release["reason"])
        self.assertIn("工程检查", release["reason"])
        self.assertNotIn("等待自动回放验证", release["reason"])


if __name__ == "__main__":
    unittest.main()
