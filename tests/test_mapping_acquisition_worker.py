import json
import os
import stat
import sys
import tempfile
import time
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
for dependency_root in (PIPELINE_ROOT, SITE_OPS_ROOT):
    if str(dependency_root) not in sys.path:
        sys.path.insert(0, str(dependency_root))

from go2_mapping_pipeline.acquisition import MappingAcquisitionWorker  # noqa: E402
from go2_mapping_pipeline.core import SensorInternalCalibration  # noqa: E402
from go2_site_ops.calibration import MountCalibration  # noqa: E402
from tests.mount_calibration_fixture import validated_mount_dict  # noqa: E402


def _restore_permissions(root: Path) -> None:
    if not root.exists():
        return
    for path in sorted(root.rglob("*"), key=lambda item: len(item.parts)):
        try:
            if path.is_dir():
                path.chmod(0o755)
            elif path.is_file():
                path.chmod(0o644)
        except OSError:
            pass


class FakeRecorder:
    def __init__(self, *, exits_early: bool = False):
        self.exits_early = exits_early
        self.started = []
        self.stop_calls = 0

    def start(self, command, *, cwd, log_path):
        self.started.append(list(command))
        Path(command[1]).mkdir(parents=True)
        return {
            "pid": 1234,
            "processStartTicks": "5678",
            "command": [str(value) for value in command],
            "logPath": str(log_path),
        }

    def running(self, _record):
        return not self.exits_early and self.stop_calls == 0

    def stop(self, record, *, timeout_s):
        self.stop_calls += 1
        bag = Path(self.started[-1][1])
        bag.mkdir(parents=True, exist_ok=True)
        (bag / "metadata.yaml").write_text(
            """rosbag2_bagfile_information:
  storage_identifier: mcap
  topics_with_message_count:
    - topic_metadata:
        name: /mapping/livox/lidar
        type: sensor_msgs/msg/PointCloud2
      message_count: 20
    - topic_metadata:
        name: /mapping/livox/imu
        type: sensor_msgs/msg/Imu
      message_count: 200
    - topic_metadata:
        name: /mapping/acquisition_pass
        type: std_msgs/msg/String
      message_count: 20
""",
            encoding="utf-8",
        )
        (bag / "capture_0.mcap").write_bytes(b"sealed mapping evidence")
        return 0

    def fetch(self, record, destination):
        return {
            "schema": "go2.capture_transfer_receipt.v1",
            "backend": "test-local",
            "sessionId": Path(destination).name,
            "completedAt": time.time(),
        }


class FakeMappingMode:
    def __init__(self):
        self.enter_calls = 0
        self.exit_calls = 0
        self.exit_failures = 0

    def enter(self):
        self.enter_calls += 1
        now = time.time()
        return {
            "schema": "go2.mapping_source_readiness.v1",
            "topics": {
                "/mapping/livox/lidar": "sensor_msgs/msg/PointCloud2",
                "/mapping/livox/imu": "sensor_msgs/msg/Imu",
                "/mapping/acquisition_pass": "std_msgs/msg/String",
                "/Odometry": "nav_msgs/msg/Odometry",
            },
            "activity": {
                topic: {
                    "sampleCount": 2,
                    "firstObservedAt": now,
                    "lastObservedAt": now,
                }
                for topic in (
                    "/mapping/livox/lidar",
                    "/mapping/livox/imu",
                    "/mapping/acquisition_pass",
                    "/Odometry",
                )
            },
            "semantics": {
                "schema": "go2.mapping_source_semantics.v1",
                "passed": True,
                "lidarFrame": "lidar_link",
                "lidarLayout": "PointXYZRTLT",
                "lidarPointStep": 26,
                "lidarLittleEndian": True,
                "imuFrame": "lidar_imu",
                "odometryFrame": "odom",
                "odometryChildFrame": "base_link",
                "imuAccelerationUnit": "g",
                "imuAccelerationScaleToMps2": 9.80665,
            },
            "readyAt": now,
        }

    def exit(self):
        self.exit_calls += 1
        if self.exit_failures > 0:
            self.exit_failures -= 1
            raise RuntimeError("temporary robot SSH failure")
        return {
            "schema": "go2.mapping_source_exit.v1",
            "exitedAt": time.time(),
        }


class FakePipeline:
    def __init__(self):
        self.prepared = []
        self.ran = []
        self.builds = []
        self.exports = []
        self.stability = []
        self.review_tasks = []
        self.published = []
        self.session_state = "running"
        self.abandoned = []
        self.registered_routes = []

    def prepare_session(self, **values):
        self.prepared.append(values)
        return {"state": "prepared"}

    def run_session(self, session_id):
        self.ran.append(session_id)
        self.session_state = "complete"
        return {"state": "complete", "quality": {"durationS": 18.0}}

    def session_status(self, session_id):
        return {"sessionId": session_id, "state": self.session_state}

    def abandon_interrupted_session(self, session_id, *, reason):
        self.abandoned.append((session_id, reason))
        self.session_state = "interrupted"
        return {"sessionId": session_id, "state": "interrupted"}

    def create_build(self, **values):
        self.builds.append(values)
        return {"state": "dump_selected"}

    def register_reference_route(self, session_id, **values):
        self.registered_routes.append((session_id, values))
        route = Path("/mapping/reference_route.json")
        return {"path": str(route), "sha256": "c" * 64, "waypointCount": 2}

    def produce_review_artifacts(self, build_id):
        self.exports.append(build_id)
        return {
            "state": "review_artifacts_ready",
            "artifacts": {
                "mapCloud": "/mapping/map.ply",
                "potree": "/mapping/potree",
                "siteOverview": "/mapping/overview",
            },
        }

    def build_status(self, build_id):
        return {"buildId": build_id, "state": "exporting"}

    def extract_stability_observations(self, build_id):
        self.stability.append(build_id)
        return {
            "state": "stability_observations_ready",
            "artifacts": {
                "stabilityObservations": "/mapping/stability-observations.json"
            },
            "stabilityObservation": {"sessionIds": ["outbound", "return"]},
        }

    def recover_interrupted_stability_extraction(self, build_id):
        return self.extract_stability_observations(build_id)

    def generate_review_tasks(self, build_id, *, observations_path):
        self.review_tasks.append((build_id, observations_path))
        return {
            "state": "review_tasks_ready",
            "artifacts": {
                "reviewTasks": "/mapping/review/tasks.json",
                "stabilityEvidence": "/mapping/review/stability.json",
            },
            "stability": {"reviewTaskCount": 3},
        }

    def publish_review_version(self, **values):
        self.published.append(values)
        return {
            "purpose": "review",
            "versionId": values["version_id"],
            "manifestHash": "b" * 64,
        }


class MappingAcquisitionWorkerTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.addCleanup(self._cleanup)
        self.state_path = self.root / "site-console" / "session.json"
        self.intake_root = self.root / "intake"
        self.capture_root = self.root / "captures"
        self.recorder_script = self.root / "record.sh"
        self.recorder_script.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
        self.recorder_script.chmod(
            self.recorder_script.stat().st_mode | stat.S_IXUSR
        )
        self.recorder = FakeRecorder()
        self.mapping_mode = FakeMappingMode()
        self.pipeline = FakePipeline()
        self.calibration = SensorInternalCalibration(
            calibration_id="mid360-factory",
            t_lidar_imu_tum=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            source="test fixture",
            validated=True,
        )
        self.mount_calibration = MountCalibration.from_dict(
            validated_mount_dict(
                calibration_id="fixed-test-mount",
                contract_sha256="a" * 64,
                robot_id="go2-test",
                sensor_id="mid360-test",
            ),
            require_validated=True,
        )
        self.worker = MappingAcquisitionWorker(
            state_path=self.state_path,
            intake_root=self.intake_root,
            capture_root=self.capture_root,
            recorder_script=self.recorder_script,
            pipeline=self.pipeline,
            calibration=self.calibration,
            mapping_mode_controller=self.mapping_mode,
            recorder_backend=self.recorder,
            map_store=object(),
            coordinate_contract_hash="a" * 64,
            mount_calibration=self.mount_calibration,
            require_robot_authoritative=False,
            finalize_timeout_s=5.0,
        )

    def _cleanup(self):
        _restore_permissions(self.root)
        self.temporary.cleanup()

    def _write_delivery(
        self, state: str, *, complete: bool = True, field_trace: bool = False
    ) -> None:
        missing = 0 if complete else 2
        payload = {
            "schema": "go2.delivery_session.v1",
            "sessionId": "delivery-001",
            "siteId": "site-a",
            "operator": "operator-a",
            "state": state,
            "startedAt": 100.0,
            "coverage": {
                "target": {"route": [[0.0, 0.0], [10.0, 0.0]]},
                "summary": {
                    "missingCells": missing,
                    "weakCells": 0,
                    "reviewCells": 0,
                },
            },
            "persistence": {
                "schema": "go2.delivery_session_state.v1",
                "coverage": {
                    "schema": "go2.coverage_map_state.v1",
                    "cells": {"0:0": {"passes": 2}},
                },
            },
            "context": {
                "capturePreparation": {
                    "schema": "go2.capture_preparation_request.v1",
                    "requestId": "prepare-001",
                    "requestedAt": 90.0,
                },
                **(
                    {
                    "referenceRouteSource": "field_trace",
                    "routeDiscovery": {
                        "state": "completed",
                        "marginM": 6.0,
                        "samples": [
                            {"timestamp": 100.0, "pose": [0.0, 0.0, 0.0]},
                            {"timestamp": 110.0, "pose": [10.0, 0.0, 0.0]},
                        ],
                    },
                    }
                    if field_trace
                    else {}
                ),
            },
        }
        self.state_path.parent.mkdir(parents=True, exist_ok=True)
        self.state_path.write_text(json.dumps(payload), encoding="utf-8")
        if state != "new":
            preflight_path = self.intake_root / "delivery-001" / "preflight.json"
            preflight_path.parent.mkdir(parents=True, exist_ok=True)
            preflight_path.write_text(
                json.dumps(
                    {
                        "schema": "go2.mapping_capture_preflight.v1",
                        "sessionId": "delivery-001",
                        "requestId": "prepare-001",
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

    def _job(self):
        return json.loads(
            (self.intake_root / "delivery-001" / "job.json").read_text(
                encoding="utf-8"
            )
        )

    def test_pause_keeps_recording_and_ready_state_runs_complete_geometry_chain(self):
        self._write_delivery("capturing")
        self.assertEqual(self.worker.run_once()["action"], "recording_started")

        self._write_delivery("paused")
        self.assertEqual(self.worker.run_once()["action"], "recording_continues")
        self.assertEqual(self.recorder.stop_calls, 0)

        self._write_delivery("capture_review")
        self.assertEqual(self.worker.run_once()["action"], "recording_continues")

        self._write_delivery("ready_to_build")
        stopping = self.worker.run_once()
        self.assertEqual(stopping["action"], "robot_capture_stop_requested")
        self.assertEqual(stopping["job"]["state"], "remote_stop_pending")
        stopped = self.worker.run_once()
        self.assertEqual(stopped["action"], "robot_capture_stopped")
        self.assertEqual(stopped["job"]["state"], "transfer_pending")
        sealed = self.worker.run_once()
        self.assertEqual(sealed["action"], "capture_transferred_and_sealed")
        self.assertEqual(self.recorder.stop_calls, 1)
        self.assertEqual(sealed["job"]["state"], "mapping_mode_exit_pending")
        self.assertTrue(Path(sealed["job"]["captureManifest"]).is_file())
        capture_manifest = json.loads(
            Path(sealed["job"]["captureManifest"]).read_text(encoding="utf-8")
        )
        self.assertEqual(capture_manifest["schema"], "go2.mapping_capture_manifest.v2")
        self.assertEqual(capture_manifest["captureClass"], "production_field_mapping")
        self.assertTrue(capture_manifest["productionMapEligible"])
        self.assertEqual(
            capture_manifest["calibrationBinding"]["mountCalibrationSha256"],
            self.mount_calibration.digest,
        )
        self.assertEqual(
            stat.S_IMODE((self.capture_root / "delivery-001").stat().st_mode),
            0o555,
        )

        expected = [
            ("mapping_mode_exited", "sealed"),
            ("glim_prepared", "glim_prepared"),
            ("glim_completed", "glim_complete"),
            ("review_build_created", "review_build_ready"),
            ("review_artifacts_created", "review_artifacts_ready"),
            ("stability_observations_created", "stability_observations_ready"),
            ("review_tasks_created", "review_tasks_ready"),
            ("review_version_published", "review_version_published"),
        ]
        for action, state in expected:
            result = self.worker.run_once()
            self.assertEqual(result["action"], action)
            self.assertEqual(result["job"]["state"], state)

        self.assertEqual(len(self.pipeline.prepared), 1)
        self.assertEqual(self.pipeline.prepared[0]["compute_profile"], "cpu")
        self.assertEqual(
            self.pipeline.prepared[0]["capture_manifest_sha256"],
            capture_manifest["manifestSha256"],
        )
        self.assertEqual(len(self.pipeline.ran), 1)
        self.assertEqual(len(self.pipeline.builds), 1)
        self.assertEqual(len(self.pipeline.exports), 1)
        self.assertEqual(len(self.pipeline.stability), 1)
        self.assertEqual(len(self.pipeline.review_tasks), 1)
        self.assertEqual(len(self.pipeline.published), 1)
        self.assertEqual(self.mapping_mode.exit_calls, 1)
        diagnostic_archive = (
            self.intake_root
            / "delivery-001"
            / "diagnostic_bundle.tar.gz"
        )
        self.assertTrue(diagnostic_archive.is_file())
        diagnostic_manifest = json.loads(
            (
                self.intake_root
                / "delivery-001"
                / "diagnostic_bundle_manifest.json"
            ).read_text(encoding="utf-8")
        )
        self.assertEqual(diagnostic_manifest["state"], "review_version_published")
        self.assertGreater(len(diagnostic_manifest["files"]), 0)

    def test_new_session_prepares_robot_before_capture_can_start(self):
        self._write_delivery("new")
        prepared = self.worker.run_once()
        self.assertEqual(prepared["action"], "capture_source_ready")
        self.assertEqual(prepared["job"]["state"], "ready")
        self.assertEqual(self.mapping_mode.enter_calls, 1)
        self.assertTrue(
            (self.intake_root / "delivery-001" / "preflight.json").is_file()
        )

    def test_semantically_wrong_live_source_is_rejected_and_daily_mode_restored(self):
        class WrongUnitMappingMode(FakeMappingMode):
            def enter(self):
                receipt = super().enter()
                receipt["semantics"]["imuAccelerationUnit"] = "m/s^2"
                return receipt

        wrong = WrongUnitMappingMode()
        self.worker.mapping_mode = wrong
        self._write_delivery("new")
        result = self.worker.run_once()
        self.assertEqual(result["action"], "capture_preparation_failed")
        self.assertEqual(result["job"]["state"], "failed")
        self.assertIn("semantic proof", result["job"]["failure"]["message"])
        self.assertEqual(wrong.exit_calls, 1)
        self.assertEqual(self.recorder.started, [])

    def test_sealed_bag_is_preserved_while_mapping_mode_exit_retries(self):
        self.mapping_mode.exit_failures = 1
        self._write_delivery("capturing")
        self.worker.run_once()
        self._write_delivery("ready_to_build")
        self.worker.run_once()
        self.worker.run_once()
        sealed = self.worker.run_once()
        self.assertEqual(sealed["job"]["state"], "mapping_mode_exit_pending")
        retrying = self.worker.run_once()
        self.assertEqual(retrying["action"], "mapping_mode_exit_retrying")
        self.assertEqual(retrying["job"]["state"], "mapping_mode_exit_pending")
        self.assertTrue(Path(retrying["job"]["captureManifest"]).is_file())
        retrying["job"]["mappingModeExit"]["nextAttemptAt"] = 0.0
        job_path = self.intake_root / "delivery-001" / "job.json"
        job_path.write_text(json.dumps(retrying["job"]), encoding="utf-8")
        restored = self.worker.run_once()
        self.assertEqual(restored["action"], "mapping_mode_exited")
        self.assertEqual(restored["job"]["state"], "sealed")

    def test_incomplete_coverage_fails_closed_before_glim(self):
        self._write_delivery("capturing", complete=False)
        self.worker.run_once()
        self._write_delivery("ready_to_build", complete=False)
        self.worker.run_once()
        self.worker.run_once()
        result = self.worker.run_once()
        self.assertEqual(result["action"], "failed")
        self.assertEqual(result["job"]["failure"]["stage"], "transfer_pending")
        self.assertIn("incomplete coverage", result["job"]["failure"]["message"])
        self.assertEqual(self.pipeline.prepared, [])

    def test_field_walk_is_sealed_then_registered_before_review_build(self):
        self._write_delivery("capturing", field_trace=True)
        self.worker.run_once()
        self._write_delivery("ready_to_build", field_trace=True)
        self.worker.run_once()
        self.worker.run_once()
        sealed = self.worker.run_once()
        manifest = json.loads(
            Path(sealed["job"]["captureManifest"]).read_text(encoding="utf-8")
        )
        trace = manifest["sessionEvidence"]["referenceRoute"]
        self.assertEqual(trace["frame"], "odom")
        self.assertEqual(len(trace["samples"]), 2)

        self.assertEqual(self.worker.run_once()["action"], "mapping_mode_exited")
        self.assertEqual(self.worker.run_once()["action"], "glim_prepared")
        self.assertEqual(self.worker.run_once()["action"], "glim_completed")
        registered = self.worker.run_once()
        self.assertEqual(registered["action"], "reference_route_registered")
        self.assertEqual(registered["job"]["state"], "reference_route_ready")
        self.assertEqual(len(self.pipeline.registered_routes), 1)
        built = self.worker.run_once()
        self.assertEqual(built["action"], "review_build_created")
        self.assertEqual(
            str(self.pipeline.builds[-1]["reference_route_path"]),
            "/mapping/reference_route.json",
        )

    def test_early_recorder_exit_is_reported_instead_of_inventing_progress(self):
        self.recorder.exits_early = True
        self._write_delivery("capturing")
        self.worker.run_once()
        result = self.worker.run_once()
        self.assertEqual(result["job"]["state"], "failed")
        self.assertIn("exited before", result["job"]["failure"]["message"])
        self.assertEqual(self.pipeline.prepared, [])

    def test_recording_failure_keeps_retrying_safe_daily_mode_restore(self):
        self.recorder.exits_early = True
        self.mapping_mode.exit_failures = 1
        self._write_delivery("capturing")
        self.worker.run_once()
        failed = self.worker.run_once()
        self.assertEqual(failed["job"]["state"], "failed")
        self.assertEqual(
            failed["job"]["mappingModeRecovery"]["state"], "pending"
        )
        failed["job"]["mappingModeRecovery"]["nextAttemptAt"] = 0.0
        job_path = self.intake_root / "delivery-001" / "job.json"
        job_path.write_text(json.dumps(failed["job"]), encoding="utf-8")
        restored = self.worker.run_once()
        self.assertEqual(restored["action"], "failed_mapping_mode_restored")
        self.assertEqual(
            restored["job"]["mappingModeRecovery"]["state"], "completed"
        )

    def test_restart_during_glim_marks_old_attempt_interrupted_then_retries(self):
        self._write_delivery("capturing")
        self.worker.run_once()
        self._write_delivery("ready_to_build")
        self.worker.run_once()
        self.worker.run_once()
        self.worker.run_once()
        self.worker.run_once()
        self.worker.run_once()

        job_path = self.intake_root / "delivery-001" / "job.json"
        job = self._job()
        job["state"] = "glim_running"
        job_path.write_text(json.dumps(job), encoding="utf-8")
        self.pipeline.session_state = "running"

        recovered = self.worker.run_once()
        self.assertEqual(recovered["job"]["state"], "sealed")
        self.assertEqual(len(self.pipeline.abandoned), 1)
        retried = self.worker.run_once()
        self.assertEqual(retried["job"]["mappingAttempt"], 2)
        self.assertEqual(retried["job"]["state"], "glim_prepared")

    def test_unknown_glim_compute_profile_is_rejected_before_capture(self):
        with self.assertRaisesRegex(ValueError, "compute profile"):
            MappingAcquisitionWorker(
                state_path=self.state_path,
                intake_root=self.intake_root,
                capture_root=self.capture_root,
                recorder_script=self.recorder_script,
                pipeline=self.pipeline,
                calibration=self.calibration,
                mapping_mode_controller=self.mapping_mode,
                glim_compute_profile="cuda-maybe",
            )

    def test_formal_worker_cannot_start_without_fixed_mount_calibration(self):
        with self.assertRaisesRegex(ValueError, "requires a validated mount"):
            MappingAcquisitionWorker(
                state_path=self.state_path,
                intake_root=self.intake_root,
                capture_root=self.capture_root,
                recorder_script=self.recorder_script,
                pipeline=self.pipeline,
                calibration=self.calibration,
                mapping_mode_controller=self.mapping_mode,
                map_store=object(),
                coordinate_contract_hash="a" * 64,
                require_robot_authoritative=False,
            )


if __name__ == "__main__":
    unittest.main()
