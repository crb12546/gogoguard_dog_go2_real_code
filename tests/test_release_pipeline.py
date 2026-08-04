import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
VALIDATION_RUNTIME_ROOT = ROOT / "src" / "go2_validation_runtime"
for path in (SITE_OPS_ROOT, PIPELINE_ROOT, VALIDATION_RUNTIME_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from go2_mapping_pipeline.release import (  # noqa: E402
    LocalizationSelection,
    ReleaseError,
    ReleasePipeline,
    replay_dataset_identity,
)
from go2_mapping_pipeline.validation import write_validation_bundle  # noqa: E402
from go2_site_ops.map_store import ACTIVATION_GATES, MapVersionStore  # noqa: E402
from go2_site_ops.static_runtime_core import evaluate_static_runtime  # noqa: E402
from tests.site_overview_fixture import write_site_overview  # noqa: E402
from tests.release_calibration_fixture import (  # noqa: E402
    write_release_calibration_bundle,
)
from tests.validation_suite_fixture import write_passing_validation_suite  # noqa: E402
from tests.static_runtime_fixture import valid_static_evidence  # noqa: E402


def canonical(value):
    return json.dumps(
        value,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")


def file_hash(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def dufomap_contract():
    contract = {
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
        "parameters": {"mapResolutionM": 0.1},
        "runtime": {"pythonPackage": "dufomap==1.1.1"},
    }
    contract["contractSha256"] = hashlib.sha256(canonical(contract)).hexdigest()
    return contract


def static_commissioning_receipt(
    *, site_id, version_id, manifest_hash, runtime_instance_id, observed_at
):
    evidence = valid_static_evidence(
        version_id=version_id,
        manifest_hash=manifest_hash,
        runtime_instance_id=runtime_instance_id,
        runtime_state="READY",
    )
    receipt = {
        "schema": "go2.static_runtime_commissioning.v1",
        "receiptId": "static-runtime-" + "c" * 32,
        "operator": "engineer-a",
        "startedAt": observed_at + 1.0,
        "completedAt": observed_at + 2.0,
        "siteId": site_id,
        "expectedMapVersion": version_id,
        "expectedManifestHash": manifest_hash,
        "readOnlyObservation": True,
        "serviceCallsIssued": False,
        "messagesPublished": False,
        "evidence": evidence,
        "evaluation": evaluate_static_runtime(
            evidence,
            expected_map_version=version_id,
            expected_manifest_hash=manifest_hash,
        ),
        "outcome": "passed",
    }
    payload = (
        json.dumps(
            receipt,
            ensure_ascii=False,
            sort_keys=True,
            indent=2,
            allow_nan=False,
        )
        + "\n"
    ).encode("utf-8")
    return {
        "required": True,
        "passed": True,
        "receiptId": receipt["receiptId"],
        "receiptSha256": hashlib.sha256(payload).hexdigest(),
        "receiptPath": "/data/go2/acceptance/%s.json" % receipt["receiptId"],
        "sha256Path": "/data/go2/acceptance/%s.json.sha256"
        % receipt["receiptId"],
        "runtimeInstanceId": runtime_instance_id,
        "runtimeState": "READY",
        "localizationTracking": False,
        "localizationAccuracyVerified": False,
        "motionCommandsAllowed": False,
        "receipt": receipt,
    }


class FakeMapBuilder:
    def build(self, *, output_pcd, audit, **_kwargs):
        output_pcd.write_text(
            "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\n"
            "SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nHEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS 1\nDATA ascii\n0 0 0\n"
        )
        return {
            "schema": "go2.localization_map_build.v1",
            "toolVersion": "fake-open3d-v1",
            "reviewAuditHash": audit["auditHash"],
            "outputMapHash": file_hash(output_pcd),
            "outputPointCount": 1,
        }


class ReleasePipelineTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.inputs = self.root / "inputs"
        self.inputs.mkdir()
        self.glim = self.inputs / "glim"
        self.glim.mkdir()
        (self.glim / "traj_imu.txt").write_text("1 0 0 0 0 0 0 1\n")
        (self.glim / "traj_lidar.txt").write_text("1 0 0 0 0 0 0 1\n")
        self.cloud = self.inputs / "map.ply"
        self.cloud.write_text("ply\nformat ascii 1.0\nend_header\n")
        self.potree = self.inputs / "potree"
        self.potree.mkdir()
        (self.potree / "metadata.json").write_text(
            json.dumps({"version": "2.0", "boundingBox": {"min": [0, 0, 0], "max": [2, 2, 2]}})
        )
        (self.potree / "hierarchy.bin").write_bytes(b"h")
        (self.potree / "octree.bin").write_bytes(b"o")
        self.site_overview = write_site_overview(
            self.inputs / "site-overview", self.cloud
        )
        self.stability = self.inputs / "stability.json"
        self.dynamic_map_analysis = self.inputs / "dynamic-map-analysis"
        self.dynamic_map_analysis.mkdir()
        (self.dynamic_map_analysis / "clean_map.pcd").write_bytes(b"clean")
        (self.dynamic_map_analysis / "dynamic_map.pcd").write_bytes(b"dynamic")
        self.stability.write_text(
            json.dumps(
                {
                    "schema": "go2.dynamic_map_evidence.v2",
                    "algorithmContract": dufomap_contract(),
                    "algorithmArtifacts": {
                        "cleanMap": {
                            "path": "clean_map.pcd",
                            "frame": "map",
                            "pointCount": 1,
                            "sha256": file_hash(self.dynamic_map_analysis / "clean_map.pcd"),
                        },
                        "dynamicMap": {
                            "path": "dynamic_map.pcd",
                            "frame": "map",
                            "pointCount": 0,
                            "sha256": file_hash(self.dynamic_map_analysis / "dynamic_map.pcd"),
                        },
                    },
                    "productionDecisionBasis": "approved_dynamic_map_engine",
                    "resolutionM": 0.25,
                    "sessionIds": ["pass-a", "pass-b"],
                    "summary": {"stable": 1, "transient_candidate": 0, "uncertain": 0, "unobserved": 0},
                    "voxels": [
                        {
                            "key": [0, 0, 0],
                            "classification": "stable",
                            "hitSessions": ["pass-a", "pass-b"],
                            "observableSessions": ["pass-a", "pass-b"],
                            "persistence": 1.0,
                        }
                    ],
                }
            )
        )
        self.tasks = self.inputs / "tasks.json"
        self.tasks.write_text(
            json.dumps(
                {
                    "schema": "go2.review_queue.v1",
                    "summary": {
                        "total": 0,
                        "pending": 0,
                        "decided": 0,
                        "deferred": 0,
                        "currentTaskId": None,
                        "lastDecidedTaskId": None,
                    },
                    "current": None,
                    "tasks": [],
                }
            )
        )
        self.store = MapVersionStore(self.root / "maps")
        self.release_calibration, _ = write_release_calibration_bundle(self.inputs)
        self.reference_route = self.inputs / "reference_route.json"
        reference_payload = {
            "schema": "go2.map_reference_route.v1",
            "frame": "map",
            "source": "field_trace",
            "corridorMarginM": 6.0,
            "waypoints": [
                {"x": 0.0, "y": 0.0, "yaw": 0.0, "sourceTimestamp": 1.0},
                {"x": 10.0, "y": 0.0, "yaw": 0.0, "sourceTimestamp": 2.0},
            ],
            "registration": {
                "method": "timestamped_glim_lidar_pose_plus_validated_T_base_lidar",
                "maximumNearestPoseDeltaS": 0.01,
                "meanNearestPoseDeltaS": 0.01,
                "maximumAllowedDeltaS": 0.5,
            },
            "provenance": {
                "referenceTraceSha256": "1" * 64,
                "captureManifestSha256": "2" * 64,
                "glimTrajectorySha256": "3" * 64,
                "mountCalibrationSha256": self.release_calibration.mount_calibration.digest,
            },
        }
        reference_payload["artifactSha256"] = hashlib.sha256(
            canonical(reference_payload)
        ).hexdigest()
        self.reference_route.write_text(json.dumps(reference_payload))
        self.review = self.store.create_version(
            site_id="park-a",
            created_by="operator-a",
            source_session_ids=["pass-a", "pass-b"],
            artifacts={
                "glim_dump": self.glim,
                "map_cloud": self.cloud,
                "potree": self.potree,
                "site_overview": self.site_overview,
                "stability_evidence": self.stability,
                "dynamic_map_analysis": self.dynamic_map_analysis,
                "review_tasks": self.tasks,
                "reference_route": self.reference_route,
            },
            coordinate_contract_hash=(
                self.release_calibration.coordinate_contract.digest
            ),
            calibration_hash=(
                self.release_calibration.sensor_internal_calibration.digest
            ),
            purpose="review",
            version_id="review-001",
        )
        self.audit = {
            "schema": "go2.review_audit.v1",
            "siteId": "park-a",
            "sourceReviewVersionId": self.review["versionId"],
            "sourceReviewManifestHash": self.review["manifestHash"],
            "operator": "operator-a",
            "exportedAt": 1785600000.0,
            "summary": {
                "total": 0,
                "pending": 0,
                "decided": 0,
                "deferred": 0,
                "currentTaskId": None,
                "lastDecidedTaskId": None,
            },
            "decisions": [],
        }
        self.audit["auditHash"] = hashlib.sha256(canonical(self.audit)).hexdigest()
        self.route = {
            "schema": "go2.route.v1",
            "routeId": "main-route",
            "frame": "map",
            "waypoints": [
                {"x": 0.0, "y": 0.0, "yaw": 0.0},
                {"x": 10.0, "y": 0.0, "yaw": 0.0},
            ],
        }
        self.pipeline = ReleasePipeline(
            self.root / "jobs",
            self.store,
            map_builder=FakeMapBuilder(),
        )

    def tearDown(self):
        for path in sorted(self.root.rglob("*"), reverse=True):
            try:
                path.chmod(0o755 if path.is_dir() else 0o644)
            except FileNotFoundError:
                pass
        self.temporary.cleanup()

    def prepare_and_build(self):
        self.pipeline.prepare(
            job_id="release-job-001",
            review_version_id="review-001",
            review_audit=self.audit,
            route=self.route,
            calibration_bundle=self.release_calibration.to_dict(),
            created_by="engineer-a",
        )
        return self.pipeline.build_localization_map("release-job-001")

    def passing_suite(self):
        job_root = self.pipeline.jobs_root / "release-job-001"
        dataset = self.root / "sealed-validation-suite"
        traces = write_passing_validation_suite(
            dataset,
            localization_map=job_root / "localization_map.pcd",
            route=job_root / "route.json",
            runtime_profile=job_root / "runtime_profile.json",
        )
        return dataset, traces

    def test_run_validation_requires_plan_bag_and_trace_content_to_stay_sealed(self):
        self.prepare_and_build()
        dataset, traces = self.passing_suite()
        (dataset / "safety-clear_path" / "bag_0.db3").write_bytes(b"replaced")

        with self.assertRaisesRegex(ReleaseError, "unsealed validation replay"):
            self.pipeline.run_validation(
                "release-job-001",
                run_id="tampered-suite",
                replay_dataset=dataset,
                localization_trace=traces["localization"],
                route_trace=traces["route"],
                safety_trace=traces["safety"],
            )

    def test_run_validation_records_portable_plan_and_input_seals(self):
        self.prepare_and_build()
        dataset, traces = self.passing_suite()

        result = self.pipeline.run_validation(
            "release-job-001",
            run_id="sealed-suite",
            replay_dataset=dataset,
            localization_trace=traces["localization"],
            route_trace=traces["route"],
            safety_trace=traces["safety"],
        )

        self.assertTrue(result["passed"])
        self.assertEqual(result["planHash"], traces["plan"]["planHash"])
        self.assertEqual(result["sealedInputHash"], traces["plan"]["sealedInputHash"])
        self.assertRegex(result["traceManifestHash"], r"^[0-9a-f]{64}$")

    def test_release_seals_a_broad_but_bounded_physical_start_zone(self):
        self.pipeline.prepare(
            job_id="release-job-001",
            review_version_id="review-001",
            review_audit=self.audit,
            route=self.route,
            calibration_bundle=self.release_calibration.to_dict(),
            created_by="engineer-a",
        )
        profile = json.loads(
            (
                self.pipeline.jobs_root
                / "release-job-001"
                / "runtime_profile.json"
            ).read_text(encoding="utf-8")
        )
        zone = profile["localization"]["initializationZone"]
        self.assertEqual(zone["center"], {"x": 0.0, "y": 0.0, "z": 0.0})
        self.assertEqual(zone["radiusM"], 2.0)
        self.assertEqual(zone["expectedYawRad"], 0.0)
        self.assertEqual(zone["yawToleranceDeg"], 60.0)
        self.assertEqual(profile["patrol"]["startMaxYawDeg"], 60.0)

    def evidence_bundle(self, job):
        dataset, traces = self.passing_suite()
        dataset_hash = replay_dataset_identity(dataset)["datasetHash"]
        evidence_root = self.root / "validation-output"
        result = write_validation_bundle(
            output_root=evidence_root,
            audit=self.audit,
            route_payload=self.route,
            route_hash=job["routeHash"],
            runtime_profile_hash=job["runtimeProfileHash"],
            localization_map_hash=job["localizationMapBuild"]["outputMapHash"],
            replay_dataset_hash=dataset_hash,
            localization_trace=json.loads(traces["localization"].read_text()),
            route_trace=json.loads(traces["route"].read_text()),
            safety_trace=json.loads(traces["safety"].read_text()),
        )
        return dataset, result

    def test_validated_candidate_is_sealed_then_explicitly_activated(self):
        job = self.prepare_and_build()
        dataset, evidence = self.evidence_bundle(job)
        validated = self.pipeline.accept_validation_bundle(
            "release-job-001",
            replay_dataset=dataset,
            gate_evidence=evidence,
        )
        self.assertEqual(validated["state"], "validated")
        release = self.pipeline.publish("release-job-001", version_id="release-001")
        self.assertEqual(release["purpose"], "release")
        self.assertNotIn("potree", release["artifacts"])
        self.assertNotIn("glim_dump", release["artifacts"])
        self.assertEqual(
            release["calibrationHash"],
            self.release_calibration.digest,
        )
        sealed_calibration = json.loads(
            self.store.artifact_path(
                "release-001", "calibration_bundle"
            ).read_text(encoding="utf-8")
        )
        self.assertEqual(
            sealed_calibration["bundleSha256"],
            self.release_calibration.digest,
        )
        self.assertEqual(
            self.pipeline.publish("release-job-001", version_id="release-001")["manifestHash"],
            release["manifestHash"],
        )
        sealed = self.store.artifact_path("release-001", "validation_evidence")
        self.assertTrue((sealed / "localizationValidated.json").is_file())
        robot_receipt = {
            "schema": "go2.robot_release_install.v1",
            "siteId": "park-a",
            "versionId": "release-001",
            "manifestHash": release["manifestHash"],
            "robotId": self.release_calibration.robot_id,
            "sensorId": self.release_calibration.sensor_id,
            "approvedBy": "engineer-a",
            "activatedAt": 1785601234.0,
            "activePointerUpdated": True,
            "runtimeReady": True,
            "runtimeState": "READY",
            "runtimeReason": "OK",
            "runtimeObservedAt": 1785601240.0,
            "motionAuthorized": False,
            "runtimeInstanceId": "1" * 32,
            "runtimeStatusSequence": 3,
        }
        robot_receipt["staticCommissioning"] = static_commissioning_receipt(
            site_id="park-a",
            version_id="release-001",
            manifest_hash=release["manifestHash"],
            runtime_instance_id=robot_receipt["runtimeInstanceId"],
            observed_at=robot_receipt["runtimeObservedAt"],
        )
        activation = self.pipeline.activate(
            "release-job-001",
            approved_by="engineer-a",
            robot_receipt=robot_receipt,
        )
        self.assertEqual(activation["versionId"], "release-001")
        self.assertEqual(self.store.active("park-a")["manifestHash"], release["manifestHash"])
        self.assertEqual(
            json.loads(
                (self.pipeline.jobs_root / "release-job-001" / "robot_activation.json").read_text()
            ),
            robot_receipt,
        )
        self.assertEqual(
            self.pipeline.status("release-job-001")["staticCommissioningReceiptHash"],
            robot_receipt["staticCommissioning"]["receiptSha256"],
        )

    def test_release_rejects_tampered_static_commissioning_receipt(self):
        job = self.prepare_and_build()
        dataset, evidence = self.evidence_bundle(job)
        self.pipeline.accept_validation_bundle(
            "release-job-001", replay_dataset=dataset, gate_evidence=evidence
        )
        release = self.pipeline.publish("release-job-001", version_id="release-001")
        robot_receipt = {
            "schema": "go2.robot_release_install.v1",
            "siteId": "park-a",
            "versionId": "release-001",
            "manifestHash": release["manifestHash"],
            "robotId": self.release_calibration.robot_id,
            "sensorId": self.release_calibration.sensor_id,
            "approvedBy": "engineer-a",
            "activatedAt": 1785601234.0,
            "activePointerUpdated": True,
            "runtimeReady": True,
            "runtimeState": "READY",
            "runtimeReason": "OK",
            "runtimeObservedAt": 1785601240.0,
            "motionAuthorized": False,
            "runtimeInstanceId": "1" * 32,
            "runtimeStatusSequence": 3,
        }
        robot_receipt["staticCommissioning"] = static_commissioning_receipt(
            site_id="park-a",
            version_id="release-001",
            manifest_hash=release["manifestHash"],
            runtime_instance_id=robot_receipt["runtimeInstanceId"],
            observed_at=robot_receipt["runtimeObservedAt"],
        )
        static = robot_receipt["staticCommissioning"]
        static["receipt"]["evidence"]["samples"]["/cmd_vel"][1]["values"][0] = 0.2
        static_payload = (
            json.dumps(
                static["receipt"],
                ensure_ascii=False,
                sort_keys=True,
                indent=2,
                allow_nan=False,
            )
            + "\n"
        ).encode("utf-8")
        static["receiptSha256"] = hashlib.sha256(static_payload).hexdigest()
        with self.assertRaisesRegex(ReleaseError, "differs from its raw evidence"):
            self.pipeline.activate(
                "release-job-001",
                approved_by="engineer-a",
                robot_receipt=robot_receipt,
            )
        self.assertEqual(
            self.pipeline.status("release-job-001")["state"], "published"
        )

    def test_release_cannot_claim_active_without_exact_robot_receipt(self):
        job = self.prepare_and_build()
        dataset, evidence = self.evidence_bundle(job)
        self.pipeline.accept_validation_bundle(
            "release-job-001", replay_dataset=dataset, gate_evidence=evidence
        )
        release = self.pipeline.publish("release-job-001", version_id="release-001")
        with self.assertRaisesRegex(ReleaseError, "receipt"):
            self.pipeline.activate(
                "release-job-001",
                approved_by="engineer-a",
                robot_receipt={
                    "schema": "go2.robot_release_install.v1",
                    "siteId": "park-a",
                    "versionId": "release-001",
                    "manifestHash": "f" * 64,
                    "robotId": self.release_calibration.robot_id,
                    "sensorId": self.release_calibration.sensor_id,
                    "approvedBy": "engineer-a",
                    "activatedAt": 1785601234.0,
                    "activePointerUpdated": True,
                    "runtimeReady": True,
                    "runtimeState": "READY",
                    "runtimeReason": "OK",
                    "runtimeObservedAt": 1785601240.0,
                    "motionAuthorized": False,
                    "runtimeInstanceId": "1" * 32,
                    "runtimeStatusSequence": 3,
                },
            )
        self.assertEqual(release["versionId"], "release-001")
        self.assertEqual(self.pipeline.status("release-job-001")["state"], "published")

    def test_robot_rollout_requires_stationary_confirmation_and_is_durable(self):
        job = self.prepare_and_build()
        dataset, evidence = self.evidence_bundle(job)
        self.pipeline.accept_validation_bundle(
            "release-job-001", replay_dataset=dataset, gate_evidence=evidence
        )
        release = self.pipeline.publish("release-job-001", version_id="release-001")
        with self.assertRaisesRegex(ReleaseError, "stationary"):
            self.pipeline.request_robot_rollout(
                "release-job-001",
                requested_by="operator-a",
                stationary_confirmed=False,
            )
        request = self.pipeline.request_robot_rollout(
            "release-job-001",
            requested_by="operator-a",
            stationary_confirmed=True,
        )
        self.assertEqual(request["state"], "queued")
        self.assertEqual(request["manifestHash"], release["manifestHash"])
        self.assertEqual(
            self.pipeline.request_robot_rollout(
                "release-job-001",
                requested_by="operator-a",
                stationary_confirmed=True,
            )["requestId"],
            request["requestId"],
        )
        self.assertEqual(
            self.pipeline.robot_rollout_status("release-job-001")["robotId"],
            self.release_calibration.robot_id,
        )

    def test_publish_recovers_if_immutable_version_was_created_before_job_state_update(self):
        job = self.prepare_and_build()
        dataset, evidence = self.evidence_bundle(job)
        self.pipeline.accept_validation_bundle(
            "release-job-001",
            replay_dataset=dataset,
            gate_evidence=evidence,
        )
        release = self.pipeline.publish("release-job-001")
        job_path = self.pipeline.jobs_root / "release-job-001" / "job.json"
        interrupted = json.loads(job_path.read_text())
        interrupted["state"] = "validated"
        interrupted["releaseVersionId"] = None
        interrupted.pop("releaseManifestHash", None)
        job_path.write_text(json.dumps(interrupted))

        recovered = self.pipeline.publish("release-job-001")

        self.assertEqual(recovered["manifestHash"], release["manifestHash"])
        self.assertEqual(self.pipeline.status("release-job-001")["state"], "published")

    def test_validation_infrastructure_failure_is_visible_without_advancing_gate(self):
        self.prepare_and_build()

        failed = self.pipeline.record_validation_failure(
            "release-job-001",
            run_id="run-broken-recorder",
            message="reference trace is incomplete",
        )

        self.assertEqual(failed["state"], "localization_map_ready")
        self.assertFalse(failed["lastValidationRun"]["passed"])
        self.assertIsNone(failed["lastValidationRun"]["datasetHash"])
        self.assertEqual(
            failed["lastValidationRun"]["failures"]["validationInfrastructure"],
            ["reference trace is incomplete"],
        )

    def test_validation_evidence_must_pin_exact_localization_candidate(self):
        job = self.prepare_and_build()
        dataset, evidence = self.evidence_bundle(job)
        payload = json.loads(evidence["localizationValidated"].read_text())
        payload["localizationMapHash"] = "f" * 64
        evidence["localizationValidated"].write_text(json.dumps(payload))
        with self.assertRaisesRegex(ReleaseError, "not independently reproduced"):
            self.pipeline.accept_validation_bundle(
                "release-job-001",
                replay_dataset=dataset,
                gate_evidence=evidence,
            )

    def test_deferred_fact_is_recorded_but_cannot_prepare_release(self):
        audit = dict(self.audit)
        audit["summary"] = dict(audit["summary"], total=1, deferred=1)
        audit["decisions"] = [
            {
                "taskId": "unknown-1",
                "kind": "object_persistence",
                "state": "deferred",
                "decision": "defer",
                "decidedBy": "operator-a",
            }
        ]
        audit.pop("auditHash")
        audit["auditHash"] = hashlib.sha256(canonical(audit)).hexdigest()
        with self.assertRaisesRegex(ReleaseError, "more evidence"):
            self.pipeline.prepare(
                job_id="release-deferred",
                review_version_id="review-001",
                review_audit=audit,
                route=self.route,
                calibration_bundle=self.release_calibration.to_dict(),
                created_by="engineer-a",
            )

    def test_release_rejects_mount_different_from_registered_field_route(self):
        bundle = self.release_calibration.to_dict()
        bundle["mountCalibration"] = dict(bundle["mountCalibration"])
        bundle["mountCalibration"]["transform"] = dict(
            bundle["mountCalibration"]["transform"]
        )
        bundle["mountCalibration"]["transform"]["translation_xyz_m"] = [
            0.25,
            0.0,
            0.32,
        ]
        bundle.pop("bundleSha256", None)
        with self.assertRaisesRegex(ReleaseError, "registered field route"):
            self.pipeline.prepare(
                job_id="release-wrong-route-mount",
                review_version_id="review-001",
                review_audit=self.audit,
                route=self.route,
                calibration_bundle=bundle,
                created_by="engineer-a",
            )

    def test_selection_keeps_stable_voxels_and_operator_confirmed_fixed_object(self):
        stability = {
            "schema": "go2.dynamic_map_evidence.v2",
            "algorithmContract": dufomap_contract(),
            "productionDecisionBasis": "approved_dynamic_map_engine",
            "resolutionM": 0.25,
            "voxels": [
                {"key": [0, 0, 0], "classification": "stable"},
                {"key": [4, 4, 0], "classification": "transient_candidate"},
            ],
        }
        tasks = {
            "schema": "go2.review_queue.v1",
            "tasks": [
                {
                    "taskId": "object-1",
                    "kind": "object_persistence",
                    "bounds": {"min": [1.0, 1.0, 0.0], "max": [1.5, 1.5, 1.0]},
                    "evidence": {
                        "algorithmContract": dufomap_contract(),
                        "decisionBasis": "dufomap_static_dynamic_plus_observable_absence",
                    },
                }
            ],
        }
        audit = {
            "schema": "go2.review_audit.v1",
            "decisions": [
                {
                    "taskId": "object-1",
                    "kind": "object_persistence",
                    "state": "decided",
                    "decision": "keep_fixed",
                }
            ],
        }
        selection = LocalizationSelection.from_evidence(stability, tasks, audit)
        self.assertTrue(selection.keeps(0.1, 0.1, 0.1))
        self.assertTrue(selection.keeps(1.25, 1.25, 0.5))
        self.assertFalse(selection.keeps(2.0, 2.0, 0.5))


if __name__ == "__main__":
    unittest.main()
