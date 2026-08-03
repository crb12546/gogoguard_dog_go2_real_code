import hashlib
import json
import os
import shutil
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
if str(SITE_OPS_ROOT) not in sys.path:
    sys.path.insert(0, str(SITE_OPS_ROOT))

from go2_site_ops.map_store import (  # noqa: E402
    PURPOSE_REQUIREMENTS,
    MapStoreError,
    MapVersionStore,
)
from tests.release_calibration_fixture import (  # noqa: E402
    write_release_calibration_bundle,
)
from tests.site_overview_fixture import write_site_overview  # noqa: E402


class MapVersionStoreTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.inputs = self.root / "inputs"
        self.inputs.mkdir()
        self.release_calibration, self.calibration_bundle = (
            write_release_calibration_bundle(self.inputs)
        )
        self.glim = self.inputs / "glim"
        self.glim.mkdir()
        (self.glim / "traj_imu.txt").write_text("1 0 0 0 0 0 0 1\n")
        (self.glim / "traj_lidar.txt").write_text("1 0 0 0 0 0 0 1\n")
        (self.glim / "graph.bin").write_bytes(b"factor-graph")
        self.cloud = self.inputs / "map.ply"
        self.cloud.write_text("ply\nformat ascii 1.0\nend_header\n")
        self.potree = self.inputs / "potree"
        self.potree.mkdir()
        (self.potree / "metadata.json").write_text(
            json.dumps(
                {
                    "version": "2.0",
                    "boundingBox": {
                        "min": [0, 0, 0],
                        "max": [10, 10, 2],
                    },
                }
            )
        )
        (self.potree / "hierarchy.bin").write_bytes(b"hierarchy")
        (self.potree / "octree.bin").write_bytes(b"0123456789")
        self.site_overview = write_site_overview(
            self.inputs / "site-overview", self.cloud
        )
        self.stability_evidence = self.inputs / "stability_evidence.json"
        self.stability_evidence.write_text(
            json.dumps(
                {
                    "schema": "go2.stability_evidence.v1",
                    "resolutionM": 0.25,
                    "sessionIds": ["pass-out", "pass-back"],
                    "summary": {
                        "stable": 1,
                        "transient_candidate": 0,
                        "uncertain": 0,
                        "unobserved": 0,
                    },
                    "voxels": [],
                }
            )
        )
        self.review_tasks = self.inputs / "review_tasks.json"
        self.review_tasks.write_text(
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
        self.reference_route = self.inputs / "reference_route.json"
        reference_payload = {
            "schema": "go2.map_reference_route.v1",
            "frame": "map",
            "source": "field_trace",
            "corridorMarginM": 6.0,
            "waypoints": [
                {
                    "x": 0.0,
                    "y": 0.0,
                    "yaw": 0.0,
                    "sourceTimestamp": 100.0,
                    "sourceOdomPose": [4.0, 2.0, 0.0],
                },
                {
                    "x": 10.0,
                    "y": 0.0,
                    "yaw": 0.0,
                    "sourceTimestamp": 110.0,
                    "sourceOdomPose": [14.0, 2.0, 0.0],
                },
            ],
            "registration": {
                "method": "timestamped_glim_lidar_pose_plus_validated_T_base_lidar",
                "maximumNearestPoseDeltaS": 0.05,
                "meanNearestPoseDeltaS": 0.03,
                "maximumAllowedDeltaS": 0.5,
            },
            "provenance": {
                "referenceTraceSha256": "1" * 64,
                "captureManifestSha256": "2" * 64,
                "glimTrajectorySha256": "3" * 64,
                "mountCalibrationSha256": "4" * 64,
            },
        }
        reference_payload["artifactSha256"] = hashlib.sha256(
            json.dumps(
                reference_payload,
                ensure_ascii=False,
                sort_keys=True,
                separators=(",", ":"),
            ).encode("utf-8")
        ).hexdigest()
        self.reference_route.write_text(json.dumps(reference_payload))
        self.review_audit = self.inputs / "review_audit.json"
        self.localization = self.inputs / "map.pcd"
        self.localization.write_text(
            "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\n"
            "SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nHEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS 1\nDATA ascii\n0 0 0\n"
        )
        self.route = self.inputs / "route.json"
        self.route.write_text(
            json.dumps(
                {
                    "schema": "go2.route.v1",
                    "routeId": "main-route",
                    "frame": "map",
                    "waypoints": [
                        {"x": 0.0, "y": 0.0, "yaw": 0.0},
                        {"x": 10.0, "y": 0.0, "yaw": 0.0},
                    ],
                }
            )
        )
        self.runtime_profile = self.inputs / "runtime_profile.json"
        self.runtime_profile.write_text(
            json.dumps(
                {
                    "schema": "go2.runtime_profile.v1",
                    "frames": {"map": "map", "odom": "odom", "base": "base_link"},
                    "localization": {
                        "mapArtifact": "localization_map",
                        "qualityProfileId": "go2-vgicp-orin-v1",
                        "initializationZone": {
                            "kind": "circle",
                            "center": {"x": 0.0, "y": 0.0, "z": 0.0},
                            "radiusM": 5.0,
                            "expectedYawRad": 0.0,
                            "yawToleranceDeg": 60.0,
                        },
                    },
                    "routeArtifact": "route",
                    "navigation": {
                        "controllerProfileId": "go2-nav2-mppi-omni-v1",
                        "collisionProfileId": "go2-mid360-collision-v1",
                    },
                    "patrol": {
                        "loopMode": "once",
                        "speedLimitMps": 0.45,
                        "startMaxDistanceM": 2.0,
                        "startMaxYawDeg": 60.0,
                        "pathSampleSpacingM": 0.20,
                    },
                }
            )
        )
        self.validation_report = self.inputs / "validation_report.json"
        self.validation_evidence = self.inputs / "validation_evidence"
        self.validation_evidence.mkdir()
        self.validation_report.write_text(
            json.dumps(
                {
                    "schema": "go2.map_validation.v1",
                    "completedAt": 1785600000.0,
                    "replayDatasetHash": "c" * 64,
                    "validationSuite": {
                        "planHash": "a" * 64,
                        "sealedInputHash": "b" * 64,
                        "traceManifestHash": "e" * 64,
                    },
                    "checks": {
                        name: {
                            "passed": True,
                            "evidenceHash": character * 64,
                            "toolVersion": "go2-validation-v1",
                        }
                        for name, character in zip(
                            (
                                "reviewComplete",
                                "localizationValidated",
                                "routeValidated",
                                "safetyGatePassed",
                            ),
                            "def0",
                        )
                    },
                }
            )
        )
        self.write_validation_evidence("d" * 64)
        self.store = MapVersionStore(self.root / "map-store")

    def tearDown(self):
        # Sealed versions are intentionally read-only. Restore permissions so
        # TemporaryDirectory can clean up on every supported platform.
        for path in sorted(self.root.rglob("*"), reverse=True):
            try:
                path.chmod(0o755 if path.is_dir() else 0o644)
            except FileNotFoundError:
                pass
        self.temporary.cleanup()

    def review_artifacts(self):
        return {
            "glim_dump": self.glim,
            "map_cloud": self.cloud,
            "potree": self.potree,
            "site_overview": self.site_overview,
            "stability_evidence": self.stability_evidence,
            "review_tasks": self.review_tasks,
        }

    def write_capture_manifests(self, *, mount_hash=None):
        capture_root = self.inputs / "capture-manifests"
        capture_root.mkdir(exist_ok=True)
        evidence = {
            "sessionId": "session-a",
            "siteId": "park-a",
            "operator": "operator-a",
            "coverageSummary": {
                "missingCells": 0,
                "weakCells": 0,
                "reviewCells": 0,
            },
        }
        payload = {
            "schema": "go2.mapping_capture_manifest.v2",
            "captureClass": "production_field_mapping",
            "productionMapEligible": True,
            "captureAuthority": {
                "kind": "robot_local_persistent",
                "productionEligible": True,
                "robotSealSha256": "7" * 64,
                "robotDeclaredSealSha256": "8" * 64,
                "robotFileSetHash": "9" * 64,
                "diagnosticsSha256": "a" * 64,
            },
            "sessionEvidence": evidence,
            "sessionEvidenceSha256": hashlib.sha256(
                json.dumps(
                    evidence,
                    ensure_ascii=False,
                    sort_keys=True,
                    separators=(",", ":"),
                ).encode("utf-8")
            ).hexdigest(),
            "bag": {
                "schema": "go2.rosbag_identity.v1",
                "messageCounts": {"/mapping/acquisition_pass": 2},
            },
            "referenceRoute": {"required": False, "present": False},
            "calibrationBinding": {
                "robotId": self.release_calibration.robot_id,
                "sensorId": self.release_calibration.sensor_id,
                "coordinateContractSha256": (
                    self.release_calibration.coordinate_contract.digest
                ),
                "mountCalibrationSha256": (
                    mount_hash or self.release_calibration.mount_calibration.digest
                ),
                "sensorInternalCalibrationSha256": (
                    self.release_calibration.sensor_internal_calibration.digest
                ),
            },
        }
        payload["manifestSha256"] = hashlib.sha256(
            json.dumps(
                payload,
                ensure_ascii=False,
                sort_keys=True,
                separators=(",", ":"),
            ).encode("utf-8")
        ).hexdigest()
        (capture_root / "session-a.json").write_text(json.dumps(payload))
        return capture_root

    def release_artifacts(self, parent):
        audit = {
            "schema": "go2.review_audit.v1",
            "siteId": "park-a",
            "sourceReviewVersionId": parent["versionId"],
            "sourceReviewManifestHash": parent["manifestHash"],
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
        audit["auditHash"] = hashlib.sha256(
            json.dumps(
                audit,
                ensure_ascii=False,
                sort_keys=True,
                separators=(",", ":"),
            ).encode("utf-8")
        ).hexdigest()
        self.review_audit.write_text(json.dumps(audit))
        self.write_validation_evidence(audit["auditHash"])
        return {
            "review_audit": self.review_audit,
            "localization_map": self.localization,
            "route": self.route,
            "runtime_profile": self.runtime_profile,
            "calibration_bundle": self.calibration_bundle,
            "validation_evidence": self.validation_evidence,
            "validation_report": self.validation_report,
        }

    def write_validation_evidence(self, review_audit_hash):
        dataset_files = [
            {"path": "fixture.mcap", "size": 7, "sha256": "c" * 64},
            {"path": "trace_manifest.json", "size": 11, "sha256": "e" * 64},
            {"path": "validation_plan.json", "size": 13, "sha256": "f" * 64},
        ]
        dataset_hash = hashlib.sha256(
            json.dumps(
                {"files": dataset_files},
                ensure_ascii=False,
                sort_keys=True,
                separators=(",", ":"),
            ).encode("utf-8")
        ).hexdigest()
        (self.validation_evidence / "replay_dataset.json").write_text(
            json.dumps(
                {
                    "schema": "go2.replay_dataset_identity.v1",
                    "datasetHash": dataset_hash,
                    "files": dataset_files,
                }
            )
        )
        report = json.loads(self.validation_report.read_text())
        report["replayDatasetHash"] = dataset_hash
        for gate_name in (
            "reviewComplete",
            "localizationValidated",
            "routeValidated",
            "safetyGatePassed",
        ):
            payload = {
                "schema": "go2.validation_evidence.v1",
                "gate": gate_name,
                "passed": True,
                "toolVersion": "go2-validation-v1",
                "replayDatasetHash": dataset_hash,
            }
            if gate_name == "reviewComplete":
                payload["reviewAuditHash"] = review_audit_hash
            elif gate_name == "localizationValidated":
                payload["localizationMapHash"] = hashlib.sha256(
                    self.localization.read_bytes()
                ).hexdigest()
            elif gate_name == "routeValidated":
                payload["routeHash"] = hashlib.sha256(
                    json.dumps(
                        json.loads(self.route.read_text()),
                        ensure_ascii=False,
                        sort_keys=True,
                        separators=(",", ":"),
                    ).encode("utf-8")
                ).hexdigest()
            elif gate_name == "safetyGatePassed":
                payload["runtimeProfileHash"] = hashlib.sha256(
                    self.runtime_profile.read_bytes()
                ).hexdigest()
            evidence_path = self.validation_evidence / (gate_name + ".json")
            evidence_path.write_text(json.dumps(payload))
            report["checks"][gate_name] = {
                "passed": True,
                "evidenceHash": hashlib.sha256(evidence_path.read_bytes()).hexdigest(),
                "toolVersion": "go2-validation-v1",
            }
        self.validation_report.write_text(json.dumps(report))

    def create_review(self, version_id="review-001"):
        return self.store.create_version(
            site_id="park-a",
            created_by="operator-a",
            source_session_ids=["session-a", "session-b"],
            artifacts=self.review_artifacts(),
            coordinate_contract_hash=(
                self.release_calibration.coordinate_contract.digest
            ),
            calibration_hash=(
                self.release_calibration.sensor_internal_calibration.digest
            ),
            purpose="review",
            version_id=version_id,
        )

    def configure_single_review_task(self):
        comparison_sources = {}
        for acquisition_id, digit in (("pass-a", "1"), ("pass-b", "2")):
            comparison_root = self.potree / "comparisons" / acquisition_id
            comparison_root.mkdir(parents=True)
            metadata = comparison_root / "metadata.json"
            metadata.write_text(
                json.dumps(
                    {
                        "version": "2.0",
                        "boundingBox": {"min": [0, 0, 0], "max": [2, 2, 2]},
                    }
                )
            )
            (comparison_root / "hierarchy.bin").write_bytes(b"hierarchy")
            (comparison_root / "octree.bin").write_bytes(b"octree")
            source_hash = digit * 64
            provenance = comparison_root / "provenance.json"
            provenance.write_text(
                json.dumps(
                    {
                        "schema": "go2.review_comparison_provenance.v1",
                        "acquisitionId": acquisition_id,
                        "frame": "map",
                        "sourcePlySha256": source_hash,
                        "sourcePointCount": 100,
                        "pdalPipelineSha256": "a" * 64,
                        "metadataSha256": hashlib.sha256(metadata.read_bytes()).hexdigest(),
                        "conversion": {
                            "pdalExecutable": "pdal",
                            "potreeConverterExecutable": "PotreeConverter",
                        },
                    }
                )
            )
            comparison_sources[acquisition_id] = {
                "acquisitionId": acquisition_id,
                "artifact": "potree",
                "metadataPath": "comparisons/%s/metadata.json" % acquisition_id,
                "metadataSha256": hashlib.sha256(metadata.read_bytes()).hexdigest(),
                "provenancePath": "comparisons/%s/provenance.json" % acquisition_id,
                "provenanceSha256": hashlib.sha256(provenance.read_bytes()).hexdigest(),
                "sourcePlySha256": source_hash,
                "pointCount": 100,
            }
        self.review_tasks.write_text(
            json.dumps(
                {
                    "schema": "go2.review_queue.v1",
                    "summary": {
                        "total": 1,
                        "pending": 1,
                        "decided": 0,
                        "deferred": 0,
                        "currentTaskId": "object-1",
                        "lastDecidedTaskId": None,
                    },
                    "current": None,
                    "tasks": [
                        {
                            "taskId": "object-1",
                            "kind": "object_persistence",
                            "evidence": {
                                "acquisitionComparison": [
                                    {
                                        "acquisitionId": "pass-a",
                                        "state": "present",
                                        "observableVoxelCount": 8,
                                        "hitVoxelCount": 7,
                                        "componentVoxelCount": 8,
                                    },
                                    {
                                        "acquisitionId": "pass-b",
                                        "state": "clear",
                                        "observableVoxelCount": 8,
                                        "hitVoxelCount": 0,
                                        "componentVoxelCount": 8,
                                    },
                                ],
                                "visualComparison": {
                                    "schema": "go2.review_visual_comparison.v1",
                                    "frame": "map",
                                    "cameraContract": "same_task_bounds_v1",
                                    "present": comparison_sources["pass-a"],
                                    "clear": comparison_sources["pass-b"],
                                },
                            },
                            "decisionReadiness": {
                                "ready": True,
                                "reason": "fixture visual evidence is complete",
                            },
                        }
                    ],
                }
            )
        )

    def release_artifacts_with_single_decision(
        self,
        parent,
        *,
        task_id="object-1",
        decision="keep_fixed",
        state="decided",
    ):
        artifacts = self.release_artifacts(parent)
        deferred = 1 if state == "deferred" else 0
        audit = {
            "schema": "go2.review_audit.v1",
            "siteId": "park-a",
            "sourceReviewVersionId": parent["versionId"],
            "sourceReviewManifestHash": parent["manifestHash"],
            "operator": "operator-a",
            "exportedAt": 1785600000.0,
            "summary": {
                "total": 1,
                "pending": 0,
                "decided": 1 - deferred,
                "deferred": deferred,
                "currentTaskId": None,
                "lastDecidedTaskId": task_id,
            },
            "decisions": [
                {
                    "taskId": task_id,
                    "kind": "object_persistence",
                    "decision": decision,
                    "state": state,
                    "note": "",
                    "decidedBy": "operator-a",
                    "decidedAt": 1785600000.0,
                    "decisionHistory": [],
                }
            ],
        }
        audit["auditHash"] = hashlib.sha256(
            json.dumps(
                audit,
                ensure_ascii=False,
                sort_keys=True,
                separators=(",", ":"),
            ).encode("utf-8")
        ).hexdigest()
        self.review_audit.write_text(json.dumps(audit))
        self.write_validation_evidence(audit["auditHash"])
        return artifacts

    def test_review_version_is_immutable_and_verifiable(self):
        version = self.create_review()
        self.assertEqual(version["schema"], "go2.map_version.v1")
        self.assertEqual(version["purpose"], "review")
        self.assertRegex(version["manifestHash"], r"^[0-9a-f]{64}$")
        metadata = self.store.resolve_artifact(
            "review-001",
            "potree",
            "metadata.json",
        )
        self.assertEqual(json.loads(metadata.read_text())["version"], "2.0")
        self.assertEqual(metadata.stat().st_mode & 0o222, 0)

    def test_review_version_can_seal_registered_field_reference_route(self):
        artifacts = self.review_artifacts()
        artifacts["reference_route"] = self.reference_route
        version = self.store.create_version(
            site_id="park-a",
            created_by="operator-a",
            source_session_ids=["session-a"],
            artifacts=artifacts,
            coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
            calibration_hash=self.release_calibration.sensor_internal_calibration.digest,
            purpose="review",
            version_id="review-with-reference",
        )
        self.assertIn("reference_route", version["artifacts"])
        sealed = self.store.resolve_artifact(
            "review-with-reference", "reference_route"
        )
        self.assertEqual(json.loads(sealed.read_text())["frame"], "map")

    def test_tampered_registered_reference_route_is_rejected(self):
        payload = json.loads(self.reference_route.read_text())
        payload["waypoints"][0]["x"] = 99.0
        self.reference_route.write_text(json.dumps(payload))
        artifacts = self.review_artifacts()
        artifacts["reference_route"] = self.reference_route
        with self.assertRaisesRegex(MapStoreError, "hash"):
            self.store.create_version(
                site_id="park-a",
                created_by="operator-a",
                source_session_ids=["session-a"],
                artifacts=artifacts,
                coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
                calibration_hash=self.release_calibration.sensor_internal_calibration.digest,
                purpose="review",
                version_id="review-bad-reference",
            )

    def test_object_review_comparison_must_bind_real_potree_metadata(self):
        self.configure_single_review_task()
        payload = json.loads(self.review_tasks.read_text())
        payload["tasks"][0]["evidence"]["visualComparison"]["clear"][
            "metadataSha256"
        ] = "f" * 64
        self.review_tasks.write_text(json.dumps(payload))
        with self.assertRaisesRegex(MapStoreError, "metadata hash mismatch"):
            self.create_review("review-bad-comparison-hash")

    def test_review_overview_bounds_must_match_pixel_affine(self):
        metadata_path = self.site_overview / "metadata.json"
        metadata = json.loads(metadata_path.read_text())
        metadata["bounds"]["max"][0] += 1.0
        metadata_path.write_text(json.dumps(metadata))

        with self.assertRaisesRegex(MapStoreError, "affine"):
            self.create_review("review-bad-overview-bounds")

    def test_any_artifact_mutation_is_detected(self):
        self.create_review()
        octree = self.store.resolve_artifact("review-001", "potree", "octree.bin")
        octree.chmod(0o644)
        octree.write_bytes(b"tampered")
        with self.assertRaisesRegex(MapStoreError, "integrity"):
            self.store.verify("review-001")

    def test_review_map_cannot_be_activated(self):
        self.create_review()
        gates = {
            "reviewComplete": True,
            "localizationValidated": True,
            "routeValidated": True,
            "safetyGatePassed": True,
        }
        with self.assertRaisesRegex(MapStoreError, "release map"):
            self.store.activate(
                site_id="park-a",
                version_id="review-001",
                approved_by="operator-a",
                gates=gates,
            )

    def test_release_mount_must_match_parent_capture_even_without_reference_route(self):
        artifacts = self.review_artifacts()
        artifacts["capture_manifests"] = self.write_capture_manifests(
            mount_hash="f" * 64
        )
        parent = self.store.create_version(
            site_id="park-a",
            created_by="operator-a",
            source_session_ids=["session-a"],
            artifacts=artifacts,
            coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
            calibration_hash=self.release_calibration.sensor_internal_calibration.digest,
            purpose="review",
            version_id="review-wrong-capture-mount",
        )
        with self.assertRaisesRegex(
            MapStoreError, "differs from parent capture"
        ):
            self.store.create_version(
                site_id="park-a",
                created_by="engineer-a",
                source_session_ids=["session-a"],
                artifacts=self.release_artifacts(parent),
                coordinate_contract_hash=(
                    self.release_calibration.coordinate_contract.digest
                ),
                calibration_hash=self.release_calibration.digest,
                purpose="release",
                parent_version_id=parent["versionId"],
                version_id="release-wrong-capture-mount",
            )

    def test_release_requires_every_gate_and_pins_manifest(self):
        parent = self.create_review()
        release = self.store.create_version(
            site_id="park-a",
            created_by="engineer-a",
            source_session_ids=["session-a", "session-b"],
            artifacts=self.release_artifacts(parent),
            coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
            calibration_hash=self.release_calibration.digest,
            purpose="release",
            parent_version_id=parent["versionId"],
            version_id="release-001",
        )
        with self.assertRaisesRegex(MapStoreError, "localizationValidated"):
            self.store.activate(
                site_id="park-a",
                version_id="release-001",
                approved_by="engineer-a",
                gates={
                    "reviewComplete": True,
                    "localizationValidated": False,
                    "routeValidated": True,
                    "safetyGatePassed": True,
                },
            )
        activation = self.store.activate(
            site_id="park-a",
            version_id="release-001",
            approved_by="engineer-a",
            gates={
                "reviewComplete": True,
                "localizationValidated": True,
                "routeValidated": True,
                "safetyGatePassed": True,
            },
        )
        self.assertEqual(activation["manifestHash"], release["manifestHash"])
        self.assertEqual(self.store.active("park-a")["versionId"], "release-001")
        audit = self.root / "map-store" / "sites" / "park-a" / "activation_audit.jsonl"
        self.assertEqual(len(audit.read_text().splitlines()), 1)
        active_pointer = audit.parent / "active.json"
        active_pointer.unlink()
        active_pointer.symlink_to(audit)
        with self.assertRaisesRegex(MapStoreError, "cannot be a symlink"):
            self.store.active("park-a")

    def test_failed_runtime_activation_restores_exact_previous_pointer(self):
        parent = self.create_review()
        gates = {
            "reviewComplete": True,
            "localizationValidated": True,
            "routeValidated": True,
            "safetyGatePassed": True,
        }
        for version_id in ("release-stable", "release-rejected"):
            self.store.create_version(
                site_id="park-a",
                created_by="engineer-a",
                source_session_ids=["session-a"],
                artifacts=self.release_artifacts(parent),
                coordinate_contract_hash=(
                    self.release_calibration.coordinate_contract.digest
                ),
                calibration_hash=self.release_calibration.digest,
                purpose="release",
                parent_version_id=parent["versionId"],
                version_id=version_id,
            )
        previous = self.store.activate(
            site_id="park-a",
            version_id="release-stable",
            approved_by="operator-a",
            gates=gates,
        )
        failed = self.store.activate(
            site_id="park-a",
            version_id="release-rejected",
            approved_by="operator-b",
            gates=gates,
        )

        rollback = self.store.rollback_activation(
            site_id="park-a",
            failed_activation=failed,
            previous_activation=previous,
            rolled_back_by="operator-b",
            reason="NEW_RUNTIME_STATUS_TIMEOUT",
        )

        self.assertEqual(self.store.active("park-a"), previous)
        self.assertEqual(
            rollback["failedActivation"]["versionId"], "release-rejected"
        )
        self.assertEqual(
            rollback["restoredActivation"]["versionId"], "release-stable"
        )
        audit = (
            self.root
            / "map-store"
            / "sites"
            / "park-a"
            / "activation_rollback_audit.jsonl"
        )
        self.assertEqual(len(audit.read_text().splitlines()), 1)
        with self.assertRaisesRegex(MapStoreError, "concurrently"):
            self.store.rollback_activation(
                site_id="park-a",
                failed_activation=failed,
                previous_activation=previous,
                rolled_back_by="operator-b",
                reason="STALE_RETRY",
            )

    def test_release_rejects_missing_runtime_artifacts(self):
        with self.assertRaisesRegex(MapStoreError, "missing release artifacts"):
            self.store.create_version(
                site_id="park-a",
                created_by="engineer-a",
                source_session_ids=["session-a"],
                artifacts=self.review_artifacts(),
                coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
                calibration_hash=self.release_calibration.digest,
                purpose="release",
                version_id="release-incomplete",
            )

    def test_release_rejects_invalid_initialization_zone(self):
        parent = self.create_review()
        payload = json.loads(self.runtime_profile.read_text())
        payload["localization"]["initializationZone"]["radiusM"] = 0.01
        self.runtime_profile.write_text(json.dumps(payload))
        with self.assertRaisesRegex(MapStoreError, "between 0.5m and 6m"):
            self.store.create_version(
                site_id="park-a",
                created_by="engineer-a",
                source_session_ids=["session-a"],
                artifacts=self.release_artifacts(parent),
                coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
                calibration_hash=self.release_calibration.digest,
                purpose="release",
                parent_version_id=parent["versionId"],
                version_id="release-bad-zone",
            )

    def test_release_rejects_claimed_gate_without_evidence(self):
        parent = self.create_review()
        artifacts = self.release_artifacts(parent)
        payload = json.loads(self.validation_report.read_text())
        payload["checks"]["localizationValidated"].pop("evidenceHash")
        self.validation_report.write_text(json.dumps(payload))
        with self.assertRaisesRegex(MapStoreError, "evidenceHash"):
            self.store.create_version(
                site_id="park-a",
                created_by="engineer-a",
                source_session_ids=["session-a"],
                artifacts=artifacts,
                coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
                calibration_hash=self.release_calibration.digest,
                purpose="release",
                parent_version_id=parent["versionId"],
                version_id="release-no-evidence",
            )

    def test_release_rejects_deferred_field_facts_without_forcing_a_guess(self):
        self.configure_single_review_task()
        parent = self.create_review()
        artifacts = self.release_artifacts_with_single_decision(
            parent,
            decision="defer",
            state="deferred",
        )
        with self.assertRaisesRegex(MapStoreError, "collect more evidence"):
            self.store.create_version(
                site_id="park-a",
                created_by="engineer-a",
                source_session_ids=["session-a"],
                artifacts=artifacts,
                coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
                calibration_hash=self.release_calibration.digest,
                purpose="release",
                parent_version_id=parent["versionId"],
                version_id="release-deferred",
            )

    def test_release_audit_must_match_exact_parent_tasks(self):
        self.configure_single_review_task()
        parent = self.create_review()
        artifacts = self.release_artifacts_with_single_decision(
            parent,
            task_id="another-object",
        )
        with self.assertRaisesRegex(MapStoreError, "exactly match parent"):
            self.store.create_version(
                site_id="park-a",
                created_by="engineer-a",
                source_session_ids=["session-a"],
                artifacts=artifacts,
                coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
                calibration_hash=self.release_calibration.digest,
                purpose="release",
                parent_version_id=parent["versionId"],
                version_id="release-wrong-audit",
            )

    def test_release_references_parent_without_copying_review_geometry(self):
        parent = self.create_review()
        release = self.store.create_version(
            site_id="park-a",
            created_by="engineer-a",
            source_session_ids=["session-a"],
            artifacts=self.release_artifacts(parent),
            coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
            calibration_hash=self.release_calibration.digest,
            purpose="release",
            parent_version_id=parent["versionId"],
            version_id="release-slim",
        )
        self.assertEqual(release["parentVersionId"], parent["versionId"])
        self.assertEqual(set(release["artifacts"]), PURPOSE_REQUIREMENTS["release"])
        self.assertFalse(
            (self.store.versions_root / "release-slim" / "artifacts" / "map").exists()
        )

    def test_robot_imports_verified_slim_release_without_parent_review_map(self):
        parent = self.create_review()
        release = self.store.create_version(
            site_id="park-a",
            created_by="engineer-a",
            source_session_ids=["session-a"],
            artifacts=self.release_artifacts(parent),
            coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
            calibration_hash=self.release_calibration.digest,
            purpose="release",
            parent_version_id=parent["versionId"],
            version_id="release-for-robot",
        )
        robot_store = MapVersionStore(self.root / "robot-map-store")
        installed = robot_store.install_release_version(
            self.store.versions_root / release["versionId"],
            expected_site_id="park-a",
            expected_version_id=release["versionId"],
            expected_manifest_hash=release["manifestHash"],
            expected_robot_id=self.release_calibration.robot_id,
            expected_sensor_id=self.release_calibration.sensor_id,
        )
        self.assertEqual(installed["manifestHash"], release["manifestHash"])
        self.assertFalse((robot_store.versions_root / parent["versionId"]).exists())
        self.assertEqual(
            robot_store.install_release_version(
                self.store.versions_root / release["versionId"],
                expected_site_id="park-a",
                expected_version_id=release["versionId"],
                expected_manifest_hash=release["manifestHash"],
                expected_robot_id=self.release_calibration.robot_id,
                expected_sensor_id=self.release_calibration.sensor_id,
            )["manifestHash"],
            release["manifestHash"],
        )
        with self.assertRaisesRegex(MapStoreError, "different robot/sensor"):
            robot_store.install_release_version(
                self.store.versions_root / release["versionId"],
                expected_site_id="park-a",
                expected_version_id=release["versionId"],
                expected_manifest_hash=release["manifestHash"],
                expected_robot_id="another-go2",
                expected_sensor_id=self.release_calibration.sensor_id,
            )

    def test_robot_rejects_tampered_release_before_it_becomes_addressable(self):
        parent = self.create_review()
        release = self.store.create_version(
            site_id="park-a",
            created_by="engineer-a",
            source_session_ids=["session-a"],
            artifacts=self.release_artifacts(parent),
            coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
            calibration_hash=self.release_calibration.digest,
            purpose="release",
            parent_version_id=parent["versionId"],
            version_id="release-tamper-test",
        )
        received = self.inputs / "received-release"
        shutil.copytree(self.store.versions_root / release["versionId"], received)
        for path in received.rglob("*"):
            path.chmod(0o755 if path.is_dir() else 0o644)
        received.chmod(0o755)
        (received / "artifacts" / "navigation" / "route.json").write_text("{}")
        robot_store = MapVersionStore(self.root / "robot-map-store-tampered")
        with self.assertRaisesRegex(MapStoreError, "integrity"):
            robot_store.install_release_version(
                received,
                expected_site_id="park-a",
                expected_version_id=release["versionId"],
                expected_manifest_hash=release["manifestHash"],
                expected_robot_id=self.release_calibration.robot_id,
                expected_sensor_id=self.release_calibration.sensor_id,
            )
        self.assertFalse(
            (robot_store.versions_root / release["versionId"]).exists()
        )

    def test_artifact_resolution_rejects_traversal(self):
        self.create_review()
        with self.assertRaisesRegex(MapStoreError, "unsafe artifact path"):
            self.store.resolve_artifact(
                "review-001",
                "potree",
                "../manifest.json",
            )

    @unittest.skipUnless(hasattr(os, "symlink"), "symlinks unsupported")
    def test_artifact_source_symlink_is_rejected(self):
        linked = self.inputs / "linked-cloud.ply"
        linked.symlink_to(self.cloud)
        artifacts = self.review_artifacts()
        artifacts["map_cloud"] = linked
        with self.assertRaisesRegex(MapStoreError, "symlink"):
            self.store.create_version(
                site_id="park-a",
                created_by="operator-a",
                source_session_ids=["session-a"],
                artifacts=artifacts,
                coordinate_contract_hash=self.release_calibration.coordinate_contract.digest,
                calibration_hash=(
                    self.release_calibration.sensor_internal_calibration.digest
                ),
                purpose="review",
                version_id="review-symlink",
            )


if __name__ == "__main__":
    unittest.main()
