import json
import hashlib
import sys
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
CONSOLE_ROOT = ROOT / "apps" / "go2_site_console"
for path in (SITE_OPS_ROOT, CONSOLE_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from backend.server import SiteConsoleApplication, SiteConsoleHandler  # noqa: E402
from tests.site_overview_fixture import write_site_overview  # noqa: E402
from tests.release_calibration_fixture import (  # noqa: E402
    write_release_calibration_bundle,
)


class SiteConsoleMapStreamingTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        root = Path(self.temporary.name)
        inputs = root / "inputs"
        inputs.mkdir()
        glim = inputs / "glim"
        glim.mkdir()
        (glim / "traj_imu.txt").write_text("1 0 0 0 0 0 0 1\n")
        (glim / "traj_lidar.txt").write_text("1 0 0 0 0 0 0 1\n")
        cloud = inputs / "map.ply"
        cloud.write_text("ply\nformat ascii 1.0\nend_header\n")
        potree = inputs / "potree"
        potree.mkdir()
        (potree / "metadata.json").write_text(
            json.dumps(
                {
                    "version": "2.0",
                    "boundingBox": {"min": [0, 0, 0], "max": [10, 10, 2]},
                }
            )
        )
        (potree / "hierarchy.bin").write_bytes(b"hierarchy")
        (potree / "octree.bin").write_bytes(b"0123456789")
        site_overview = write_site_overview(inputs / "site-overview", cloud)
        stability = inputs / "stability.json"
        dynamic_map_analysis = inputs / "dynamic-map-analysis"
        dynamic_map_analysis.mkdir()
        (dynamic_map_analysis / "clean_map.pcd").write_bytes(b"clean")
        (dynamic_map_analysis / "dynamic_map.pcd").write_bytes(b"dynamic")
        stability.write_text(
            json.dumps(
                {
                    "schema": "go2.dynamic_map_evidence.v2",
                    "algorithmContract": {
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
                        "contractSha256": "a055c4246acee391cd5f51dd998b91e3b788258558dd83b684ea1f1f7128a0ed",
                    },
                    "algorithmArtifacts": {
                        "cleanMap": {
                            "path": "clean_map.pcd",
                            "frame": "map",
                            "pointCount": 1,
                            "sha256": hashlib.sha256(b"clean").hexdigest(),
                        },
                        "dynamicMap": {
                            "path": "dynamic_map.pcd",
                            "frame": "map",
                            "pointCount": 0,
                            "sha256": hashlib.sha256(b"dynamic").hexdigest(),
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
        tasks = inputs / "tasks.json"
        tasks.write_text(
            json.dumps(
                {
                    "schema": "go2.review_queue.v1",
                    "summary": {},
                    "current": None,
                    "tasks": [],
                }
            )
        )
        release_calibration, _ = write_release_calibration_bundle(inputs)
        reference_route = inputs / "reference_route.json"
        reference_payload = {
            "schema": "go2.map_reference_route.v1",
            "frame": "map",
            "source": "field_trace",
            "corridorMarginM": 5.0,
            "waypoints": [
                {"x": 100.0, "y": 20.0, "yaw": 0.0, "sourceTimestamp": 1.0},
                {"x": 110.0, "y": 20.0, "yaw": 0.0, "sourceTimestamp": 2.0},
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
                "mountCalibrationSha256": release_calibration.mount_calibration.digest,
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
        reference_route.write_text(json.dumps(reference_payload))

        application = SiteConsoleApplication(
            map_root=root / "maps",
            release_root=root / "release-work",
            release_calibration_bundle=release_calibration,
        )
        self.application = application
        application.map_store.create_version(
            site_id="园区-A",
            created_by="operator-a",
            source_session_ids=["session-a"],
            artifacts={
                "glim_dump": glim,
                "map_cloud": cloud,
                "potree": potree,
                "site_overview": site_overview,
                "stability_evidence": stability,
                "dynamic_map_analysis": dynamic_map_analysis,
                "review_tasks": tasks,
                "reference_route": reference_route,
            },
            coordinate_contract_hash=release_calibration.coordinate_contract.digest,
            calibration_hash=(
                release_calibration.sensor_internal_calibration.digest
            ),
            purpose="review",
            version_id="review-001",
        )
        application.open_review_version("review-001", "operator-a")
        self.assertEqual(application.status()["console"]["reviewVersionId"], "review-001")
        self.assertRegex(
            application.status()["console"]["reviewManifestHash"],
            r"^[0-9a-f]{64}$",
        )
        self.assertEqual(
            application.status()["coverage"]["target"]["route"],
            [[100.0, 20.0], [110.0, 20.0]],
        )
        self.assertEqual(
            application.status()["context"]["referenceRouteSource"],
            "registered_field_trace",
        )
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), SiteConsoleHandler)
        self.server.application = application
        self.server.static_root = None
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = "http://127.0.0.1:%d" % self.server.server_address[1]

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2.0)
        root = Path(self.temporary.name)
        for path in sorted(root.rglob("*"), reverse=True):
            try:
                path.chmod(0o755 if path.is_dir() else 0o644)
            except FileNotFoundError:
                pass
        self.temporary.cleanup()

    def test_potree_octree_supports_byte_ranges(self):
        request = urllib.request.Request(
            self.base + "/api/v1/maps/review-001/artifacts/potree/octree.bin",
            headers={"Range": "bytes=2-5"},
        )
        with urllib.request.urlopen(request) as response:
            self.assertEqual(response.status, 206)
            self.assertEqual(response.headers["Content-Range"], "bytes 2-5/10")
            self.assertEqual(response.headers["Accept-Ranges"], "bytes")
            self.assertEqual(response.read(), b"2345")

    def test_head_returns_size_without_streaming_body(self):
        request = urllib.request.Request(
            self.base + "/api/v1/maps/review-001/artifacts/potree/octree.bin",
            method="HEAD",
        )
        with urllib.request.urlopen(request) as response:
            self.assertEqual(response.status, 200)
            self.assertEqual(response.headers["Content-Length"], "10")
            self.assertEqual(response.read(), b"")

    def test_manifest_and_metadata_are_available(self):
        with urllib.request.urlopen(self.base + "/api/v1/maps/review-001") as response:
            manifest = json.load(response)
        self.assertEqual(manifest["siteId"], "园区-A")
        with urllib.request.urlopen(
            self.base + "/api/v1/maps/review-001/artifacts/potree/metadata.json"
        ) as response:
            metadata = json.load(response)
        self.assertEqual(metadata["version"], "2.0")
        with urllib.request.urlopen(
            self.base
            + "/api/v1/maps/review-001/artifacts/site_overview/metadata.json"
        ) as response:
            overview = json.load(response)
        self.assertEqual(overview["schema"], "go2.site_overview.v1")

    def test_invalid_range_is_rejected(self):
        request = urllib.request.Request(
            self.base + "/api/v1/maps/review-001/artifacts/potree/octree.bin",
            headers={"Range": "bytes=99-100"},
        )
        with self.assertRaises(urllib.error.HTTPError) as caught:
            urllib.request.urlopen(request)
        self.assertEqual(caught.exception.code, 416)

    def test_completed_review_exports_stable_version_bound_audit(self):
        with urllib.request.urlopen(self.base + "/api/v1/review/audit") as response:
            first = json.load(response)
        with urllib.request.urlopen(self.base + "/api/v1/review/audit") as response:
            second = json.load(response)
        self.assertEqual(first["schema"], "go2.review_audit.v1")
        self.assertEqual(first["sourceReviewVersionId"], "review-001")
        self.assertEqual(first["sourceReviewManifestHash"], second["sourceReviewManifestHash"])
        self.assertEqual(first["auditHash"], second["auditHash"])

    def test_route_draft_is_map_version_bound_and_exportable(self):
        snapshot = self.application.mutate(
            "/api/v1/route/draft",
            {
                "reviewVersionId": "review-001",
                "routeId": "main-route",
                "points": [[0.0, 0.0], [5.0, 0.0], [10.0, 2.0]],
            },
        )
        self.assertTrue(snapshot["console"]["routeDraft"]["ready"])
        with urllib.request.urlopen(self.base + "/api/v1/route/artifact") as response:
            route = json.load(response)
        self.assertEqual(route["schema"], "go2.route.v1")
        self.assertEqual(route["routeId"], "main-route")
        self.assertEqual(route["frame"], "map")
        self.assertEqual(len(route["waypoints"]), 3)

    def test_release_request_freezes_inputs_and_route_change_cancels_old_job(self):
        self.application.mutate(
            "/api/v1/route/draft",
            {
                "reviewVersionId": "review-001",
                "routeId": "main-route",
                "points": [[0.0, 0.0], [5.0, 0.0], [10.0, 2.0]],
            },
        )
        requested = self.application.mutate("/api/v1/release/request", {})
        release = requested["console"]["release"]
        self.assertEqual(release["state"], "job_prepared")
        old_job_id = release["jobId"]

        changed = self.application.mutate(
            "/api/v1/route/draft",
            {
                "reviewVersionId": "review-001",
                "routeId": "main-route",
                "points": [[0.0, 0.0], [6.0, 1.0], [11.0, 2.0]],
            },
        )
        self.assertEqual(
            self.application.release_pipeline.status(old_job_id)["state"],
            "cancelled",
        )
        self.assertEqual(changed["console"]["release"]["state"], "ready_for_validation")

    def test_missing_mount_calibration_blocks_release_but_not_route_work(self):
        self.application.mutate(
            "/api/v1/route/draft",
            {
                "reviewVersionId": "review-001",
                "routeId": "main-route",
                "points": [[0.0, 0.0], [5.0, 0.0]],
            },
        )
        saved = self.application.release_calibration_bundle
        self.application.release_calibration_bundle = None
        try:
            snapshot = self.application.status()
            self.assertTrue(snapshot["console"]["routeDraft"]["ready"])
            self.assertEqual(
                snapshot["console"]["release"]["state"],
                "calibration_not_ready",
            )
            self.assertFalse(snapshot["console"]["release"]["ready"])
        finally:
            self.application.release_calibration_bundle = saved

    def test_published_release_requires_explicit_stationary_rollout_confirmation(self):
        self.application.mutate(
            "/api/v1/route/draft",
            {
                "reviewVersionId": "review-001",
                "routeId": "main-route",
                "points": [[0.0, 0.0], [5.0, 0.0]],
            },
        )
        requested = self.application.mutate("/api/v1/release/request", {})
        job_id = requested["console"]["release"]["jobId"]
        job_path = self.application.release_pipeline.jobs_root / job_id / "job.json"
        job = json.loads(job_path.read_text())
        job["state"] = "published"
        job["releaseVersionId"] = "release-for-console"
        job["releaseManifestHash"] = "a" * 64
        job_path.write_text(json.dumps(job))

        with self.assertRaisesRegex(Exception, "stationary"):
            self.application.mutate(
                "/api/v1/release/activate",
                {
                    "versionId": "release-for-console",
                    "stationaryConfirmed": False,
                },
            )
        snapshot = self.application.mutate(
            "/api/v1/release/activate",
            {
                "versionId": "release-for-console",
                "stationaryConfirmed": True,
            },
        )
        deployment = snapshot["console"]["release"]["deployment"]
        self.assertEqual(deployment["state"], "queued")
        self.assertEqual(deployment["requestedBy"], "operator-a")


if __name__ == "__main__":
    unittest.main()
