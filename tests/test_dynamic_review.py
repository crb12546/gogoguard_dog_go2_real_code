import hashlib
import json
import pathlib
import sys
import tempfile
import types
import unittest
from unittest import mock

try:
    import numpy as np
except ImportError:  # The production mapping lock always supplies NumPy.
    np = None


ROOT = pathlib.Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
for package_root in (PIPELINE_ROOT, SITE_OPS_ROOT):
    if str(package_root) not in sys.path:
        sys.path.insert(0, str(package_root))

from go2_mapping_pipeline.dynamic_review import DufomapReviewEngine  # noqa: E402
from go2_mapping_pipeline.release import (  # noqa: E402
    LocalizationSelection,
    ReleaseError,
)
from go2_site_ops.stability import StabilityEvidenceMap  # noqa: E402


class FakeDufomap:
    instances = []

    def __init__(self, *_args, **_kwargs):
        self.integrated = []
        self.propagated = None
        self.__class__.instances.append(self)

    def run(self, points, viewpoint, cloud_transform=True):
        self.integrated.append((points.copy(), list(viewpoint), cloud_transform))

    def oncePropagateCluster(self, if_propagate=False, if_cluster=False):
        self.propagated = (if_propagate, if_cluster)

    def segment(self, points, _viewpoint, cloud_transform=True):
        labels = np.zeros(points.shape[0], dtype=np.uint8)
        labels[-10:] = 1
        return labels


class FakePointCloud:
    def __init__(self):
        stable = np.zeros((110, 3), dtype=np.float32)
        dynamic_a = np.tile(np.array([[1.1, 0.0, 0.0]], np.float32), (5, 1))
        dynamic_b = np.tile(np.array([[1.35, 0.0, 0.0]], np.float32), (5, 1))
        self.np_data = np.concatenate((stable, dynamic_a, dynamic_b), axis=0)
        self.viewpoint = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]

    @staticmethod
    def from_path(_path):
        return FakePointCloud()


def fake_modules():
    package = types.ModuleType("dufomap")
    package.__version__ = "1.1.1"
    package.dufomap = FakeDufomap
    utils = types.ModuleType("dufomap.utils")
    pcdpy3 = types.ModuleType("dufomap.utils.pcdpy3")
    pcdpy3.PointCloud = FakePointCloud

    def save_pcd(path, points):
        pathlib.Path(path).write_bytes(b"pcd:" + str(points.shape[0]).encode("ascii"))

    pcdpy3.save_pcd = save_pcd
    utils.pcdpy3 = pcdpy3
    return {
        "dufomap": package,
        "dufomap.utils": utils,
        "dufomap.utils.pcdpy3": pcdpy3,
    }


@unittest.skipIf(np is None, "dynamic review runtime dependencies are not installed")
class DynamicReviewTest(unittest.TestCase):
    def test_official_api_is_orchestrated_and_output_is_bound_for_review(self):
        FakeDufomap.instances.clear()
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            scans = root / "registered_scans"
            scans.mkdir()
            (scans / "00000000.pcd").write_bytes(b"sealed registered scan")
            raw = root / "octomap_observability.json"
            stable = [0, 0, 0]
            dynamic = [[4, 0, 0], [5, 0, 0]]
            raw.write_text(
                json.dumps(
                    {
                        "schema": "go2.stability_observations.v1",
                        "resolutionM": 0.25,
                        "source": {
                            "bagFileSetHash": "a" * 64,
                            "trajectorySha256": "b" * 64,
                            "minimumRangeM": 0.6,
                            "maximumRangeM": 30.0,
                        },
                        "sessions": [
                            {
                                "acquisitionId": "present",
                                "hitVoxels": [stable, *dynamic],
                                "observableVoxels": [stable, *dynamic],
                            },
                            {
                                "acquisitionId": "clear",
                                "hitVoxels": [stable],
                                "observableVoxels": [stable, *dynamic],
                            },
                        ],
                        "comparisonClouds": [],
                        "registeredScanFrames": [
                            {
                                "acquisitionId": "present",
                                "path": "00000000.pcd",
                                "frame": "map",
                                "timestamp": 1.0,
                                "pointCount": 120,
                            }
                        ],
                    }
                ),
                encoding="utf-8",
            )
            output = root / "stability_observations.json"
            clean = root / "dynamic_map" / "clean_map.pcd"
            moving = root / "dynamic_map" / "dynamic_map.pcd"
            with mock.patch.dict(sys.modules, fake_modules(), clear=False):
                payload = DufomapReviewEngine().run(
                    raw_observations_path=raw,
                    registered_scan_root=scans,
                    output_path=output,
                    clean_map_path=clean,
                    dynamic_map_path=moving,
                )

            self.assertEqual(payload["engine"]["id"], "dufomap")
            self.assertEqual(payload["staticVoxels"], [[0, 0, 0]])
            self.assertEqual(payload["dynamicVoxels"], dynamic)
            self.assertEqual(FakeDufomap.instances[0].propagated, (True, False))
            self.assertFalse(FakeDufomap.instances[0].integrated[0][2])
            self.assertEqual(len(payload["source"]["registeredScanSetSha256"]), 64)
            evidence = StabilityEvidenceMap.from_observation_payload(
                payload, allow_legacy=False
            )
            self.assertEqual(evidence.review_queue().summary()["total"], 1)

    def test_release_rejects_a_tampered_engine_contract(self):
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
        contract["contractSha256"] = hashlib.sha256(
            json.dumps(
                contract,
                sort_keys=True,
                separators=(",", ":"),
                ensure_ascii=False,
            ).encode("utf-8")
        ).hexdigest()
        stability = {
            "schema": "go2.dynamic_map_evidence.v2",
            "algorithmContract": contract,
            "productionDecisionBasis": "approved_dynamic_map_engine",
            "resolutionM": 0.25,
            "voxels": [{"classification": "stable", "key": [0, 0, 0]}],
        }
        review_tasks = {"schema": "go2.review_queue.v1", "tasks": []}
        audit = {"schema": "go2.review_audit.v1", "decisions": []}

        selection = LocalizationSelection.from_evidence(
            stability, review_tasks, audit
        )
        self.assertEqual(selection.stable_voxels, frozenset({(0, 0, 0)}))

        contract["parameters"] = {"mapResolutionM": 0.2}
        with self.assertRaisesRegex(ReleaseError, "contract hash mismatch"):
            LocalizationSelection.from_evidence(stability, review_tasks, audit)


if __name__ == "__main__":
    unittest.main()
