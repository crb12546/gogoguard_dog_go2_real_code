import hashlib
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
for path in (PIPELINE_ROOT, SITE_OPS_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

try:
    import numpy as np
    import open3d as o3d

    HAS_EXTRACTION_DEPS = True
except ImportError:
    np = None
    o3d = None
    HAS_EXTRACTION_DEPS = False

from go2_mapping_pipeline.mount_calibration_validation import (  # noqa: E402
    evaluate_independent_evidence,
)
from go2_mapping_pipeline.mount_validation_extractor import (  # noqa: E402
    write_validation_observations,
)


@unittest.skipUnless(
    HAS_EXTRACTION_DEPS,
    "locked Open3D/NumPy extraction runtime optional",
)
class MountValidationExtractorTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.random = np.random.default_rng(20260802)

    @staticmethod
    def digest(path):
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()

    @staticmethod
    def write_cloud(path, points):
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(np.asarray(points, dtype=float))
        if not o3d.io.write_point_cloud(str(path), cloud, write_ascii=False):
            raise RuntimeError("failed to write synthetic point cloud")

    def ground(self, angle_deg):
        x, y = np.meshgrid(
            np.linspace(-2.8, 2.8, 100),
            np.linspace(-2.8, 2.8, 100),
        )
        angle = math.radians(angle_deg)
        z = -math.tan(angle) * x
        z += self.random.normal(0.0, 0.0015, z.shape)
        return np.column_stack([x.reshape(-1), y.reshape(-1), z.reshape(-1)])

    def l_corner(self, center, height):
        count = 3500
        horizontal = self.random.uniform(-0.55, 0.55, count)
        vertical = self.random.uniform(0.0, height, count)
        first = np.column_stack(
            [
                np.zeros(count),
                horizontal,
                vertical,
            ]
        )
        second = np.column_stack(
            [
                horizontal,
                np.zeros(count),
                vertical,
            ]
        )
        return np.vstack([first, second]) + np.asarray(center, dtype=float)

    @staticmethod
    def perturb(points, translation, yaw_deg):
        yaw = math.radians(yaw_deg)
        rotation = np.asarray(
            [
                [math.cos(yaw), -math.sin(yaw), 0.0],
                [math.sin(yaw), math.cos(yaw), 0.0],
                [0.0, 0.0, 1.0],
            ]
        )
        return np.asarray(points) @ rotation.T + np.asarray(translation)

    def test_sealed_clouds_produce_recomputed_passing_evidence(self):
        solution = self.root / "measured.json"
        solution.write_text(
            json.dumps(
                {
                    "schema": "go2.mount_calibration_solution.v2",
                    "state": "measured",
                    "robotId": "go2-001",
                    "sensorId": "mid360-001",
                    "runs": [],
                    "validation": {"productionAuthorized": False},
                }
            ),
            encoding="utf-8",
        )
        solution.chmod(0o444)
        structure_a = self.l_corner([2.0, 1.0, 0.0], 1.8)
        structure_b = self.l_corner([-2.0, -1.0, 0.0], 1.2)
        world = np.vstack([structure_a, structure_b])
        sessions = []
        for index, source in enumerate(("6" * 64, "7" * 64, "8" * 64)):
            base_path = self.root / ("base-%d.ply" % index)
            world_path = self.root / ("world-%d.ply" % index)
            self.write_cloud(base_path, self.ground(0.10 + 0.03 * index))
            self.write_cloud(
                world_path,
                self.perturb(
                    world,
                    [0.003 * index, -0.002 * index, 0.001 * index],
                    0.04 * index,
                ),
            )
            base_path.chmod(0o444)
            world_path.chmod(0o444)
            sessions.append(
                {
                    "sourceCaptureSha256": source,
                    "baseCloud": {
                        "path": base_path.name,
                        "sha256": self.digest(base_path),
                    },
                    "registeredCloud": {
                        "path": world_path.name,
                        "sha256": self.digest(world_path),
                    },
                }
            )
        plan = self.root / "plan.json"
        plan.write_text(
            json.dumps(
                {
                    "schema": "go2.mount_calibration_validation_plan.v1",
                    "solution": {
                        "path": solution.name,
                        "sha256": self.digest(solution),
                    },
                    "poseSource": "synthetic independent trajectory fixture",
                    "sessions": sessions,
                    "groundCropBase": {
                        "min": [-3.0, -3.0, -0.2],
                        "max": [3.0, 3.0, 0.2],
                    },
                    "fixedStructures": [
                        {
                            "structureId": "corner-a",
                            "boundsValidationWorld": {
                                "min": [1.3, 0.3, -0.2],
                                "max": [2.7, 1.7, 2.0],
                            },
                        },
                        {
                            "structureId": "corner-b",
                            "boundsValidationWorld": {
                                "min": [-2.7, -1.7, -0.2],
                                "max": [-1.3, -0.3, 1.4],
                            },
                        },
                    ],
                }
            ),
            encoding="utf-8",
        )
        plan.chmod(0o444)
        evidence = self.root / "evidence.json"
        extracted = write_validation_observations(plan, evidence)
        self.assertEqual(len(extracted["groundObservations"]), 3)
        self.assertEqual(len(extracted["fixedStructureObservations"]), 6)
        self.assertEqual(evidence.stat().st_mode & 0o777, 0o444)

        result = evaluate_independent_evidence(solution, evidence)
        self.assertTrue(result["passed"])
        self.assertLess(result["ground"]["residualP95Deg"], 0.5)
        self.assertLess(result["fixedStructures"]["translationP95M"], 0.03)
        self.assertLess(result["fixedStructures"]["rotationP95Deg"], 1.0)


if __name__ == "__main__":
    unittest.main()
