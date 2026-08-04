import json
import math
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
if str(PIPELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(PIPELINE_ROOT))

from go2_mapping_pipeline.map_quality import (  # noqa: E402
    MapQualityPolicy,
    build_map_quality_bundle,
)


def write_plane(path: Path, width: int, height: int, *, slope: float = 0.0) -> None:
    with path.open("w", encoding="ascii") as stream:
        stream.write(
            "ply\nformat ascii 1.0\nelement vertex %d\n"
            "property float x\nproperty float y\nproperty float z\nend_header\n"
            % (width * height)
        )
        for iy in range(height):
            for ix in range(width):
                x = ix * 0.10
                y = iy * 0.10
                stream.write("%.4f %.4f %.4f\n" % (x, y, slope * x))


def write_trajectory(path: Path) -> None:
    path.write_text(
        "1.0 0.0 0.0 0.0 0 0 0 1\n"
        "2.0 4.0 2.0 0.0 0 0 0 1\n"
        "3.0 8.0 4.0 0.0 0 0 0 1\n",
        encoding="ascii",
    )


class MapQualityTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.policy = MapQualityPolicy(image_size_px=64)

    def tearDown(self):
        self.temporary.cleanup()

    def test_sparse_export_is_rejected_but_keeps_visual_diagnostics(self):
        source = self.root / "sparse.ply"
        write_plane(source, 31, 19)
        result = build_map_quality_bundle(source, self.root / "quality", policy=self.policy)
        self.assertEqual(result["state"], "failed")
        self.assertIn("MAP_VERTEX_COUNT_TOO_LOW", result["failureCodes"])
        self.assertTrue((self.root / "quality" / "report.html").is_file())
        image = self.root / "quality" / "images" / "top_density.png"
        self.assertEqual(image.read_bytes()[:8], b"\x89PNG\r\n\x1a\n")

    def test_dense_level_map_passes_geometry_gate(self):
        source = self.root / "level.ply"
        trajectory = self.root / "traj_lidar.txt"
        write_plane(source, 120, 100)
        write_trajectory(trajectory)
        result = build_map_quality_bundle(
            source,
            self.root / "level-quality",
            policy=self.policy,
            trajectory_path=trajectory,
        )
        self.assertEqual(result["state"], "passed")
        self.assertTrue(result["geometryEligible"])
        metrics = json.loads((self.root / "level-quality" / "metrics.json").read_text())
        self.assertEqual(metrics["declaredVertexCount"], 12_000)
        self.assertLess(metrics["groundPlaneEstimate"]["tiltDeg"], 0.1)
        self.assertEqual(metrics["trajectory"]["poseCount"], 3)
        self.assertTrue(
            (self.root / "level-quality" / "images" / "trajectory_top.png").is_file()
        )

    def test_dense_tilted_map_is_rejected(self):
        source = self.root / "tilted.ply"
        write_plane(source, 120, 100, slope=math.tan(math.radians(18.0)))
        result = build_map_quality_bundle(source, self.root / "tilted-quality", policy=self.policy)
        self.assertEqual(result["state"], "failed")
        self.assertIn("MAP_GROUND_TILT_TOO_HIGH", result["failureCodes"])


if __name__ == "__main__":
    unittest.main()
