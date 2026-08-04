import json
import math
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
for package_root in (PIPELINE_ROOT, SITE_OPS_ROOT):
    if str(package_root) not in sys.path:
        sys.path.insert(0, str(package_root))

from go2_mapping_pipeline.overview import (  # noqa: E402
    OverviewError,
    SiteOverviewPlan,
    potree_input_pipeline,
    potree_bounds,
)


class SiteOverviewPlanTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.metadata = self.root / "metadata.json"

    def tearDown(self):
        self.temporary.cleanup()

    def write_bounds(self, minimum, maximum):
        self.metadata.write_text(
            json.dumps(
                {
                    "version": "2.0",
                    "boundingBox": {"min": minimum, "max": maximum},
                }
            ),
            encoding="utf-8",
        )

    def test_negative_coordinates_are_aligned_outward_to_resolution(self):
        self.write_bounds([-0.21, -1.01, -0.5], [1.02, 0.01, 1.5])

        plan = SiteOverviewPlan.from_potree_metadata(
            self.metadata,
            resolution_m=0.1,
        )

        self.assertAlmostEqual(plan.origin_x, -0.3)
        self.assertAlmostEqual(plan.origin_y, -1.1)
        self.assertEqual(plan.width_px, 14)
        self.assertEqual(plan.height_px, 12)
        for actual, expected in zip(plan.map_bounds, (-0.3, -1.1, 1.1, 0.1)):
            self.assertAlmostEqual(actual, expected)
        pipeline = plan.pdal_pipeline(self.root / "map.ply", self.root / "density.tif")
        writer = pipeline["pipeline"][1]
        self.assertEqual(writer["type"], "writers.gdal")
        self.assertEqual(writer["output_type"], "count")
        self.assertEqual(writer["width"], 14)
        self.assertEqual(writer["height"], 12)
        self.assertAlmostEqual(writer["radius"], 0.1 * math.sqrt(2.0))

        for path, content in (
            (self.root / "map.ply", b"map"),
            (self.root / "pipeline.json", b"pipeline"),
            (self.root / "density.tif", b"tif"),
            (self.root / "density.png", b"png"),
        ):
            path.write_bytes(content)
        metadata = plan.metadata(
            source_ply=self.root / "map.ply",
            pipeline_json=self.root / "pipeline.json",
            density_tif=self.root / "density.tif",
            density_png=self.root / "density.png",
        )
        self.assertEqual(metadata["rendering"]["displayTransform"]["exponent"], 0.35)

    def test_overview_rejects_unbounded_memory_request(self):
        self.write_bounds([0.0, 0.0, 0.0], [1000.0, 1000.0, 2.0])

        with self.assertRaisesRegex(OverviewError, "100 million pixels"):
            SiteOverviewPlan.from_potree_metadata(
                self.metadata,
                resolution_m=0.02,
            )

    def test_position_attribute_bounds_override_octree_cube(self):
        self.metadata.write_text(
            json.dumps(
                {
                    "version": "2.0",
                    "boundingBox": {
                        "min": [-40.0, -40.0, -8.0],
                        "max": [80.0, 80.0, 112.0],
                    },
                    "attributes": [
                        {
                            "name": "position",
                            "min": [-39.0, -20.0, -7.0],
                            "max": [77.0, 23.0, 23.0],
                        }
                    ],
                }
            ),
            encoding="utf-8",
        )

        minimum, maximum = potree_bounds(self.metadata)

        self.assertEqual(minimum, (-39.0, -20.0, -7.0))
        self.assertEqual(maximum, (77.0, 23.0, 23.0))
        plan = SiteOverviewPlan.from_potree_metadata(self.metadata)
        self.assertEqual(plan.width_px, 1160)
        self.assertEqual(plan.height_px, 430)

    def test_flat_or_inverted_potree_bounds_are_rejected(self):
        self.write_bounds([0.0, 2.0, 0.0], [1.0, 2.0, 1.0])

        with self.assertRaisesRegex(OverviewError, "no usable volume"):
            potree_bounds(self.metadata)

    def test_glim_ply_is_bridged_to_potree_with_explicit_las_precision(self):
        pipeline = potree_input_pipeline(
            self.root / "map.ply",
            self.root / "potree-input.las",
        )

        reader, writer = pipeline["pipeline"]
        self.assertEqual(reader["type"], "readers.ply")
        self.assertEqual(writer["type"], "writers.las")
        self.assertEqual(writer["dataformat_id"], 0)
        self.assertEqual(writer["scale_x"], 0.001)
        self.assertEqual(writer["scale_y"], 0.001)
        self.assertEqual(writer["scale_z"], 0.001)
        self.assertEqual(writer["offset_x"], "auto")


if __name__ == "__main__":
    unittest.main()
