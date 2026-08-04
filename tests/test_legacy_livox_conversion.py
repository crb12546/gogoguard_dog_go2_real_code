import math
import struct
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace


REPO_ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = REPO_ROOT / "services" / "go2_mapping_pipeline"
if str(PIPELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(PIPELINE_ROOT))
SITE_OPS_ROOT = REPO_ROOT / "src" / "go2_site_ops"
if str(SITE_OPS_ROOT) not in sys.path:
    sys.path.insert(0, str(SITE_OPS_ROOT))

from go2_mapping_pipeline.legacy_livox import (  # noqa: E402
    LegacyLivoxConversionError,
    MAXIMUM_SCAN_OFFSET_NS,
    POINT_STRUCT,
    pack_custom_points,
)


def point(index: int = 0, **overrides):
    value = {
        "offset_time": index * 1_000_000,
        "x": 1.0 + index,
        "y": -2.0 - index,
        "z": 0.25,
        "reflectivity": 17 + index,
        "tag": index % 4,
        "line": index % 6,
    }
    value.update(overrides)
    return SimpleNamespace(**value)


def message(points=None, *, point_num=None, timebase=1_700_000_000_000_000_000):
    points = list(points if points is not None else [point(index) for index in range(100)])
    return SimpleNamespace(
        points=points,
        point_num=len(points) if point_num is None else point_num,
        timebase=timebase,
    )


class LegacyLivoxPointPackingTests(unittest.TestCase):
    def test_packs_exact_livox_pointxyzrtlt_layout(self):
        source = message()
        payload = pack_custom_points(source)

        self.assertEqual(POINT_STRUCT.size, 26)
        self.assertEqual(len(payload), 100 * 26)
        first = POINT_STRUCT.unpack_from(payload, 0)
        last = POINT_STRUCT.unpack_from(payload, 99 * POINT_STRUCT.size)
        self.assertEqual(first[:6], (1.0, -2.0, 0.25, 17.0, 0, 0))
        self.assertEqual(first[6], float(source.timebase))
        self.assertAlmostEqual(last[0], 100.0)
        self.assertEqual(last[3], 116.0)
        self.assertEqual(last[4], 3)
        self.assertEqual(last[5], 3)
        self.assertEqual(last[6], float(source.timebase + 99_000_000))

        raw_timestamp = struct.unpack_from("<d", payload, 18)[0]
        self.assertEqual(raw_timestamp, float(source.timebase))

    def test_epoch_nanoseconds_follow_livox_float64_precision(self):
        # Livox stores absolute epoch nanoseconds as float64.  At this scale a
        # value may round by 128 ns, so the contract is the representable float,
        # while the ROS header remains the exact integer timestamp.
        source = message(timebase=1_778_587_631_791_107_392)
        payload = pack_custom_points(source)
        first_timestamp = POINT_STRUCT.unpack_from(payload, 0)[6]
        self.assertEqual(first_timestamp, float(source.timebase))
        self.assertGreater(math.ulp(first_timestamp), 1.0)

    def test_rejects_count_mismatch_or_undersized_scan(self):
        with self.assertRaisesRegex(LegacyLivoxConversionError, "point_num"):
            pack_custom_points(message(point_num=101))
        with self.assertRaisesRegex(LegacyLivoxConversionError, "point_num"):
            pack_custom_points(message(points=[point(index) for index in range(99)]))

    def test_rejects_nonfinite_coordinates_and_unsafe_offsets(self):
        invalid = [point(index) for index in range(100)]
        invalid[7] = point(7, x=math.nan)
        with self.assertRaisesRegex(LegacyLivoxConversionError, "field contract"):
            pack_custom_points(message(points=invalid))

        invalid = [point(index) for index in range(100)]
        invalid[7] = point(7, offset_time=MAXIMUM_SCAN_OFFSET_NS + 1)
        with self.assertRaisesRegex(LegacyLivoxConversionError, "field contract"):
            pack_custom_points(message(points=invalid))

    def test_rejects_invalid_reflectivity_tag_and_line(self):
        for override in ({"reflectivity": 256}, {"tag": -1}, {"line": 256}):
            invalid = [point(index) for index in range(100)]
            invalid[0] = point(0, **override)
            with self.assertRaisesRegex(LegacyLivoxConversionError, "field contract"):
                pack_custom_points(message(points=invalid))


class LegacyLivoxCommandContractTests(unittest.TestCase):
    def test_cli_exposes_safe_one_way_conversion(self):
        cli = (PIPELINE_ROOT / "go2_mapping_pipeline" / "cli.py").read_text(
            encoding="utf-8"
        )
        self.assertIn('"convert-legacy-livox"', cli)
        self.assertIn('convert_legacy_livox_bag(', cli)
        requirements = (PIPELINE_ROOT / "requirements-analysis.txt").read_text(
            encoding="utf-8"
        )
        self.assertIn("rosbags==0.11.3", requirements)


if __name__ == "__main__":
    unittest.main()
