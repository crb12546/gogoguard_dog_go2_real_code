import importlib.util
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NUMPY_SPEC = importlib.util.find_spec("numpy")
np = importlib.import_module("numpy") if NUMPY_SPEC is not None else None
SPEC = importlib.util.spec_from_file_location(
    "benchmark_localization", ROOT / "tools" / "benchmark_localization.py"
)
BENCHMARK = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(BENCHMARK)


class LocalizationBenchmarkEvidenceTest(unittest.TestCase):
    def test_checked_in_history_is_explicitly_non_release_evidence(self):
        import json

        payload = json.loads(
            (
                ROOT
                / "docs/current/evidence/localization_benchmark_lab_small_001_104.json"
            ).read_text(encoding="utf-8")
        )
        self.assertEqual(
            payload["schema"], "go2.localization_benchmark.v1"
        )
        self.assertFalse(payload["releaseEvidence"])
        self.assertEqual(len(payload["scenarios"]), 104)
        eligible = [
            scenario
            for scenario in payload["scenarios"]
            if scenario["reason"] != "insufficient_accumulated_frames"
        ]
        accepted = [scenario for scenario in eligible if scenario["accepted"]]
        self.assertEqual(len(eligible), 99)
        self.assertEqual(len(accepted), 89)
        self.assertFalse(
            any(
                scenario["translationErrorM"] > 0.15
                or scenario["rotationErrorDeg"] > 2.0
                for scenario in accepted
            )
        )


@unittest.skipUnless(NUMPY_SPEC is not None, "benchmark test requires optional numpy")
class LocalizationBenchmarkToolTest(unittest.TestCase):
    def _write_pcd(self, path, points):
        lines = [
            "# .PCD v0.7",
            "VERSION 0.7",
            "FIELDS x y z",
            "SIZE 4 4 4",
            "TYPE F F F",
            "COUNT 1 1 1",
            "WIDTH %d" % len(points),
            "HEIGHT 1",
            "POINTS %d" % len(points),
            "DATA ascii",
        ]
        lines.extend("%s %s %s" % tuple(point) for point in points)
        path.write_text("\n".join(lines) + "\n", encoding="ascii")

    def test_accumulation_aligns_past_frames_into_current_frame(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            points = [(float(index), 0.0, 0.0) for index in range(100)]
            self._write_pcd(root / "a.pcd", points)
            self._write_pcd(root / "b.pcd", points)
            self._write_pcd(root / "c.pcd", points)
            identity = np.eye(4)
            shifted = np.eye(4)
            shifted[0, 3] = 1.0
            records = {
                "a.pcd": {"stamp": 0.0, "transform": identity, "filename": "a.pcd"},
                "b.pcd": {"stamp": 1.0, "transform": shifted, "filename": "b.pcd"},
                "c.pcd": {"stamp": 4.0, "transform": shifted, "filename": "c.pcd"},
            }
            source, selected = BENCHMARK.accumulated_source(
                "b.pcd", records, root, 2.5, 2, np
            )
            self.assertEqual([record["filename"] for record in selected], ["a.pcd", "b.pcd"])
            self.assertEqual(source.shape, (200, 3))
            # In b's frame, the origin of the earlier a frame is one metre back.
            self.assertAlmostEqual(source[0, 0], -1.0)
            self.assertAlmostEqual(source[100, 0], 0.0)

    def test_accumulation_rejects_too_short_history(self):
        identity = np.eye(4)
        records = {
            "a.pcd": {"stamp": 0.0, "transform": identity, "filename": "a.pcd"},
            "b.pcd": {"stamp": 10.0, "transform": identity, "filename": "b.pcd"},
        }
        source, selected = BENCHMARK.accumulated_source(
            "b.pcd", records, Path("/unused"), 2.5, 2, np
        )
        self.assertIsNone(source)
        self.assertEqual(len(selected), 1)


if __name__ == "__main__":
    unittest.main()
