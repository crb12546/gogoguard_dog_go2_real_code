import math
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PKG_ROOT = ROOT / "src" / "go2_site_ops"
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from go2_site_ops.coverage import CoverageMap, CoveragePolicy  # noqa: E402
from go2_site_ops.delivery_session import DeliverySession, SessionError  # noqa: E402
from go2_site_ops.review import ReviewTask  # noqa: E402


class CoverageMapTest(unittest.TestCase):
    def setUp(self):
        self.coverage = CoverageMap(
            CoveragePolicy(
                resolution_m=2.0,
                minimum_passes=2,
                minimum_overlap=0.2,
                minimum_information=0.2,
            )
        )
        self.coverage.set_route_target([(0.0, 0.0), (10.0, 0.0)], margin_m=2.5)
        self.assertGreater(len(self.coverage.cells), 0)

    def scan(self, pass_id, sensor, points, heading=0.0, dynamic=0.0, speed=0.3):
        return self.coverage.record_scan(
            sensor_x=sensor[0],
            sensor_y=sensor[1],
            heading_rad=heading,
            observed_points=points,
            pass_id=pass_id,
            timestamp=100.0,
            overlap=0.6,
            information=0.7,
            dynamic_fraction=dynamic,
            speed_mps=speed,
        )

    def test_one_direction_is_not_enough_but_opposite_pass_is_good(self):
        point = (4.5, 0.5)
        key = self.coverage.point_to_key(point)
        self.scan("outbound", (2.0, 0.5), [point], heading=0.0)
        self.assertEqual(self.coverage.cells[key].grade(self.coverage.policy), "weak")
        self.assertIn("不同方向", self.coverage.cells[key].reason(self.coverage.policy))
        self.scan("return", (7.0, 0.5), [point], heading=math.pi)
        self.assertEqual(self.coverage.cells[key].grade(self.coverage.policy), "good")

    def test_repeating_same_view_does_not_fake_direction_diversity(self):
        point = (4.5, 0.5)
        key = self.coverage.point_to_key(point)
        self.scan("pass-1", (2.0, 0.5), [point])
        self.scan("pass-2", (2.2, 0.5), [point])
        self.assertEqual(self.coverage.cells[key].grade(self.coverage.policy), "weak")

    def test_dynamic_region_is_sent_to_review(self):
        point = (4.5, 0.5)
        key = self.coverage.point_to_key(point)
        self.scan("pass-1", (2.0, 0.5), [point], dynamic=0.8)
        self.assertEqual(self.coverage.cells[key].grade(self.coverage.policy), "review")

    def test_unknown_dynamic_fraction_is_not_silently_treated_as_zero(self):
        point = (4.5, 0.5)
        key = self.coverage.point_to_key(point)
        self.scan("pass-1", (2.0, 0.5), [point], dynamic=None)
        cell = self.coverage.cells[key]
        self.assertIsNone(cell.average_dynamic_fraction)
        self.assertEqual(cell.dynamic_observation_frames, 0)
        restored = CoverageMap.from_state_dict(self.coverage.to_state_dict())
        self.assertIsNone(restored.cells[key].average_dynamic_fraction)

    def test_speed_warning_overrides_route_instruction(self):
        self.scan("pass-1", (2.0, 0.5), [(4.5, 0.5)], speed=0.9)
        self.assertEqual(self.coverage.guidance()["code"], "SPEED_TOO_HIGH")

    def test_guidance_returns_one_continuous_highlight_with_direction(self):
        guidance = self.coverage.guidance()
        self.assertGreaterEqual(len(guidance["highlightPath"]), 2)
        self.assertLessEqual(len(guidance["highlightPath"]), 11)
        self.assertEqual(guidance["entryPoint"], guidance["highlightPath"][0])
        self.assertEqual(guidance["exitPoint"], guidance["highlightPath"][-1])
        self.assertTrue(math.isfinite(guidance["recommendedHeadingRad"]))
        self.assertIn(guidance["stage"], {"approach", "traverse"})

    def test_guidance_first_sends_operator_to_named_entry_point(self):
        self.coverage.robot_pose = (-20.0, 0.0, 0.0)
        guidance = self.coverage.guidance()
        self.assertEqual(guidance["code"], "COVERAGE_APPROACH_ENTRY")
        self.assertEqual(guidance["stage"], "approach")
        self.assertIn("起点", guidance["message"])
        self.assertGreater(guidance["entryDistanceM"], 3.0)

    def test_clear_road_cells_are_observed_by_lidar_rays(self):
        endpoint = (8.5, 0.5)
        traversed_key = self.coverage.point_to_key((4.5, 0.5))
        self.scan("pass-1", (0.5, 0.5), [endpoint])
        cell = self.coverage.cells[traversed_key]
        self.assertGreater(cell.ray_count, 0)
        self.assertEqual(cell.point_count, 0)

    def test_review_labels_are_restricted(self):
        key = next(iter(self.coverage.cells))
        self.coverage.mark_review(key, "stable_anchor", "固定墙角")
        self.assertEqual(self.coverage.cells[key].review_label, "stable_anchor")
        with self.assertRaises(ValueError):
            self.coverage.mark_review(key, "magic_landmark")


class DeliverySessionTest(unittest.TestCase):
    def test_session_persists_state_atomically(self):
        with tempfile.TemporaryDirectory() as directory:
            state_path = Path(directory) / "session.json"
            session = DeliverySession(session_id="test-session", state_path=state_path)
            session.start("site-a", "operator-a")
            self.assertTrue(state_path.is_file())
            self.assertIn('"state": "capturing"', state_path.read_text())

    def test_restart_restores_exact_coverage_and_review_history(self):
        with tempfile.TemporaryDirectory() as directory:
            state_path = Path(directory) / "session.json"
            session = DeliverySession(session_id="persisted", state_path=state_path)
            session.start("site-a", "operator-a")
            session.coverage.set_route_target([(0.0, 0.0), (10.0, 0.0)], 2.5)
            session.coverage.record_scan(
                sensor_x=0.5,
                sensor_y=0.5,
                heading_rad=0.0,
                observed_points=[(8.5, 0.5)],
                pass_id="outbound",
                timestamp=123.0,
                overlap=0.6,
                information=0.7,
                dynamic_fraction=0.1,
                speed_mps=0.3,
            )
            task = ReviewTask(
                kind="object_persistence",
                title="临时物体",
                question="这是固定设施吗？",
                map_center=(2.0, 1.0, 0.5),
                bounds_min=(1.0, 0.0, 0.0),
                bounds_max=(3.0, 2.0, 1.0),
                evidence={
                    "seenSessions": 1,
                    "totalSessions": 2,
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
                        "present": {
                            "acquisitionId": "pass-a",
                            "artifact": "potree",
                            "metadataPath": "comparisons/pass-a/metadata.json",
                            "metadataSha256": "1" * 64,
                            "provenancePath": "comparisons/pass-a/provenance.json",
                            "provenanceSha256": "5" * 64,
                            "sourcePlySha256": "2" * 64,
                            "pointCount": 100,
                        },
                        "clear": {
                            "acquisitionId": "pass-b",
                            "artifact": "potree",
                            "metadataPath": "comparisons/pass-b/metadata.json",
                            "metadataSha256": "3" * 64,
                            "provenancePath": "comparisons/pass-b/provenance.json",
                            "provenanceSha256": "6" * 64,
                            "sourcePlySha256": "4" * 64,
                            "pointCount": 100,
                        },
                    },
                },
            )
            session.review.add(task)
            session.review.decide(task.task_id, "defer", "operator-a", "稍后确认")
            session.update_context(
                {"reviewVersionId": "review-001", "reviewManifestHash": "a" * 64}
            )
            before = session.snapshot()

            restored = DeliverySession(state_path=state_path)
            after = restored.snapshot()

            self.assertTrue(restored.loaded)
            self.assertEqual(after["sessionId"], "persisted")
            self.assertEqual(after["coverage"], before["coverage"])
            self.assertEqual(after["review"], before["review"])
            self.assertEqual(after["context"], before["context"])

    def test_incomplete_coverage_cannot_be_accepted_for_build(self):
        session = DeliverySession(session_id="test-session")
        session.start("site-a", "operator-a")
        session.coverage.set_route_target([(0.0, 0.0), (5.0, 0.0)], 2.0)
        session.transition("capture_review")
        with self.assertRaisesRegex(SessionError, "not ready"):
            session.transition("ready_to_build")

    def test_scan_state_must_be_capturing(self):
        session = DeliverySession(session_id="test-session")
        with self.assertRaisesRegex(SessionError, "cannot transition"):
            session.transition("paused")


if __name__ == "__main__":
    unittest.main()
