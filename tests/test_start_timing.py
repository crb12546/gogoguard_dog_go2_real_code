import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "go2_nav2_runtime"
for package in (ROOT / "src" / "go2_site_ops", PACKAGE):
    if str(package) not in sys.path:
        sys.path.insert(0, str(package))

from go2_nav2_runtime.start_timing import StartAttemptTimeline  # noqa: E402


class StartAttemptTimelineTest(unittest.TestCase):
    def test_accepted_attempt_measures_each_runtime_boundary(self):
        attempt = StartAttemptTimeline.create(
            attempt_id="attempt-1",
            requested_map_version="release-001",
            requested_route_id="route-1",
            epoch=1000.0,
            monotonic=10.0,
        )
        attempt.mark_goal_requested(epoch=1000.01, monotonic=10.01)
        attempt.mark_service_response(
            success=True,
            reason="NAV2_GOAL_REQUESTED",
            epoch=1000.02,
            monotonic=10.02,
        )
        attempt.mark_goal_decision(
            True,
            epoch=1000.08,
            monotonic=10.08,
        )
        attempt.mark_motion_authorized(epoch=1000.10, monotonic=10.10)
        attempt.mark_first_final_nonzero(epoch=1000.25, monotonic=10.25)

        payload = attempt.snapshot()

        self.assertEqual(payload["schema"], "go2.start_timing.v1")
        self.assertTrue(payload["nav2GoalAccepted"])
        self.assertEqual(payload["stage"], "FIRST_FINAL_NONZERO")
        self.assertAlmostEqual(payload["durationsMs"]["serviceResponseMs"], 20.0)
        self.assertAlmostEqual(payload["durationsMs"]["goalDecisionMs"], 70.0)
        self.assertAlmostEqual(
            payload["durationsMs"]["receiveToFirstFinalNonzeroMs"],
            250.0,
        )

    def test_gate_rejection_finishes_without_a_navigation_goal(self):
        attempt = StartAttemptTimeline.create(
            attempt_id="attempt-rejected",
            epoch=2000.0,
            monotonic=20.0,
        )
        attempt.mark_service_response(
            success=False,
            reason="LOCALIZATION_NOT_TRACKING",
            epoch=2000.03,
            monotonic=20.03,
        )

        payload = attempt.snapshot()

        self.assertEqual(payload["outcome"], "REJECTED")
        self.assertEqual(payload["stage"], "REJECTED")
        self.assertIsNone(payload["goalRequestedAtEpoch"])
        self.assertIsNone(payload["nav2GoalAccepted"])
        self.assertIsNone(payload["firstFinalNonzeroAtEpoch"])

    def test_motion_evidence_cannot_precede_nav2_and_authorization(self):
        attempt = StartAttemptTimeline.create(epoch=1.0, monotonic=1.0)
        with self.assertRaisesRegex(RuntimeError, "before Nav2"):
            attempt.mark_motion_authorized(epoch=1.1, monotonic=1.1)
        with self.assertRaisesRegex(RuntimeError, "precede authorization"):
            attempt.mark_first_final_nonzero(epoch=1.2, monotonic=1.2)


if __name__ == "__main__":
    unittest.main()
