import math
import pathlib
import sys
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "go2_site_ops"
if str(PACKAGE) not in sys.path:
    sys.path.insert(0, str(PACKAGE))

from go2_site_ops.coverage_ingest_core import (  # noqa: E402
    PassTracker,
    PoseSpeedEstimator,
    ScanQualityEstimator,
    health_state,
    storage_health,
)


class CoverageIngestCoreTest(unittest.TestCase):
    def test_overlap_and_information_are_measured_from_voxels(self):
        estimator = ScanQualityEstimator(
            voxel_size_m=1.0, information_voxels=4, azimuth_bins=4
        )
        first = [(2.0, 0.0, 0.0), (0.0, 2.0, 0.0), (-2.0, 0.0, 0.0), (0.0, -2.0, 0.0)]
        initial = estimator.estimate(first, sensor_xy=(0.0, 0.0))
        repeated = estimator.estimate(first, sensor_xy=(0.0, 0.0))
        self.assertEqual(initial.overlap, 0.0)
        self.assertEqual(repeated.overlap, 1.0)
        self.assertEqual(repeated.information, 1.0)

    def test_curved_motion_does_not_fake_a_second_pass(self):
        tracker = PassTracker("capture", minimum_stop_s=1.5)
        self.assertEqual(
            tracker.update(timestamp=0.0, heading_rad=0.0, speed_mps=0.3),
            "capture-pass-01",
        )
        self.assertEqual(
            tracker.update(timestamp=2.0, heading_rad=math.pi, speed_mps=0.3),
            "capture-pass-01",
        )

    def test_stop_and_turn_creates_one_return_pass(self):
        tracker = PassTracker("capture", minimum_stop_s=1.5)
        tracker.update(timestamp=0.0, heading_rad=0.0, speed_mps=0.3)
        tracker.update(timestamp=2.0, heading_rad=0.0, speed_mps=0.0)
        tracker.update(timestamp=4.0, heading_rad=math.pi, speed_mps=0.0)
        self.assertEqual(
            tracker.update(timestamp=4.1, heading_rad=math.pi, speed_mps=0.3),
            "capture-pass-02",
        )

    def test_health_helpers_keep_unknown_warning_and_fault_distinct(self):
        self.assertEqual(health_state(None, 1.0, 3.0), "unknown")
        self.assertEqual(health_state(2.0, 1.0, 3.0), "warning")
        self.assertEqual(health_state(4.0, 1.0, 3.0), "fault")
        self.assertEqual(storage_health(20, 10, 5), "ready")
        self.assertEqual(storage_health(8, 10, 5), "warning")
        self.assertEqual(storage_health(4, 10, 5), "fault")

    def test_speed_is_derived_from_pose_when_odom_twist_is_zero(self):
        estimator = PoseSpeedEstimator(window_s=0.6)
        self.assertEqual(estimator.update(timestamp=1.0, x=0.0, y=0.0), 0.0)
        self.assertAlmostEqual(
            estimator.update(timestamp=1.5, x=0.15, y=0.0),
            0.3,
        )
        self.assertAlmostEqual(
            estimator.update(timestamp=2.0, x=0.30, y=0.0),
            0.3,
        )

    def test_speed_history_resets_when_bag_time_jumps_back(self):
        estimator = PoseSpeedEstimator()
        estimator.update(timestamp=10.0, x=0.0, y=0.0)
        estimator.update(timestamp=10.5, x=0.2, y=0.0)
        self.assertEqual(estimator.update(timestamp=2.0, x=5.0, y=5.0), 0.0)


if __name__ == "__main__":
    unittest.main()
