import pathlib
import sys
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "go2_fastlio_patrol"
if str(PACKAGE) not in sys.path:
    sys.path.insert(0, str(PACKAGE))

from go2_fastlio_patrol.safety_core import (  # noqa: E402
    localization_gate,
    pointcloud_xyz_layout,
    runtime_authorization_gate,
    safety_status_payload,
)


def status(**overrides):
    value = {
        "schemaVersion": 1,
        "state": "TRACKING",
        "usable": True,
        "mapVersion": "release-001",
    }
    value.update(overrides)
    return value


class LocalizationSafetyGateTests(unittest.TestCase):
    def test_pointcloud_layout_accepts_organized_rows_with_padding(self):
        offsets, reason = pointcloud_xyz_layout(
            {"x": (0, 7), "y": (4, 7), "z": (8, 7)},
            point_step=16,
            row_step=40,
            width=2,
            height=2,
            data_length=72,
        )
        self.assertEqual(offsets, {"x": 0, "y": 4, "z": 8})
        self.assertEqual(reason, "cloud_layout_valid")

    def test_pointcloud_layout_rejects_truncation_and_unsafe_xyz(self):
        valid_fields = {"x": (0, 7), "y": (4, 7), "z": (8, 7)}
        self.assertEqual(
            pointcloud_xyz_layout(valid_fields, 16, 40, 2, 2, 71),
            (None, "cloud_data_truncated"),
        )
        self.assertEqual(
            pointcloud_xyz_layout(
                {"x": (0, 7), "y": (4, 7), "z": (14, 7)},
                16,
                32,
                2,
                1,
                32,
            ),
            (None, "cloud_xyz_offset_invalid"),
        )
        self.assertEqual(
            pointcloud_xyz_layout(
                {"x": (0, 7), "y": (4, 7)}, 16, 32, 2, 1, 32
            ),
            (None, "cloud_xyz_missing"),
        )

    def test_exact_current_map_tracking_is_usable(self):
        self.assertEqual(
            localization_gate(status(), "release-001", 0.05, 1.0),
            (True, "localization_ready"),
        )

    def test_wrong_map_never_authorizes_motion(self):
        self.assertEqual(
            localization_gate(status(mapVersion="release-002"), "release-001", 0.05, 1.0),
            (False, "localization_map_version_mismatch"),
        )

    def test_degraded_or_stale_localization_stops(self):
        self.assertEqual(
            localization_gate(status(state="DEGRADED", usable=False), "release-001", 0.05, 1.0)[0],
            False,
        )
        self.assertEqual(
            localization_gate(status(), "release-001", 1.01, 1.0),
            (False, "localization_status_timeout"),
        )

    def test_missing_expected_version_fails_closed(self):
        self.assertEqual(
            localization_gate(status(), "", 0.0, 1.0),
            (False, "expected_map_version_missing"),
        )

    def test_runtime_authorization_must_be_true_and_fresh(self):
        self.assertEqual(
            runtime_authorization_gate(True, 0.05, 0.5),
            (True, "runtime_motion_authorized"),
        )
        self.assertEqual(
            runtime_authorization_gate(False, 0.05, 0.5),
            (False, "runtime_motion_not_authorized"),
        )
        self.assertEqual(
            runtime_authorization_gate(True, 0.51, 0.5),
            (False, "runtime_authorization_timeout"),
        )

    def test_read_only_safety_status_reports_real_gate_inputs(self):
        payload = safety_status_payload(
            timestamp=12.5,
            expected_map_version="release-001",
            localization_status=status(),
            localization_ready=True,
            authorization_ready=False,
            command_age=0.05,
            command_timeout=0.5,
            cloud_age=1.2,
            cloud_timeout=1.0,
            obstacle_stop=True,
            obstacle_distance=float("inf"),
            stop_reason="runtime_motion_not_authorized",
            localization_age=0.1,
            localization_timeout=0.2,
            authorization_age=0.3,
            authorization_timeout=0.2,
            obstacle_stop_point_count=14,
            obstacle_roi_point_count=20,
            lateral_stop_point_count=3,
            lateral_obstacle_distance=0.42,
            left_corridor_point_count=30,
            right_corridor_point_count=4,
            left_corridor_nearest_x=0.8,
            right_corridor_nearest_x=1.7,
        )

        self.assertEqual(payload["schema"], "go2.safety_status.v1")
        self.assertTrue(payload["exactMap"])
        self.assertTrue(payload["localizationUsable"])
        self.assertFalse(payload["authorized"])
        self.assertFalse(payload["cloudFresh"])
        self.assertEqual(payload["cloudValidityReason"], "cloud_unknown")
        self.assertEqual(payload["cloudValidPointCount"], 0)
        self.assertTrue(payload["obstacleDetected"])
        self.assertIsNone(payload["obstacleDistanceM"])
        self.assertEqual(payload["commandAgeS"], 0.05)
        self.assertEqual(payload["cloudAgeS"], 1.2)
        self.assertEqual(payload["localizationAgeS"], 0.1)
        self.assertEqual(payload["authorizationAgeS"], 0.3)
        self.assertEqual(payload["obstacleStopPointCount"], 14)
        self.assertEqual(payload["obstacleRoiPointCount"], 20)
        self.assertEqual(payload["lateralStopPointCount"], 3)
        self.assertEqual(payload["lateralObstacleDistanceM"], 0.42)
        self.assertEqual(payload["leftCorridorPointCount"], 30)
        self.assertEqual(payload["rightCorridorPointCount"], 4)
        self.assertEqual(payload["leftCorridorNearestXM"], 0.8)
        self.assertEqual(payload["rightCorridorNearestXM"], 1.7)


if __name__ == "__main__":
    unittest.main()
