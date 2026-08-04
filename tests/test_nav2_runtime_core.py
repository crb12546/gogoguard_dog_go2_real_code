import json
import hashlib
import math
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
for package in (ROOT / "src" / "go2_site_ops", ROOT / "src" / "go2_nav2_runtime"):
    if str(package) not in sys.path:
        sys.path.insert(0, str(package))

from go2_nav2_runtime.runtime_core import (  # noqa: E402
    FastLioHealthTracker,
    RouteError,
    RuntimeArtifactGuard,
    evaluate_readiness,
    evaluate_robot_motion_state,
    evaluate_runtime_gate,
    load_candidate_runtime_bundle,
    load_runtime_bundle,
    load_route,
    operator_message_for_reason,
    requested_runtime_identity_reason,
    sample_route,
)
from tests.release_calibration_fixture import (  # noqa: E402
    write_release_calibration_bundle,
)


class Nav2RuntimeCoreTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.route_file = Path(self.temporary.name) / "route.json"
        self.route_file.write_text(
            json.dumps(
                {
                    "schema": "go2.route.v1",
                    "routeId": "main-route",
                    "frame": "map",
                    "waypoints": [
                        {"x": 0.0, "y": 0.0, "yaw": math.radians(170)},
                        {"x": 1.0, "y": 0.0, "yaw": math.radians(-170)},
                    ],
                }
            )
        )
        self.route = load_route(self.route_file)
        self.status = {
            "schemaVersion": 1,
            "state": "TRACKING",
            "usable": True,
            "mapVersion": "release-001",
        }

    def tearDown(self):
        self.temporary.cleanup()

    def readiness(self, **overrides):
        values = {
            "expected_version": "release-001",
            "localization_status": self.status,
            "localization_age_s": 0.05,
            "localization_timeout_s": 1.0,
            "pose_xy_yaw": (0.2, 0.1, 0.0),
            "pose_frame": "map",
            "pose_age_s": 0.05,
            "pose_timeout_s": 1.0,
            "route": self.route,
            "start_max_distance_m": 2.0,
            "start_max_yaw_deg": 180.0,
            "action_server_ready": True,
        }
        values.update(overrides)
        return evaluate_readiness(**values)

    @staticmethod
    def yaw_quaternion(yaw_deg):
        half = math.radians(yaw_deg) * 0.5
        return (0.0, 0.0, math.sin(half), math.cos(half))

    def feed_fastlio(self, tracker, samples):
        tracker.set_stationary(True)
        for received_at, x, yaw_deg in samples:
            tracker.update_odom(
                received_at=received_at,
                sensor_stamp_s=100.0 + received_at,
                position=(x, 0.0, 0.0),
                quaternion_xyzw=self.yaw_quaternion(yaw_deg),
            )

    def test_fastlio_latches_only_after_stable_stationary_window(self):
        tracker = FastLioHealthTracker()
        self.feed_fastlio(
            tracker,
            [
                (index * 0.1, 0.03 * index / 61.0, 0.8 * index / 61.0)
                for index in range(62)
            ],
        )
        result = tracker.assess(now=6.1)
        self.assertTrue(result.ready)
        self.assertEqual(result.reason, "OK")
        self.assertGreaterEqual(result.window_s, 5.0)
        self.assertLessEqual(result.translation_excursion_m, 0.05)
        self.assertLessEqual(result.rotation_excursion_deg, 1.0)

    def test_fastlio_fresh_but_drifting_odometry_fails_closed(self):
        tracker = FastLioHealthTracker()
        self.feed_fastlio(
            tracker,
            [
                (index * 0.1, 0.02 * index / 61.0, 3.0 * index / 61.0)
                for index in range(62)
            ],
        )
        result = tracker.assess(now=6.1)
        self.assertFalse(result.ready)
        self.assertEqual(result.reason, "FASTLIO_STATIONARY_DRIFT")
        self.assertGreater(result.rotation_excursion_deg, 1.0)

    def test_fastlio_settling_is_background_state_not_start_wait(self):
        tracker = FastLioHealthTracker()
        self.feed_fastlio(
            tracker,
            [(index * 0.1, 0.0, 0.0) for index in range(31)],
        )
        result = tracker.assess(now=3.0)
        self.assertFalse(result.ready)
        self.assertEqual(result.reason, "FASTLIO_SETTLING")

    def test_fastlio_movement_keeps_latch_but_gap_or_reset_revokes_it(self):
        tracker = FastLioHealthTracker()
        stable = [(index * 0.1, 0.0, 0.0) for index in range(62)]
        self.feed_fastlio(tracker, stable)
        self.assertTrue(tracker.assess(now=6.1).ready)

        tracker.set_stationary(False)
        tracker.update_odom(
            received_at=6.2,
            sensor_stamp_s=106.2,
            position=(0.1, 0.0, 0.0),
            quaternion_xyzw=self.yaw_quaternion(0.0),
        )
        self.assertTrue(tracker.assess(now=6.2).ready)

        tracker.update_odom(
            received_at=7.0,
            sensor_stamp_s=107.0,
            position=(0.2, 0.0, 0.0),
            quaternion_xyzw=self.yaw_quaternion(0.0),
        )
        gap = tracker.assess(now=7.0)
        self.assertFalse(gap.ready)
        self.assertEqual(gap.reason, "FASTLIO_FRAME_GAP")

        tracker.update_odom(
            received_at=7.1,
            sensor_stamp_s=106.9,
            position=(0.2, 0.0, 0.0),
            quaternion_xyzw=self.yaw_quaternion(0.0),
        )
        reset = tracker.assess(now=7.1)
        self.assertFalse(reset.ready)
        self.assertEqual(reset.reason, "FASTLIO_TIME_RESET")

    def test_fastlio_stale_odometry_revokes_ready_assessment(self):
        tracker = FastLioHealthTracker()
        self.feed_fastlio(
            tracker,
            [(index * 0.1, 0.0, 0.0) for index in range(62)],
        )
        result = tracker.assess(now=7.0)
        self.assertFalse(result.ready)
        self.assertEqual(result.reason, "FASTLIO_ODOMETRY_STALE")

    def test_fastlio_stationary_jump_revokes_existing_latch_immediately(self):
        tracker = FastLioHealthTracker()
        self.feed_fastlio(
            tracker,
            [(index * 0.1, 0.0, 0.0) for index in range(62)],
        )
        self.assertTrue(tracker.assess(now=6.1).ready)

        tracker.set_stationary(False)
        tracker.update_odom(
            received_at=6.2,
            sensor_stamp_s=106.2,
            position=(0.1, 0.0, 0.0),
            quaternion_xyzw=self.yaw_quaternion(0.0),
        )
        tracker.set_stationary(True)
        tracker.update_odom(
            received_at=6.3,
            sensor_stamp_s=106.3,
            position=(0.1, 0.0, 0.0),
            quaternion_xyzw=self.yaw_quaternion(0.0),
        )
        tracker.update_odom(
            received_at=6.4,
            sensor_stamp_s=106.4,
            position=(0.1, 0.0, 0.0),
            quaternion_xyzw=self.yaw_quaternion(2.0),
        )
        result = tracker.assess(now=6.4)
        self.assertFalse(result.ready)
        self.assertEqual(result.reason, "FASTLIO_STATIONARY_DRIFT")

    def test_route_is_densified_without_crossing_long_yaw_direction(self):
        sampled = sample_route(self.route, 0.2)
        self.assertEqual(self.route.route_id, "main-route")
        self.assertEqual(len(sampled), 6)
        self.assertAlmostEqual(sampled[-1].x, 1.0)
        consecutive = [
            abs(math.atan2(math.sin(b.yaw - a.yaw), math.cos(b.yaw - a.yaw)))
            for a, b in zip(sampled, sampled[1:])
        ]
        self.assertLess(max(consecutive), math.radians(5.0))

    def test_route_rejects_duplicate_points_and_wrong_frame(self):
        payload = json.loads(self.route_file.read_text())
        payload["waypoints"][1]["x"] = 0.001
        self.route_file.write_text(json.dumps(payload))
        with self.assertRaisesRegex(RouteError, "closer than 1cm"):
            load_route(self.route_file)
        payload["frame"] = "odom"
        payload["waypoints"][1]["x"] = 1.0
        self.route_file.write_text(json.dumps(payload))
        with self.assertRaisesRegex(RouteError, "frame must be map"):
            load_route(self.route_file)

    def test_ready_allows_imprecise_human_heading_after_auto_localization(self):
        result = self.readiness()
        self.assertTrue(result.ready)
        self.assertEqual(result.state, "READY")

    def test_start_gate_explains_where_operator_must_move_dog(self):
        result = self.readiness(pose_xy_yaw=(3.0, 0.0, 0.0))
        self.assertFalse(result.ready)
        self.assertEqual(result.state, "POSITIONING")
        self.assertEqual(result.reason, "TOO_FAR_FROM_ROUTE_START")
        self.assertAlmostEqual(result.start_distance_m, 3.0)
        message = operator_message_for_reason(
            result.reason, start_distance_m=result.start_distance_m
        )
        self.assertIn("3.00 米", message)
        self.assertIn("地图高亮的起点区域", message)

    def test_operator_messages_give_actions_without_replacing_reason_codes(self):
        self.assertIn(
            "官方 App",
            operator_message_for_reason("ROBOT_POSTURE_NOT_READY"),
        )
        self.assertIn(
            "无需人工精确对准",
            operator_message_for_reason(
                "START_YAW_OUTSIDE_GATE", start_yaw_error_deg=32.4
            ),
        )
        self.assertIn(
            "原因码 NEW_FAIL_CLOSED_REASON",
            operator_message_for_reason("NEW_FAIL_CLOSED_REASON"),
        )

    def test_start_identity_is_checked_atomically_before_navigation(self):
        self.assertEqual(
            requested_runtime_identity_reason(
                "release-001", "main-route", "release-001", "main-route"
            ),
            "OK",
        )
        self.assertEqual(
            requested_runtime_identity_reason(
                "release-old", "main-route", "release-001", "main-route"
            ),
            "REQUESTED_MAP_VERSION_IS_NOT_ACTIVE",
        )
        self.assertEqual(
            requested_runtime_identity_reason(
                "release-001", "other-route", "release-001", "main-route"
            ),
            "REQUESTED_ROUTE_IS_NOT_ACTIVE",
        )

    def test_wrong_map_or_stale_pose_fails_closed(self):
        wrong = dict(self.status, mapVersion="release-002")
        self.assertEqual(
            self.readiness(localization_status=wrong).reason,
            "LOCALIZATION_MAP_VERSION_MISMATCH",
        )
        self.assertEqual(self.readiness(pose_age_s=1.1).reason, "LOCALIZATION_POSE_STALE")

    def test_motion_gate_does_not_reapply_start_gate_after_dog_moves(self):
        result = evaluate_runtime_gate(
            expected_version="release-001",
            localization_status=self.status,
            localization_age_s=0.05,
            localization_timeout_s=1.0,
            pose_xy_yaw=(100.0, 100.0, 0.0),
            pose_frame="map",
            pose_age_s=0.05,
            pose_timeout_s=1.0,
            action_server_ready=True,
        )
        self.assertTrue(result.ready)

    def test_unitree_posture_gate_accepts_only_motion_capable_modes(self):
        base = {
            "errorCode": 1001,
            "mode": 1,
            "progress": 0.0,
            "vx": 0.0,
            "vy": 0.0,
            "yawSpeed": 0.0,
        }
        for mode in (0, 1, 3):
            result = evaluate_robot_motion_state(
                dict(base, mode=mode),
                age_s=0.05,
                timeout_s=0.5,
                require_stationary=False,
            )
            self.assertTrue(result.ready, mode)
        for mode in (2, 5, 6, 7, 8, 10, 11, 12, 13):
            result = evaluate_robot_motion_state(
                dict(base, mode=mode),
                age_s=0.05,
                timeout_s=0.5,
                require_stationary=False,
            )
            self.assertFalse(result.ready, mode)
            self.assertEqual(result.reason, "ROBOT_POSTURE_NOT_READY")

    def test_start_requires_fresh_error_free_stationary_robot_state(self):
        base = {
            "errorCode": 1001,
            "mode": 1,
            "progress": 0.0,
            "vx": 0.0,
            "vy": 0.0,
            "yawSpeed": 0.0,
        }
        ready = self.readiness(
            require_robot_state=True,
            robot_motion_status=base,
            robot_motion_age_s=0.05,
        )
        self.assertTrue(ready.ready)
        moving = self.readiness(
            require_robot_state=True,
            robot_motion_status=dict(base, vx=0.2),
            robot_motion_age_s=0.05,
        )
        self.assertEqual(moving.reason, "ROBOT_NOT_STATIONARY")
        stale = self.readiness(
            require_robot_state=True,
            robot_motion_status=base,
            robot_motion_age_s=0.6,
        )
        self.assertEqual(stale.reason, "ROBOT_STATE_STALE")
        fault = self.readiness(
            require_robot_state=True,
            robot_motion_status=dict(base, errorCode=7),
            robot_motion_age_s=0.05,
        )
        self.assertEqual(fault.reason, "ROBOT_SPORT_ERROR")

    def test_unactivated_candidate_requires_exact_artifact_hashes(self):
        root = Path(self.temporary.name)
        map_path = root / "candidate.pcd"
        profile_path = root / "runtime_profile.json"
        map_path.write_bytes(b"candidate-pcd")
        profile = {
            "schema": "go2.runtime_profile.v1",
            "localization": {
                "qualityProfileId": "go2-vgicp-orin-v1",
                "initializationZone": {
                    "center": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "radiusM": 4.0,
                    "expectedYawRad": 0.0,
                    "yawToleranceDeg": 60.0,
                }
            },
            "patrol": {
                "loopMode": "once",
                "speedLimitMps": 0.45,
                "startMaxDistanceM": 2.0,
                "startMaxYawDeg": 60.0,
                "pathSampleSpacingM": 0.2,
            },
        }
        profile_path.write_text(json.dumps(profile), encoding="utf-8")
        route_payload = json.loads(self.route_file.read_text(encoding="utf-8"))
        canonical_route = json.dumps(
            route_payload,
            ensure_ascii=False,
            sort_keys=True,
            separators=(",", ":"),
        ).encode("utf-8")
        bundle = load_candidate_runtime_bundle(
            site_id="site-a",
            version_id="candidate-1",
            localization_map_path=map_path,
            route_path=self.route_file,
            runtime_profile_path=profile_path,
            localization_map_hash=hashlib.sha256(map_path.read_bytes()).hexdigest(),
            route_hash=hashlib.sha256(canonical_route).hexdigest(),
            runtime_profile_hash=hashlib.sha256(profile_path.read_bytes()).hexdigest(),
        )
        self.assertEqual(bundle.version_id, "candidate-1")
        self.assertEqual(bundle.initialization_yaw_rad, 0.0)
        self.assertEqual(bundle.initialization_yaw_tolerance_deg, 60.0)
        with self.assertRaisesRegex(Exception, "MISMATCH"):
            load_candidate_runtime_bundle(
                site_id="site-a",
                version_id="candidate-1",
                localization_map_path=map_path,
                route_path=self.route_file,
                runtime_profile_path=profile_path,
                localization_map_hash="0" * 64,
                route_hash=hashlib.sha256(canonical_route).hexdigest(),
                runtime_profile_hash=hashlib.sha256(profile_path.read_bytes()).hexdigest(),
            )

    def test_active_runtime_uses_calibration_sealed_inside_release(self):
        root = Path(self.temporary.name)
        calibration, calibration_path = write_release_calibration_bundle(root)
        map_path = root / "localization.pcd"
        map_path.write_text("fixture", encoding="utf-8")
        profile_path = root / "runtime_profile-active.json"
        profile_path.write_text(
            json.dumps(
                {
                    "schema": "go2.runtime_profile.v1",
                    "localization": {
                        "qualityProfileId": "go2-vgicp-orin-v1",
                        "initializationZone": {
                            "center": {"x": 0.0, "y": 0.0, "z": 0.0},
                            "radiusM": 5.0,
                            "expectedYawRad": 0.0,
                            "yawToleranceDeg": 60.0,
                        }
                    },
                    "patrol": {
                        "loopMode": "once",
                        "speedLimitMps": 0.45,
                        "startMaxDistanceM": 2.0,
                        "startMaxYawDeg": 60.0,
                        "pathSampleSpacingM": 0.2,
                    },
                }
            ),
            encoding="utf-8",
        )
        manifest_hash = "f" * 64
        with mock.patch(
            "go2_nav2_runtime.runtime_core.MapVersionStore"
        ) as store_class:
            store = store_class.return_value
            store.active.return_value = {
                "versionId": "release-001",
                "manifestHash": manifest_hash,
            }
            store.verify.return_value = {
                "purpose": "release",
                "manifestHash": manifest_hash,
                "calibrationHash": calibration.digest,
                "coordinateContractHash": calibration.coordinate_contract.digest,
            }
            artifacts = {
                "route": self.route_file,
                "localization_map": map_path,
                "runtime_profile": profile_path,
                "calibration_bundle": calibration_path,
            }
            store.resolve_artifact.side_effect = (
                lambda _version, name: artifacts[name]
            )

            bundle = load_runtime_bundle(root / "maps", "site-a")

        self.assertEqual(bundle.robot_id, "go2-001")
        self.assertEqual(bundle.sensor_id, "mid360-001")
        self.assertEqual(bundle.calibration_hash, calibration.digest)
        self.assertEqual(bundle.calibration_bundle_path, calibration_path)

    def test_warm_runtime_reuses_verified_map_store_cache(self):
        root = Path(self.temporary.name) / "maps"
        root.mkdir()
        with mock.patch(
            "go2_nav2_runtime.runtime_core.MapVersionStore"
        ) as store_class:
            store = store_class.return_value
            store.root = root.resolve()
            store.active.return_value = None
            with self.assertRaisesRegex(Exception, "NO_ACTIVE_MAP"):
                load_runtime_bundle(root, "site-a", store=store)
            store_class.assert_not_called()
            store.active.assert_called_once_with("site-a")

    def test_candidate_guard_detects_change_without_periodic_rehash(self):
        artifact = Path(self.temporary.name) / "candidate-map.pcd"
        artifact.write_bytes(b"validated-map")
        guard = RuntimeArtifactGuard.capture({"map": artifact})
        self.assertEqual(guard.verify(), (True, "OK"))
        artifact.write_bytes(b"modified-map!")
        valid, reason = guard.verify()
        self.assertFalse(valid)
        self.assertEqual(reason, "MAP_RUNTIME_ARTIFACT_CHANGED")


if __name__ == "__main__":
    unittest.main()
