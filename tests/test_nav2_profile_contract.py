import copy
import sys
import tempfile
import unittest
from pathlib import Path

try:
    import yaml
except ImportError:
    yaml = None


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "go2_nav2_runtime"
SITE_OPS = ROOT / "src" / "go2_site_ops"
for package in (PACKAGE, SITE_OPS):
    if str(package) not in sys.path:
        sys.path.insert(0, str(package))

from go2_nav2_runtime.nav2_profile_contract import (  # noqa: E402
    Nav2ProfileError,
    load_nav2_profile,
    validate_nav2_profile,
)


PROFILE = PACKAGE / "config" / "go2_nav2_patrol.yaml"


@unittest.skipIf(yaml is None, "profile mutation tests require optional PyYAML")
class Nav2ProfileContractTest(unittest.TestCase):
    def mutate(self, callback):
        payload = copy.deepcopy(load_nav2_profile(PROFILE))
        callback(payload)
        temporary = tempfile.NamedTemporaryFile(
            mode="w",
            suffix=".yaml",
            encoding="utf-8",
            delete=False,
        )
        try:
            yaml.safe_dump(payload, temporary, sort_keys=False)
            temporary.close()
            return Path(temporary.name)
        except Exception:
            temporary.close()
            Path(temporary.name).unlink(missing_ok=True)
            raise

    def test_checked_in_humble_profile_is_coherent_and_low_compute(self):
        evidence = validate_nav2_profile(PROFILE)
        self.assertAlmostEqual(evidence["controllerFrequencyHz"], 15.0)
        self.assertAlmostEqual(evidence["predictionTimeS"], 3.7333352)
        self.assertGreaterEqual(
            evidence["predictionDistanceM"], evidence["slowZoneFrontM"]
        )
        self.assertGreaterEqual(
            evidence["inflationClearanceEnvelopeM"], 0.35
        )
        self.assertGreater(
            evidence["effectiveFootprintRadiusM"], evidence["circumscribedRadiusM"]
        )
        self.assertLessEqual(evidence["inflationCostScalingFactor"], 4.0)
        self.assertEqual(evidence["iterationCount"], 1)
        self.assertLessEqual(evidence["rolloutStatesPerSecond"], 1200000)

    def test_humble_controller_period_must_equal_model_dt(self):
        path = self.mutate(
            lambda payload: payload["controller_server"]["ros__parameters"].__setitem__(
                "controller_frequency", 25.0
            )
        )
        try:
            with self.assertRaisesRegex(Nav2ProfileError, "period to equal model_dt"):
                validate_nav2_profile(path)
        finally:
            path.unlink()

    def test_prediction_horizon_must_reach_one_metre_intervention_zone(self):
        path = self.mutate(
            lambda payload: payload["controller_server"]["ros__parameters"][
                "FollowPath"
            ].__setitem__("time_steps", 20)
        )
        try:
            with self.assertRaisesRegex(Nav2ProfileError, "prediction horizon"):
                validate_nav2_profile(path)
        finally:
            path.unlink()

    def test_profile_rejects_newer_min_points_spelling_on_humble(self):
        def change(payload):
            zone = payload["collision_monitor"]["ros__parameters"]["StopZone"]
            zone["min_points"] = zone.pop("max_points")

        path = self.mutate(change)
        try:
            with self.assertRaisesRegex(Nav2ProfileError, "non-Humble min_points"):
                validate_nav2_profile(path)
        finally:
            path.unlink()

    def test_humble_point_threshold_cannot_ignore_thin_obstacles(self):
        path = self.mutate(
            lambda payload: payload["collision_monitor"]["ros__parameters"][
                "StopZone"
            ].__setitem__("max_points", 10)
        )
        try:
            with self.assertRaisesRegex(Nav2ProfileError, "four in-zone points"):
                validate_nav2_profile(path)
        finally:
            path.unlink()

    def test_rollout_work_cannot_hide_behind_individually_valid_limits(self):
        def change(payload):
            follow = payload["controller_server"]["ros__parameters"]["FollowPath"]
            follow["iteration_count"] = 2

        path = self.mutate(change)
        try:
            with self.assertRaisesRegex(Nav2ProfileError, "rollout work"):
                validate_nav2_profile(path)
        finally:
            path.unlink()

    def test_inflation_must_cover_padded_footprint_and_clearance_envelope(self):
        path = self.mutate(
            lambda payload: payload["local_costmap"]["local_costmap"][
                "ros__parameters"
            ]["inflation_layer"].__setitem__("inflation_radius", 0.20)
        )
        try:
            with self.assertRaisesRegex(Nav2ProfileError, "plus 0.35m clearance"):
                validate_nav2_profile(path)
        finally:
            path.unlink()

    def test_inflation_cost_cannot_decay_before_a_smooth_bypass(self):
        path = self.mutate(
            lambda payload: payload["local_costmap"]["local_costmap"][
                "ros__parameters"
            ]["inflation_layer"].__setitem__("cost_scaling_factor", 6.0)
        )
        try:
            with self.assertRaisesRegex(Nav2ProfileError, "decays too sharply"):
                validate_nav2_profile(path)
        finally:
            path.unlink()

    def test_fixed_route_yaw_cannot_be_ignored(self):
        path = self.mutate(
            lambda payload: payload["controller_server"]["ros__parameters"][
                "FollowPath"
            ]["PathAlignCritic"].__setitem__("use_path_orientations", False)
        )
        try:
            with self.assertRaisesRegex(Nav2ProfileError, "fixed route yaw"):
                validate_nav2_profile(path)
        finally:
            path.unlink()

    def test_mppi_cannot_authorize_reverse_driving(self):
        path = self.mutate(
            lambda payload: payload["controller_server"]["ros__parameters"][
                "FollowPath"
            ].__setitem__("vx_min", -0.1)
        )
        try:
            with self.assertRaisesRegex(Nav2ProfileError, "reverse driving"):
                validate_nav2_profile(path)
        finally:
            path.unlink()

    def test_velocity_smoother_cannot_restore_reverse_driving(self):
        path = self.mutate(
            lambda payload: payload["velocity_smoother"]["ros__parameters"].__setitem__(
                "min_velocity", [-0.1, -0.1, -0.45]
            )
        )
        try:
            with self.assertRaisesRegex(Nav2ProfileError, "smoother.*reverse driving"):
                validate_nav2_profile(path)
        finally:
            path.unlink()

    def test_calibrated_body_cloud_and_command_topics_are_not_optional(self):
        path = self.mutate(
            lambda payload: payload["collision_monitor"]["ros__parameters"].__setitem__(
                "cmd_vel_out_topic", "/cmd_vel"
            )
        )
        try:
            with self.assertRaisesRegex(Nav2ProfileError, "motion chain"):
                validate_nav2_profile(path)
        finally:
            path.unlink()


if __name__ == "__main__":
    unittest.main()
