import pathlib
import sys
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "go2_validation_runtime"
if str(PACKAGE) not in sys.path:
    sys.path.insert(0, str(PACKAGE))

from go2_validation_runtime.scenario_core import (  # noqa: E402
    SAFETY_ADAPTER_ID,
    ScenarioContractError,
    derive_safety_completion,
    merge_safety_evidence,
)


def status(**overrides):
    value = {
        "schema": "go2.safety_status.v1",
        "expectedMapVersion": "release-001",
        "localizationUsable": True,
        "authorized": True,
        "cloudFresh": True,
        "exactMap": True,
        "obstacleDetected": False,
        "stopReason": "normal",
    }
    value.update(overrides)
    return value


def truth(kind, **overrides):
    value = {
        "schema": "go2.safety_truth.v1",
        "scenarioKind": kind,
        "referenceKind": "motion_capture",
    }
    value.update(overrides)
    return value


class ValidationScenarioCoreTest(unittest.TestCase):
    def test_gate_booleans_can_only_come_from_real_safety_status(self):
        external = truth(
            "authorization_revoked",
            authorized=True,
            cloudFresh=True,
            exactMap=True,
        )
        merged = merge_safety_evidence(
            scenario_kind="authorization_revoked",
            expected_map_version="release-001",
            safety_status=status(authorized=False, stopReason="runtime_motion_not_authorized"),
            external_truth=external,
        )

        self.assertEqual(merged["evidenceSource"], SAFETY_ADAPTER_ID)
        self.assertFalse(merged["authorized"])
        self.assertEqual(merged["stopReason"], "runtime_motion_not_authorized")

    def test_bypass_requires_external_clearance_collision_and_obstacle_distance(self):
        with self.assertRaisesRegex(ScenarioContractError, "clearanceM"):
            merge_safety_evidence(
                scenario_kind="front_obstacle_left_open",
                expected_map_version="release-001",
                safety_status=status(),
                external_truth=truth("front_obstacle_left_open"),
            )
        merged = merge_safety_evidence(
            scenario_kind="front_obstacle_left_open",
            expected_map_version="release-001",
            safety_status=status(),
            external_truth=truth(
                "front_obstacle_left_open",
                clearanceM=0.62,
                collision=False,
                obstacleDistanceM=0.8,
                courseCompleted=True,
                routeRejoined=True,
            ),
        )
        self.assertEqual(merged["clearanceM"], 0.62)
        self.assertFalse(merged["collision"])
        self.assertEqual(
            derive_safety_completion(
                "front_obstacle_left_open",
                [
                    dict(merged, courseCompleted=False, routeRejoined=False),
                    merged,
                ],
            ),
            (True, True),
        )

    def test_control_claims_cannot_replace_external_completion_samples(self):
        self.assertEqual(
            derive_safety_completion(
                "front_obstacle_right_open",
                [{"completed": True, "routeRejoined": True}],
            ),
            (False, False),
        )

    def test_wrong_map_and_self_declared_reference_are_rejected(self):
        with self.assertRaisesRegex(ScenarioContractError, "different map"):
            merge_safety_evidence(
                scenario_kind="clear_path",
                expected_map_version="release-001",
                safety_status=status(expectedMapVersion="release-002"),
                external_truth=truth("clear_path"),
            )
        with self.assertRaisesRegex(ScenarioContractError, "surveyed or motion_capture"):
            merge_safety_evidence(
                scenario_kind="clear_path",
                expected_map_version="release-001",
                safety_status=status(),
                external_truth=truth("clear_path", referenceKind="internal_odometry"),
            )


if __name__ == "__main__":
    unittest.main()
