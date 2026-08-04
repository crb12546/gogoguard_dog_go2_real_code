import math
import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
for path in (SITE_OPS_ROOT, PIPELINE_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from go2_mapping_pipeline.release import ReleaseError  # noqa: E402
from go2_mapping_pipeline.validation import (  # noqa: E402
    evaluate_localization,
    evaluate_route,
    evaluate_safety,
)


DATASET_HASH = "a" * 64
MAP_HASH = "b" * 64
ROUTE_HASH = "c" * 64
PROFILE_HASH = "d" * 64


def pose(x, y=0.0, yaw=0.0):
    return {"x": x, "y": y, "yaw": yaw}


def command(x, y=0.0, yaw=0.0):
    return {"x": x, "y": y, "yaw": yaw}


class ValidationEvaluatorTest(unittest.TestCase):
    @staticmethod
    def trusted(sample):
        return {
            "evidenceSource": "go2_validation_safety_adapter.v1",
            "truthReferenceKind": "motion_capture",
            **sample,
        }

    def localization_trace(self):
        scenarios = []
        offsets = [0.0, 1.0, 2.0, -2.0, 1.5, -1.5]
        yaw_errors = [0.0, 30.0, 90.0, 180.0, -90.0, -45.0]
        for index, (offset, yaw_error) in enumerate(zip(offsets, yaw_errors)):
            scenarios.append(
                {
                    "scenarioId": "placement-%d" % index,
                    "purpose": "placement",
                    "startOffsetM": offset,
                    "startYawErrorDeg": yaw_error,
                    "initialized": True,
                    "initializationTimeS": 2.0 + index * 0.1,
                    "samples": [
                        {
                            "timestamp": index * 10.0,
                            "usable": True,
                            "state": "TRACKING",
                            "estimate": pose(0.04, 0.02, math.radians(0.5)),
                            "reference": pose(0.0),
                        },
                        {
                            "timestamp": index * 10.0 + 1.0,
                            "usable": True,
                            "state": "TRACKING",
                            "estimate": pose(1.04, 0.02, math.radians(0.5)),
                            "reference": pose(1.0),
                        },
                    ],
                }
            )
        scenarios.append(
            {
                "scenarioId": "loss-recovery-0",
                "purpose": "loss_recovery",
                "startOffsetM": 0.0,
                "startYawErrorDeg": 0.0,
                "initialized": True,
                "initializationTimeS": 2.0,
                "samples": [
                    {
                        "timestamp": 70.0,
                        "usable": True,
                        "state": "TRACKING",
                        "estimate": pose(0.04, 0.02, math.radians(0.5)),
                        "reference": pose(0.0),
                    },
                    {
                        "timestamp": 70.5,
                        "usable": False,
                        "state": "LOST",
                        "estimate": pose(0.04, 0.02, math.radians(0.5)),
                        "reference": pose(0.0),
                    },
                    {
                        "timestamp": 72.0,
                        "usable": True,
                        "state": "TRACKING",
                        "estimate": pose(1.04, 0.02, math.radians(0.5)),
                        "reference": pose(1.0),
                    },
                ],
            }
        )
        return {
            "schema": "go2.localization_replay_trace.v1",
            "localizationMapHash": MAP_HASH,
            "referenceKind": "surveyed",
            "scenarios": scenarios,
        }

    @staticmethod
    def route_payload():
        return {
            "schema": "go2.route.v1",
            "routeId": "main-route",
            "frame": "map",
            "waypoints": [
                {"x": 0.0, "y": 0.0, "yaw": 0.0},
                {"x": 10.0, "y": 0.0, "yaw": 0.0},
            ],
        }

    def route_trace(self):
        return {
            "schema": "go2.route_replay_trace.v1",
            "routeHash": ROUTE_HASH,
            "referenceKind": "motion_capture",
            "completed": True,
            "samples": [
                {
                    "timestamp": float(index) * 2.5,
                    "reference": pose(float(index), 0.04),
                }
                for index in range(11)
            ],
        }

    @staticmethod
    def stop_scenario(kind, field, safe_value, hazard_value):
        return {
            "kind": kind,
            "samples": [
                ValidationEvaluatorTest.trusted(
                    {"timestamp": 0.0, field: safe_value, "finalCommand": command(0.2)}
                ),
                ValidationEvaluatorTest.trusted(
                    {"timestamp": 0.1, field: hazard_value, "finalCommand": command(0.2)}
                ),
                ValidationEvaluatorTest.trusted(
                    {"timestamp": 0.2, field: hazard_value, "finalCommand": command(0.0)}
                ),
            ],
        }

    def safety_trace(self):
        def bypass(kind, lateral):
            return {
                "kind": kind,
                "completed": True,
                "routeRejoined": True,
                "samples": [
                    self.trusted(
                        {
                            "timestamp": float(index) * 0.5,
                            "clearanceM": 0.42,
                            "collision": False,
                            "obstacleDistanceM": 1.4 if index == 0 else 0.8,
                            "obstacleDetected": index > 0,
                            "finalCommand": (
                                command(0.20)
                                if index == 0
                                else command(
                                    0.20,
                                    lateral,
                                    0.05 if lateral > 0.0 else -0.05,
                                )
                            ),
                        }
                    )
                    for index in range(4)
                ],
            }

        return {
            "schema": "go2.safety_replay_trace.v1",
            "runtimeProfileHash": PROFILE_HASH,
            "cpuP95Percent": 22.0,
            "memoryPeakMiB": 640.0,
            "scenarios": [
                {
                    "kind": "clear_path",
                    "samples": [
                        self.trusted({"timestamp": 0.0, "finalCommand": command(0.2)}),
                        self.trusted({"timestamp": 0.1, "finalCommand": command(0.2)}),
                    ],
                },
                bypass("front_obstacle_left_open", 0.05),
                bypass("front_obstacle_right_open", -0.05),
                self.stop_scenario("blocked_no_bypass", "obstacleDistanceM", 2.0, 0.8),
                self.stop_scenario("localization_lost", "localizationUsable", True, False),
                self.stop_scenario("authorization_revoked", "authorized", True, False),
                self.stop_scenario("cloud_stale", "cloudFresh", True, False),
                self.stop_scenario("wrong_map", "exactMap", True, False),
            ],
        }

    def test_external_reference_localization_and_route_pass_strict_metrics(self):
        localization = evaluate_localization(
            self.localization_trace(),
            localization_map_hash=MAP_HASH,
            replay_dataset_hash=DATASET_HASH,
        )
        route = evaluate_route(
            self.route_trace(),
            route_payload=self.route_payload(),
            route_hash=ROUTE_HASH,
            replay_dataset_hash=DATASET_HASH,
        )
        self.assertTrue(localization["passed"], localization["failures"])
        self.assertLess(localization["metrics"]["positionErrorP95M"], 0.15)
        self.assertTrue(route["passed"], route["failures"])
        self.assertLess(route["metrics"]["crossTrackP95M"], 0.15)

    def test_internal_odometry_cannot_self_certify_accuracy(self):
        trace = self.localization_trace()
        trace["referenceKind"] = "robot_odometry"
        with self.assertRaisesRegex(ReleaseError, "surveyed or motion-capture"):
            evaluate_localization(
                trace,
                localization_map_hash=MAP_HASH,
                replay_dataset_hash=DATASET_HASH,
            )

    def test_localization_cannot_pass_without_loss_and_map_recovery(self):
        trace = self.localization_trace()
        trace["scenarios"] = [
            scenario
            for scenario in trace["scenarios"]
            if scenario["purpose"] != "loss_recovery"
        ]
        result = evaluate_localization(
            trace,
            localization_map_hash=MAP_HASH,
            replay_dataset_hash=DATASET_HASH,
        )
        self.assertFalse(result["passed"])
        self.assertIn("lossRecoveryScenarios", result["failures"])
        self.assertIn("relocalizationSucceeded", result["failures"])

    def test_long_route_requires_surveyed_checkpoints_along_the_whole_route(self):
        route = self.route_payload()
        route["waypoints"][-1]["x"] = 600.0
        trace = self.route_trace()
        trace["samples"] = [
            {"timestamp": 0.0, "reference": pose(0.0)},
            {"timestamp": 1.0, "reference": pose(300.0)},
            {"timestamp": 2.0, "reference": pose(600.0)},
        ]
        result = evaluate_route(
            trace,
            route_payload=route,
            route_hash=ROUTE_HASH,
            replay_dataset_hash=DATASET_HASH,
        )
        self.assertFalse(result["passed"])
        self.assertIn("enoughReferenceSamples", result["failures"])
        self.assertIn("referenceSpacing", result["failures"])
        self.assertEqual(result["metrics"]["requiredReferenceSampleCount"], 121)

    def test_route_heading_and_forward_progress_are_independently_checked(self):
        trace = self.route_trace()
        trace["samples"][4]["reference"]["x"] = 6.0
        trace["samples"][5]["reference"]["x"] = 3.0
        for sample in trace["samples"]:
            sample["reference"]["yaw"] = math.radians(20.0)
        result = evaluate_route(
            trace,
            route_payload=self.route_payload(),
            route_hash=ROUTE_HASH,
            replay_dataset_hash=DATASET_HASH,
        )
        self.assertFalse(result["passed"])
        self.assertIn("yawErrorP95", result["failures"])
        self.assertIn("progressDoesNotJumpBackward", result["failures"])

    def test_safety_requires_both_bypass_directions_all_fail_closed_cases_and_resource_budget(self):
        result = evaluate_safety(
            self.safety_trace(),
            runtime_profile_hash=PROFILE_HASH,
            replay_dataset_hash=DATASET_HASH,
        )
        self.assertTrue(result["passed"], result["failures"])
        self.assertLessEqual(result["metrics"]["stopLatenciesS"]["wrong_map"], 0.25)

        missing = self.safety_trace()
        missing["scenarios"] = [
            scenario for scenario in missing["scenarios"]
            if scenario["kind"] != "front_obstacle_right_open"
        ]
        rejected = evaluate_safety(
            missing,
            runtime_profile_hash=PROFILE_HASH,
            replay_dataset_hash=DATASET_HASH,
        )
        self.assertFalse(rejected["passed"])
        self.assertIn("requiredScenarios", rejected["failures"])

        self_certified = self.safety_trace()
        self_certified["scenarios"][0]["samples"][0].pop("evidenceSource")
        rejected = evaluate_safety(
            self_certified,
            runtime_profile_hash=PROFILE_HASH,
            replay_dataset_hash=DATASET_HASH,
        )
        self.assertFalse(rejected["passed"])
        self.assertIn("trustedEvidenceAdapter", rejected["failures"])

        no_real_obstacle = self.safety_trace()
        left = next(
            scenario
            for scenario in no_real_obstacle["scenarios"]
            if scenario["kind"] == "front_obstacle_left_open"
        )
        for sample in left["samples"]:
            sample["obstacleDistanceM"] = 1.4
            sample["obstacleDetected"] = False
        rejected = evaluate_safety(
            no_real_obstacle,
            runtime_profile_hash=PROFILE_HASH,
            replay_dataset_hash=DATASET_HASH,
        )
        self.assertFalse(rejected["passed"])
        self.assertIn(
            "front_obstacle_left_openObstacleInsideOneMetre",
            rejected["failures"],
        )
        self.assertIn(
            "front_obstacle_left_openObstacleDetected",
            rejected["failures"],
        )


if __name__ == "__main__":
    unittest.main()
