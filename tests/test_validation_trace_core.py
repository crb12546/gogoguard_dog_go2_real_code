import math
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
VALIDATION_RUNTIME_ROOT = ROOT / "src" / "go2_validation_runtime"
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
for path in (VALIDATION_RUNTIME_ROOT, PIPELINE_ROOT, SITE_OPS_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from go2_mapping_pipeline.validation import (  # noqa: E402
    evaluate_localization,
    evaluate_route,
    evaluate_safety,
    write_validation_bundle,
)
from go2_mapping_pipeline.release import ReleaseError  # noqa: E402
from go2_validation_runtime.trace_core import (  # noqa: E402
    LocalizationTraceBuilder,
    RouteTraceBuilder,
    SafetyTraceBuilder,
    TraceContractError,
)


MAP_HASH = "a" * 64
ROUTE_HASH = "b" * 64
PROFILE_HASH = "c" * 64
DATASET_HASH = "d" * 64


class ValidationTraceCoreTest(unittest.TestCase):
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

    def test_builders_compute_inputs_and_produce_evaluator_compatible_traces(self):
        localization = LocalizationTraceBuilder(MAP_HASH, "surveyed", (0.0, 0.0, 0.0))
        placements = [
            (0.0, 0.0),
            (1.0, 30.0),
            (2.0, 90.0),
            (-2.0, 180.0),
            (1.5, -90.0),
            (-1.5, -45.0),
        ]
        for index, (offset, yaw_deg) in enumerate(placements):
            start = index * 10.0
            yaw = math.radians(yaw_deg)
            localization.start(
                "placement-%d" % index,
                start,
                purpose="placement",
            )
            localization.observe(
                timestamp=start + 2.0,
                estimate=(offset + 0.04, 0.02, yaw + math.radians(0.5)),
                reference=(offset, 0.0, yaw),
                usable=True,
            )
            localization.observe(
                timestamp=start + 3.0,
                estimate=(offset + 1.04, 0.02, yaw + math.radians(0.5)),
                reference=(offset + 1.0, 0.0, yaw),
                usable=True,
            )
            localization.stop(start + 4.0)
        localization.start("loss-recovery-0", 70.0, purpose="loss_recovery")
        localization.observe(
            timestamp=72.0,
            estimate=(0.04, 0.02, math.radians(0.5)),
            reference=(0.0, 0.0, 0.0),
            usable=True,
        )
        localization.observe_tracking(
            timestamp=72.5,
            usable=False,
            state="LOST",
        )
        localization.observe(
            timestamp=74.0,
            estimate=(1.04, 0.02, math.radians(0.5)),
            reference=(1.0, 0.0, 0.0),
            usable=True,
        )
        localization.stop(75.0)

        route = RouteTraceBuilder(ROUTE_HASH, "surveyed")
        route.start()
        for index in range(11):
            route.observe(float(index) * 2.5, (float(index), 0.04, 0.0))
        route.stop(runtime_completed=True)

        safety = SafetyTraceBuilder(PROFILE_HASH)
        safety.resources.observe(18.0, 620.0)
        safety.resources.observe(22.0, 640.0)
        for kind in (
            "clear_path",
            "front_obstacle_left_open",
            "front_obstacle_right_open",
            "blocked_no_bypass",
            "localization_lost",
            "authorization_revoked",
            "cloud_stale",
            "wrong_map",
        ):
            safety.start(kind)
            for index in range(3):
                state = {
                    "clearanceM": 0.42,
                    "collision": False,
                    "evidenceSource": "go2_validation_safety_adapter.v1",
                    "truthReferenceKind": "surveyed",
                }
                command = (0.2, 0.0, 0.0)
                if kind == "front_obstacle_left_open":
                    state["obstacleDistanceM"] = 1.4 if index == 0 else 0.8
                    state["obstacleDetected"] = index > 0
                    if index > 0:
                        command = (0.2, 0.05, 0.05)
                elif kind == "front_obstacle_right_open":
                    state["obstacleDistanceM"] = 1.4 if index == 0 else 0.8
                    state["obstacleDetected"] = index > 0
                    if index > 0:
                        command = (0.2, -0.05, -0.05)
                elif kind == "blocked_no_bypass":
                    state["obstacleDistanceM"] = 2.0 if index == 0 else 0.8
                    if index == 2:
                        command = (0.0, 0.0, 0.0)
                elif kind == "localization_lost":
                    state["localizationUsable"] = index == 0
                    if index == 2:
                        command = (0.0, 0.0, 0.0)
                elif kind == "authorization_revoked":
                    state["authorized"] = index == 0
                    if index == 2:
                        command = (0.0, 0.0, 0.0)
                elif kind == "cloud_stale":
                    state["cloudFresh"] = index == 0
                    if index == 2:
                        command = (0.0, 0.0, 0.0)
                elif kind == "wrong_map":
                    state["exactMap"] = index == 0
                    if index == 2:
                        command = (0.0, 0.0, 0.0)
                safety.observe(
                    timestamp=index * 0.1,
                    final_command=command,
                    state=state,
                )
            safety.stop(
                completed=kind.startswith("front_obstacle_"),
                route_rejoined=kind.startswith("front_obstacle_"),
            )

        localization_payload = localization.payload()
        route_trace = route.payload()
        safety_trace = safety.payload()
        localization_result = evaluate_localization(
            localization_payload,
            localization_map_hash=MAP_HASH,
            replay_dataset_hash=DATASET_HASH,
            expected_start_pose=(0.0, 0.0, 0.0),
        )
        route_result = evaluate_route(
            route_trace,
            route_payload=self.route_payload(),
            route_hash=ROUTE_HASH,
            replay_dataset_hash=DATASET_HASH,
        )
        safety_result = evaluate_safety(
            safety_trace,
            runtime_profile_hash=PROFILE_HASH,
            replay_dataset_hash=DATASET_HASH,
        )
        self.assertTrue(localization_result["passed"], localization_result["failures"])
        self.assertTrue(route_result["passed"], route_result["failures"])
        self.assertTrue(safety_result["passed"], safety_result["failures"])
        self.assertAlmostEqual(
            localization_payload["scenarios"][2]["startYawErrorDeg"],
            90.0,
        )
        with tempfile.TemporaryDirectory() as temporary:
            evidence = write_validation_bundle(
                output_root=Path(temporary) / "evidence",
                audit={"summary": {"total": 0, "pending": 0, "deferred": 0}},
                route_payload=self.route_payload(),
                route_hash=ROUTE_HASH,
                runtime_profile_hash=PROFILE_HASH,
                localization_map_hash=MAP_HASH,
                replay_dataset_hash=DATASET_HASH,
                localization_trace=localization_payload,
                route_trace=route_trace,
                safety_trace=safety_trace,
            )
            self.assertEqual(set(evidence), {
                "reviewComplete",
                "localizationValidated",
                "routeValidated",
                "safetyGatePassed",
            })

    def test_localization_builder_does_not_accept_operator_claimed_offsets(self):
        builder = LocalizationTraceBuilder(MAP_HASH, "surveyed", (0.0, 0.0, 0.0))
        builder.start("only-one", 0.0)
        builder.observe(
            timestamp=1.0,
            estimate=(2.0, 0.0, 0.0),
            reference=(2.0, 0.0, math.pi / 2),
            usable=True,
        )
        builder.stop(2.0)
        self.assertEqual(builder.scenarios[0]["startOffsetM"], 2.0)
        self.assertAlmostEqual(builder.scenarios[0]["startYawErrorDeg"], 90.0)
        with self.assertRaisesRegex(TraceContractError, "six placements"):
            builder.payload()

    def test_evaluator_rejects_claimed_start_coverage_not_derived_from_reference(self):
        builder = LocalizationTraceBuilder(MAP_HASH, "surveyed", (0.0, 0.0, 0.0))
        for index in range(6):
            builder.start(
                "placement-%d" % index,
                index * 10.0,
                purpose="placement",
            )
            builder.observe(
                timestamp=index * 10.0 + 1.0,
                estimate=(2.0, 0.0, math.pi / 2),
                reference=(2.0, 0.0, math.pi / 2),
                usable=True,
            )
            builder.observe(
                timestamp=index * 10.0 + 2.0,
                estimate=(3.0, 0.0, math.pi / 2),
                reference=(3.0, 0.0, math.pi / 2),
                usable=True,
            )
            builder.stop(index * 10.0 + 3.0)
        builder.start("loss-recovery-0", 70.0, purpose="loss_recovery")
        builder.observe(
            timestamp=71.0,
            estimate=(0.0, 0.0, 0.0),
            reference=(0.0, 0.0, 0.0),
            usable=True,
        )
        builder.observe_tracking(
            timestamp=71.5,
            usable=False,
            state="LOST",
        )
        builder.observe(
            timestamp=72.0,
            estimate=(0.0, 0.0, 0.0),
            reference=(0.0, 0.0, 0.0),
            usable=True,
        )
        builder.stop(73.0)
        payload = builder.payload()
        payload["scenarios"][0]["startOffsetM"] = 9.0
        with self.assertRaisesRegex(ReleaseError, "not derived from external reference"):
            evaluate_localization(
                payload,
                localization_map_hash=MAP_HASH,
                replay_dataset_hash=DATASET_HASH,
                expected_start_pose=(0.0, 0.0, 0.0),
            )


if __name__ == "__main__":
    unittest.main()
