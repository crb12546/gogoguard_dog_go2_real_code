import copy
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "go2_validation_runtime"
if str(PACKAGE) not in sys.path:
    sys.path.insert(0, str(PACKAGE))

from go2_validation_runtime.candidate_static_smoke_core import (  # noqa: E402
    REQUIRED_NODES,
    REQUIRED_SERVICES,
    REQUIRED_TOPICS,
    deterministic_points,
    evaluate_observation,
    prepare_candidate,
    verify_manifest,
)


class CandidateStaticSmokeContractTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name) / "candidate"
        prepare_candidate(self.root)
        self.manifest = verify_manifest(self.root / "manifest.json")

    def tearDown(self):
        for path in self.root.glob("*"):
            path.chmod(0o600)
        self.temporary.cleanup()

    def passing_observation(self):
        version = self.manifest["versionId"]
        binding = self.manifest["bindings"]["runtimeBinding"]
        runtime = {
            "schema": "go2.runtime_status.v1",
            "runtimeInstanceId": "a" * 32,
            "mapVersion": version,
            "manifestHash": binding,
            "motionAuthorized": False,
        }
        return {
            "nodeNames": sorted(REQUIRED_NODES),
            "topicTypes": {name: [kind] for name, kind in REQUIRED_TOPICS.items()},
            "serviceTypes": {
                name: [kind] for name, kind in REQUIRED_SERVICES.items()
            },
            "sportRequestPublishers": [],
            "runtimeStatus": [runtime, dict(runtime)],
            "localizationStatus": [
                {
                    "schemaVersion": 1,
                    "mapVersion": version,
                    "state": "TRACKING",
                    "usable": True,
                }
            ],
            "safetyStatus": [
                {
                    "expectedMapVersion": version,
                    "exactMap": True,
                    "authorized": False,
                    "cloudFresh": True,
                    "stopReason": "runtime_motion_not_authorized",
                }
            ],
            "traceStatus": [
                {
                    "schema": "go2.runtime_trace_status.v1",
                    "writable": True,
                    "recordsWritten": 2,
                    "lastFsyncAgeS": 0.1,
                    "binding": {
                        "mapVersion": version,
                        "manifestHash": binding,
                    },
                }
            ],
            "motionAuthorization": [False, False],
            "finalCommands": [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
        }

    def test_prepared_candidate_is_hash_bound_and_geometrically_nontrivial(self):
        self.assertGreaterEqual(len(deterministic_points()), 500)
        self.assertEqual(self.manifest["pointCount"], len(deterministic_points()))
        self.assertFalse(self.manifest["hardwareOutputAllowed"])
        self.assertTrue(self.manifest["syntheticInputs"])

    def test_complete_isolated_graph_passes_without_claiming_accuracy(self):
        result = evaluate_observation(self.passing_observation(), self.manifest)
        self.assertTrue(result["passed"])
        self.assertTrue(result["localizationTracking"])
        self.assertFalse(result["localizationAccuracyVerified"])
        self.assertFalse(result["motionCommandsAllowed"])

    def test_hardware_surface_authorization_or_nonzero_command_fails(self):
        evidence = self.passing_observation()
        evidence["sportRequestPublishers"] = [{"node": "unsafe"}]
        evidence["motionAuthorization"][1] = True
        evidence["finalCommands"][1][0] = 0.01
        result = evaluate_observation(evidence, self.manifest)
        self.assertIn("sport_request_publisher_present", result["errors"])
        self.assertIn("motion_authorization_nonzero", result["errors"])
        self.assertIn("final_command_nonzero", result["errors"])

    def test_wrong_runtime_binding_or_missing_node_fails(self):
        evidence = self.passing_observation()
        evidence["nodeNames"].remove("collision_monitor")
        evidence["runtimeStatus"][1] = copy.deepcopy(evidence["runtimeStatus"][1])
        evidence["runtimeStatus"][1]["manifestHash"] = "0" * 64
        result = evaluate_observation(evidence, self.manifest)
        self.assertTrue(any(error.startswith("missing_nodes:") for error in result["errors"]))
        self.assertIn("runtime_status_contract", result["errors"])

    def test_missing_writable_flight_trace_fails_static_promotion(self):
        evidence = self.passing_observation()
        evidence["traceStatus"][0]["writable"] = False
        result = evaluate_observation(evidence, self.manifest)
        self.assertIn("runtime_trace_not_writable", result["errors"])

    def test_runner_seals_network_hardware_and_ros_domain(self):
        runner = (ROOT / "tools/run_humble_candidate_static_smoke.sh").read_text()
        launch = (
            PACKAGE / "launch/candidate_static_smoke.launch.py"
        ).read_text()
        self.assertIn("--network none", runner)
        self.assertIn("--cap-drop ALL", runner)
        self.assertIn("ROS_LOCALHOST_ONLY=1", runner)
        self.assertIn("GO2_STATIC_SMOKE_ISOLATED=1", runner)
        self.assertNotIn("CYCLONEDDS_URI", runner)
        self.assertIn('cd "$EVIDENCE_DIR"', runner)
        self.assertIn("find . -type f", runner)
        self.assertIn('"hardware_output_enabled": "false"', launch)
        self.assertIn('"runtime_log_dir": str(output_dir / "runtime_logs")', launch)

    def test_observer_exits_outside_of_ros_callback(self):
        observer = (
            PACKAGE
            / "go2_validation_runtime"
            / "candidate_static_smoke.py"
        ).read_text()
        finish_body = observer.split("def _finish", 1)[1].split(
            "def _evaluate", 1
        )[0]
        self.assertNotIn("rclpy.shutdown()", finish_body)
        self.assertIn("while rclpy.ok() and not node.finished", observer)


if __name__ == "__main__":
    unittest.main()
