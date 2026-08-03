import ast
import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "go2_validation_runtime"
SITE_OPS_PACKAGE = ROOT / "src" / "go2_site_ops"
for package in (PACKAGE, SITE_OPS_PACKAGE):
    if str(package) not in sys.path:
        sys.path.insert(0, str(package))

from go2_validation_runtime.static_runtime_core import (  # noqa: E402
    REQUIRED_SERVICES,
    REQUIRED_TOPICS,
    evaluate_static_runtime,
)
from tests.static_runtime_fixture import valid_static_evidence  # noqa: E402


MAP_VERSION = "release-001"
MANIFEST_HASH = "b" * 64


def valid_evidence():
    return valid_static_evidence(
        version_id=MAP_VERSION,
        manifest_hash=MANIFEST_HASH,
        runtime_instance_id="a" * 32,
    )


class StaticRuntimeCommissioningTest(unittest.TestCase):
    def evaluate(self, evidence):
        return evaluate_static_runtime(
            evidence,
            expected_map_version=MAP_VERSION,
            expected_manifest_hash=MANIFEST_HASH,
        )

    def test_static_stack_can_pass_without_claiming_localization_accuracy(self):
        evidence = valid_evidence()
        for sample in evidence["samples"]["/go2/runtime/status"]:
            sample["state"] = "LOCALIZING"
        result = self.evaluate(evidence)
        self.assertTrue(result["passed"])
        self.assertFalse(result["localizationTracking"])
        self.assertFalse(result["localizationAccuracyVerified"])
        self.assertFalse(result["motionCommandsAllowed"])

    def test_any_nonzero_final_command_or_authorization_fails(self):
        command = valid_evidence()
        command["samples"]["/cmd_vel"][1]["values"][0] = 0.01
        self.assertIn("cmd_vel_nonzero", self.evaluate(command)["errors"])
        authorization = valid_evidence()
        authorization["samples"]["/go2/runtime/motion_authorized"][1] = True
        self.assertIn(
            "motion_authorization_nonzero", self.evaluate(authorization)["errors"]
        )

    def test_wrong_release_or_runtime_generation_change_fails(self):
        evidence = valid_evidence()
        evidence["samples"]["/go2/runtime/status"][1]["mapVersion"] = "other"
        evidence["samples"]["/go2/runtime/status"][1]["runtimeInstanceId"] = "c" * 32
        result = self.evaluate(evidence)
        self.assertIn("runtime_status_contract", result["errors"])
        self.assertIn("runtime_generation_changed", result["errors"])

    def test_frames_stationarity_and_two_real_samples_are_hard_gates(self):
        evidence = valid_evidence()
        evidence["samples"]["/navigation/cloud_body"][1]["frameId"] = "lidar_link"
        evidence["samples"]["/Odometry"][1]["childFrameId"] = "lidar_link"
        evidence["samples"]["/lf/sportmodestate"][1]["velocity"][0] = 0.2
        evidence["samples"]["/localization/status"] = evidence["samples"]["/localization/status"][:1]
        result = self.evaluate(evidence)
        self.assertIn("body_cloud_frame", result["errors"])
        self.assertIn("odometry_frame", result["errors"])
        self.assertIn("robot_not_safe_stationary", result["errors"])
        self.assertIn("sample_count:/localization/status", result["errors"])

    def test_real_go2_1001_baseline_is_not_misclassified_as_a_fault(self):
        evidence = valid_evidence()
        self.assertTrue(self.evaluate(evidence)["passed"])
        evidence["samples"]["/lf/sportmodestate"][1]["errorCode"] = 7
        self.assertIn("robot_not_safe_stationary", self.evaluate(evidence)["errors"])

    def test_runtime_trace_must_be_writable_and_release_bound(self):
        evidence = valid_evidence()
        evidence["samples"]["/go2/runtime/trace_status"][1]["writable"] = False
        result = self.evaluate(evidence)
        self.assertIn("runtime_trace_not_writable", result["errors"])
        evidence = valid_evidence()
        evidence["samples"]["/go2/runtime/trace_status"][1]["binding"][
            "manifestHash"
        ] = "c" * 64
        self.assertIn(
            "runtime_trace_not_writable", self.evaluate(evidence)["errors"]
        )
        evidence = valid_evidence()
        evidence["samples"]["/go2/runtime/trace_status"][1][
            "lastFsyncAgeS"
        ] = 2.1
        self.assertIn(
            "runtime_trace_not_writable", self.evaluate(evidence)["errors"]
        )

    def test_static_promotion_requires_fresh_performance_and_sdk_events(self):
        evidence = valid_evidence()
        evidence["runtimeFiles"]["performance"]["mtimeAgeS"] = 6.0
        self.assertIn(
            "performance_trace_not_fresh", self.evaluate(evidence)["errors"]
        )
        evidence = valid_evidence()
        evidence["runtimeFiles"]["sdkEvents"]["startupStop"][
            "returnCode"
        ] = 1
        self.assertIn(
            "sdk_event_trace_not_fresh", self.evaluate(evidence)["errors"]
        )

    def test_ros_wrapper_is_observation_only(self):
        source_path = (
            PACKAGE
            / "go2_validation_runtime"
            / "static_runtime_commissioning.py"
        )
        source = source_path.read_text(encoding="utf-8")
        ast.parse(source)
        self.assertIn("create_subscription", source)
        self.assertNotIn("create_publisher", source)
        self.assertNotIn("create_client", source)
        self.assertNotIn("call_async", source)
        self.assertNotIn("/go2/patrol/start\"", source)
        self.assertIn("MapVersionStore", source)
        self.assertIn("site has no active release", source)
        self.assertIn("active pointer does not match one verified release", source)
        setup = (PACKAGE / "setup.py").read_text(encoding="utf-8")
        self.assertIn("static_runtime_commissioning =", setup)


if __name__ == "__main__":
    unittest.main()
