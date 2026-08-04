import json
import stat
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "go2_validation_runtime"
if str(PACKAGE) not in sys.path:
    sys.path.insert(0, str(PACKAGE))

from go2_validation_runtime.fast_start_core import evaluate_fast_start  # noqa: E402
from go2_validation_runtime.fast_start_commissioning import (  # noqa: E402
    _write_sealed,
    build_receipt,
)


def accepted_timing():
    return {
        "schema": "go2.start_timing.v1",
        "attemptId": "attempt-1",
        "stage": "FIRST_FINAL_NONZERO",
        "outcome": "RUNNING",
        "receivedAtEpoch": 100.0,
        "serviceRespondedAtEpoch": 100.02,
        "goalRequestedAtEpoch": 100.01,
        "goalDecidedAtEpoch": 100.08,
        "nav2GoalAccepted": True,
        "motionAuthorizedAtEpoch": 100.10,
        "firstFinalNonzeroAtEpoch": 100.30,
        "durationsMs": {
            "serviceResponseMs": 20.0,
            "receiveToGoalAcceptedMs": 80.0,
            "receiveToMotionAuthorizedMs": 100.0,
            "receiveToFirstFinalNonzeroMs": 300.0,
        },
    }


def command_timing():
    return {
        "schema": "go2.command_timing.v1",
        "platformToRobotReceiveMs": 120.0,
        "dispatchElapsedMs": 35.0,
    }


def service_result():
    return {
        "clientMode": "warm",
        "payload": {
            "startTiming": {
                "schema": "go2.start_timing.v1",
                "attemptId": "attempt-1",
            }
        },
    }


class FastStartCoreTest(unittest.TestCase):
    def test_measured_warm_accepted_start_passes(self):
        result = evaluate_fast_start(
            command_timing=command_timing(),
            start_timing=accepted_timing(),
            expected="accepted",
            service_result=service_result(),
        )
        self.assertTrue(result["passed"])
        self.assertEqual(result["errors"], [])

    def test_cold_client_or_slow_first_motion_cannot_pass(self):
        timing = accepted_timing()
        timing["firstFinalNonzeroAtEpoch"] = 103.5
        timing["durationsMs"]["receiveToFirstFinalNonzeroMs"] = 3500.0
        cold = service_result()
        cold["clientMode"] = "one-shot-fallback"

        result = evaluate_fast_start(
            command_timing=command_timing(),
            start_timing=timing,
            expected="accepted",
            service_result=cold,
        )

        self.assertFalse(result["passed"])
        self.assertIn("runtime_client_not_warm", result["errors"])
        self.assertIn("motion_ready_too_slow", result["errors"])

    def test_gate_rejection_must_not_reach_nav2_or_motion(self):
        timing = accepted_timing()
        timing.update(
            {
                "stage": "REJECTED",
                "outcome": "REJECTED",
                "goalRequestedAtEpoch": None,
                "goalDecidedAtEpoch": None,
                "nav2GoalAccepted": None,
                "motionAuthorizedAtEpoch": None,
                "firstFinalNonzeroAtEpoch": None,
            }
        )
        timing["durationsMs"].update(
            {
                "receiveToGoalAcceptedMs": None,
                "receiveToMotionAuthorizedMs": None,
                "receiveToFirstFinalNonzeroMs": None,
            }
        )

        result = evaluate_fast_start(
            command_timing=command_timing(),
            start_timing=timing,
            expected="rejected",
            service_result=service_result(),
        )

        self.assertTrue(result["passed"])

    def test_missing_platform_timestamp_is_not_claimed_as_measured(self):
        timing = command_timing()
        timing["platformToRobotReceiveMs"] = None
        result = evaluate_fast_start(
            command_timing=timing,
            start_timing=accepted_timing(),
            expected="accepted",
            service_result=service_result(),
        )
        self.assertFalse(result["passed"])
        self.assertIn("platform_delivery_unmeasured", result["errors"])

    def test_commissioning_receipt_joins_and_seals_the_same_attempt(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            command = root / "command.json"
            status = root / "status.json"
            command.write_text(
                json.dumps(
                    {
                        "detail": {
                            "timing": command_timing(),
                            "runtime": {"serviceResult": service_result()},
                        }
                    }
                )
            )
            status.write_text(
                json.dumps(
                    {
                        "schema": "go2.runtime_status.v1",
                        "lastStartAttempt": accepted_timing(),
                    }
                )
            )

            receipt = build_receipt(command, status, "accepted")
            output, digest = _write_sealed(root / "receipts", receipt)

            self.assertEqual(receipt["outcome"], "passed")
            self.assertEqual(receipt["evaluation"]["attemptId"], "attempt-1")
            self.assertEqual(len(digest), 64)
            self.assertEqual(stat.S_IMODE(output.stat().st_mode), 0o444)
            self.assertTrue(Path(str(output) + ".sha256").is_file())


if __name__ == "__main__":
    unittest.main()
