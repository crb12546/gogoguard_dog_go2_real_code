import hashlib
import importlib.util
import io
import json
import stat
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "commission_mapping_source", ROOT / "tools" / "commission_mapping_source.py"
)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class FakeController:
    def __init__(self, fail_enter=False):
        self.calls = []
        self.fail_enter = fail_enter

    def status(self):
        self.calls.append("status")
        return {"schema": "status"}

    def enter(self):
        self.calls.append("enter")
        if self.fail_enter:
            raise RuntimeError("LiDAR stream unavailable")
        now = 100.0
        topics = dict(MODULE.REQUIRED_MAPPING_TOPICS)
        return {
            "schema": "go2.mapping_source_readiness.v1",
            "topics": topics,
            "activity": {
                topic: {
                    "sampleCount": 2,
                    "firstObservedAt": now,
                    "lastObservedAt": now,
                }
                for topic in topics
            },
            "semantics": {
                "schema": "go2.mapping_source_semantics.v1",
                "passed": True,
                "lidarFrame": "lidar_link",
                "lidarLayout": "PointXYZRTLT",
                "lidarPointStep": 26,
                "lidarLittleEndian": True,
                "imuFrame": "lidar_imu",
                "odometryFrame": "odom",
                "odometryChildFrame": "base_link",
                "imuAccelerationUnit": "g",
                "imuAccelerationScaleToMps2": 9.80665,
            },
            "readyAt": now,
        }

    def exit(self):
        self.calls.append("exit")
        return {"schema": "restored"}


class MappingSourceCommissioningTest(unittest.TestCase):
    def test_documented_cli_runs_from_a_clean_isolated_python(self):
        completed = subprocess.run(
            [
                sys.executable,
                "-I",
                str(ROOT / "tools" / "commission_mapping_source.py"),
                "--robot-host",
                "192.168.123.18",
                "--operator",
                "field-user",
            ],
            cwd=str(ROOT.parent),
            check=True,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=10.0,
        )
        plan = json.loads(completed.stdout)
        self.assertFalse(plan["motionCommandsAllowed"])
        self.assertEqual(plan["robot"], "unitree@192.168.123.18")

    def test_dry_run_is_the_default_and_constructs_no_controller(self):
        output = io.StringIO()
        with mock.patch.object(
            MODULE,
            "SshRobotMappingModeController",
            side_effect=AssertionError("must not construct controller in dry run"),
        ), redirect_stdout(output):
            result = MODULE.main(
                ["--robot-host", "192.168.123.18", "--operator", "field-user"]
            )
        self.assertEqual(result, 0)
        plan = json.loads(output.getvalue())
        self.assertFalse(plan["motionCommandsAllowed"])
        self.assertIn("restore_daily_runtime_even_after_failure", plan["steps"])

    def test_success_enters_checks_and_restores_in_order(self):
        controller = FakeController()
        result = MODULE.run_mapping_source_commissioning(
            controller,
            robot_host="go2.local",
            robot_user="unitree",
            operator="field-user",
        )
        self.assertEqual(controller.calls, ["status", "enter", "exit"])
        self.assertEqual(result["outcome"], "passed")
        self.assertFalse(result["motionCommandsIssued"])

    def test_enter_failure_still_restores_daily_runtime(self):
        controller = FakeController(fail_enter=True)
        result = MODULE.run_mapping_source_commissioning(
            controller,
            robot_host="go2.local",
            robot_user="unitree",
            operator="field-user",
        )
        self.assertEqual(controller.calls, ["status", "enter", "exit"])
        self.assertEqual(result["outcome"], "failed")
        self.assertEqual(result["errors"][0]["phase"], "mapping_readiness")

    def test_invalid_semantic_receipt_cannot_be_commissioned(self):
        class WrongUnitController(FakeController):
            def enter(self):
                receipt = super().enter()
                receipt["semantics"]["imuAccelerationUnit"] = "m/s^2"
                return receipt

        controller = WrongUnitController()
        result = MODULE.run_mapping_source_commissioning(
            controller,
            robot_host="go2.local",
            robot_user="unitree",
            operator="field-user",
        )
        self.assertEqual(controller.calls, ["status", "enter", "exit"])
        self.assertEqual(result["outcome"], "failed")
        self.assertIn("semantic proof", result["errors"][0]["message"])

    def test_receipt_is_exclusive_read_only_and_hash_bound(self):
        receipt = MODULE.run_mapping_source_commissioning(
            FakeController(),
            robot_host="go2.local",
            robot_user="unitree",
            operator="field-user",
        )
        with tempfile.TemporaryDirectory() as temporary:
            artifact = MODULE.write_read_only_receipt(Path(temporary), receipt)
            receipt_path = Path(artifact["receiptPath"])
            payload = receipt_path.read_bytes()
            self.assertEqual(hashlib.sha256(payload).hexdigest(), artifact["sha256"])
            self.assertFalse(receipt_path.stat().st_mode & stat.S_IWUSR)
            with self.assertRaises(FileExistsError):
                MODULE.write_read_only_receipt(Path(temporary), receipt)


if __name__ == "__main__":
    unittest.main()
