import json
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "go2_nav2_runtime"
SITE_OPS = ROOT / "src" / "go2_site_ops"
for package in (PACKAGE, SITE_OPS):
    if str(package) not in sys.path:
        sys.path.insert(0, str(package))

from go2_nav2_runtime.runtime_diagnostics import diagnose  # noqa: E402


class RuntimeDiagnosticsTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)

    def tearDown(self):
        self.temporary.cleanup()

    def write_trace(self, records):
        path = self.root / "runtime-test-part001.jsonl"
        path.write_text(
            "".join(json.dumps(record) + "\n" for record in records),
            encoding="utf-8",
        )

    @staticmethod
    def trace(stream, payload, wall):
        return {
            "schema": "go2.runtime_trace.v1",
            "wallTime": wall,
            "monotonicS": wall,
            "stream": stream,
            "payload": payload,
        }

    def test_report_locates_the_velocity_boundary_and_safety_reason(self):
        binding = {
            "siteId": "park-a",
            "mapVersion": "release-1",
            "manifestHash": "a" * 64,
        }
        self.write_trace(
            [
                self.trace("recorder", {"event": "start", "binding": binding}, 1.0),
                self.trace("nav2_raw_cmd", {"vx": 0.2, "vy": 0.0, "wz": 0.0}, 1.1),
                self.trace("nav2_smoothed_cmd", {"vx": 0.1, "vy": 0.0, "wz": 0.0}, 1.2),
                self.trace("collision_monitored_cmd", {"vx": 0.1, "vy": 0.0, "wz": 0.0}, 1.3),
                self.trace("final_cmd", {"vx": 0.0, "vy": 0.0, "wz": 0.0}, 1.4),
                self.trace("safety", {"stopReason": "cmd_timeout"}, 1.5),
            ]
        )
        report = diagnose(self.root)
        codes = {finding["code"] for finding in report["findings"]}
        self.assertEqual(report["result"], "attention")
        self.assertIn("SAFETY_OVERRIDE_CMD_TIMEOUT", codes)
        self.assertIn("COMMAND_STOPPED_AT_FINAL_SAFETY", codes)
        self.assertEqual(report["bindings"], [binding])
        self.assertEqual(report["window"]["durationS"], 0.5)

    def test_missing_or_corrupt_trace_is_not_reported_healthy(self):
        report = diagnose(self.root)
        self.assertEqual(report["result"], "error")
        self.assertEqual(report["findings"][0]["code"], "RUNTIME_TRACE_MISSING")
        path = self.root / "runtime-bad.jsonl"
        path.write_text("not-json\n", encoding="utf-8")
        report = diagnose(self.root)
        self.assertEqual(report["result"], "error")
        self.assertTrue(report["parseErrors"])

    def test_expected_idle_authorization_gate_is_not_an_incident(self):
        self.write_trace(
            [
                self.trace(
                    "recorder",
                    {
                        "event": "start",
                        "binding": {
                            "siteId": "park-a",
                            "mapVersion": "release-1",
                            "manifestHash": "a" * 64,
                        },
                    },
                    1.0,
                ),
                self.trace(
                    "runtime",
                    {"motionAuthorized": False, "reason": "IDLE"},
                    1.1,
                ),
                self.trace(
                    "authorization", {"authorized": False}, 1.2
                ),
                self.trace(
                    "safety",
                    {"stopReason": "runtime_motion_not_authorized"},
                    1.3,
                ),
            ]
        )
        report = diagnose(self.root)
        self.assertEqual(report["result"], "healthy")
        self.assertFalse(report["everMotionAuthorized"])
        self.assertEqual(
            report["safetyReasons"], {"runtime_motion_not_authorized": 1}
        )

    def test_localization_cpu_and_local_map_evidence_is_summarized(self):
        binding = {
            "siteId": "park-a",
            "mapVersion": "release-1",
            "localizationQualityProfileId": "go2-vgicp-orin-v1",
        }
        self.write_trace(
            [
                self.trace("recorder", {"event": "start", "binding": binding}, 1.0),
                self.trace(
                    "localization",
                    {
                        "state": "TRACKING",
                        "usable": True,
                        "reason": "accepted",
                        "qualityProfileId": "go2-vgicp-orin-v1",
                        "registrationMs": 421.0,
                        "registrationDeadlineMissCount": 1,
                        "localMapRefreshMs": 18.0,
                        "localMapTrackingPoints": 1200,
                        "localMapCoarsePoints": 450,
                    },
                    1.2,
                ),
            ]
        )
        report = diagnose(self.root)
        metrics = report["localizationMetrics"]
        self.assertEqual(metrics["maximumRegistrationMs"], 421.0)
        self.assertEqual(metrics["minimumLocalMapTrackingPoints"], 1200)
        self.assertEqual(metrics["maximumRegistrationDeadlineMissCount"], 1)
        self.assertIn(
            "LOCALIZATION_REGISTRATION_DEADLINE_MISS",
            {finding["code"] for finding in report["findings"]},
        )

    def test_sdk_move_failure_is_an_error_not_a_missing_motion_mystery(self):
        self.write_trace(
            [
                self.trace(
                    "recorder",
                    {
                        "event": "start",
                        "binding": {"siteId": "park-a", "mapVersion": "release-1"},
                    },
                    1.0,
                )
            ]
        )
        (self.root / "sdk-events.jsonl").write_text(
            json.dumps(
                {
                    "schema": "go2.sdk_motion_event.v1",
                    "event": "move_failed",
                    "returnCode": 5,
                }
            )
            + "\n",
            encoding="utf-8",
        )
        report = diagnose(self.root)
        self.assertEqual(report["result"], "error")
        self.assertIn(
            "SDK_MOVE_FAILED",
            {finding["code"] for finding in report["findings"]},
        )


if __name__ == "__main__":
    unittest.main()
