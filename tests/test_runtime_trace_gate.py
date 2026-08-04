import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
for package in (ROOT / "src/go2_nav2_runtime", ROOT / "src/go2_site_ops"):
    if str(package) not in sys.path:
        sys.path.insert(0, str(package))

from go2_nav2_runtime.runtime_core import evaluate_runtime_trace_gate  # noqa: E402


class RuntimeTraceGateTest(unittest.TestCase):
    MAP_VERSION = "release-1"
    MANIFEST_HASH = "a" * 64

    def status(self, **overrides):
        payload = {
            "schema": "go2.runtime_trace_status.v1",
            "writable": True,
            "recordsWritten": 10,
            "lastFsyncAt": 100.0,
            "lastFsyncAgeS": 0.1,
            "binding": {
                "mapVersion": self.MAP_VERSION,
                "manifestHash": self.MANIFEST_HASH,
            },
        }
        payload.update(overrides)
        return payload

    def evaluate(self, status, age=0.1):
        return evaluate_runtime_trace_gate(
            status,
            receive_age_s=age,
            timeout_s=0.5,
            expected_map_version=self.MAP_VERSION,
            expected_manifest_hash=self.MANIFEST_HASH,
        )

    def test_only_fresh_writable_exact_binding_is_ready(self):
        self.assertTrue(self.evaluate(self.status()).ready)
        self.assertEqual(
            self.evaluate(None).reason, "RUNTIME_TRACE_MISSING"
        )
        self.assertEqual(
            self.evaluate(self.status(), age=0.6).reason,
            "RUNTIME_TRACE_STALE",
        )
        self.assertEqual(
            self.evaluate(self.status(writable=False)).reason,
            "RUNTIME_TRACE_UNWRITABLE",
        )
        self.assertEqual(
            self.evaluate(self.status(lastFsyncAgeS=2.1)).reason,
            "RUNTIME_TRACE_NOT_PERSISTING",
        )

    def test_wrong_or_malformed_binding_fails_closed(self):
        wrong = self.status(
            binding={
                "mapVersion": "another-release",
                "manifestHash": self.MANIFEST_HASH,
            }
        )
        self.assertEqual(
            self.evaluate(wrong).reason, "RUNTIME_TRACE_BINDING_MISMATCH"
        )
        self.assertEqual(
            self.evaluate(self.status(recordsWritten=0)).reason,
            "RUNTIME_TRACE_INVALID",
        )


if __name__ == "__main__":
    unittest.main()
