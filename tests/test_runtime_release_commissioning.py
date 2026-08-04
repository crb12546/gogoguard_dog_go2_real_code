import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
if str(SITE_OPS_ROOT) not in sys.path:
    sys.path.insert(0, str(SITE_OPS_ROOT))

from go2_site_ops import runtime_release_installer as installer  # noqa: E402
from go2_site_ops.static_runtime_core import evaluate_static_runtime  # noqa: E402
from tests.static_runtime_fixture import valid_static_evidence  # noqa: E402


SITE_ID = "park-a"
VERSION_ID = "release-001"
MANIFEST_HASH = "b" * 64
RUNTIME_INSTANCE = "a" * 32
OBSERVED_AT = 1785601240.0


def receipt_payload():
    evidence = valid_static_evidence(
        version_id=VERSION_ID,
        manifest_hash=MANIFEST_HASH,
        runtime_instance_id=RUNTIME_INSTANCE,
    )
    return {
        "schema": "go2.static_runtime_commissioning.v1",
        "receiptId": "static-runtime-" + "c" * 32,
        "operator": "operator-a",
        "startedAt": OBSERVED_AT + 1.0,
        "completedAt": OBSERVED_AT + 2.0,
        "siteId": SITE_ID,
        "expectedMapVersion": VERSION_ID,
        "expectedManifestHash": MANIFEST_HASH,
        "readOnlyObservation": True,
        "serviceCallsIssued": False,
        "messagesPublished": False,
        "evidence": evidence,
        "evaluation": evaluate_static_runtime(
            evidence,
            expected_map_version=VERSION_ID,
            expected_manifest_hash=MANIFEST_HASH,
        ),
        "outcome": "passed",
    }


def write_wrapper(root: Path):
    receipt = receipt_payload()
    payload = installer._canonical_static_receipt(receipt)
    digest = hashlib.sha256(payload).hexdigest()
    receipt_path = root / (receipt["receiptId"] + ".json")
    sha_path = root / (receipt_path.name + ".sha256")
    receipt_path.write_bytes(payload)
    sha_path.write_text("%s  %s\n" % (digest, receipt_path.name), encoding="ascii")
    receipt_path.chmod(0o444)
    sha_path.chmod(0o444)
    return {
        "receipt": receipt,
        "artifact": {
            "receiptPath": str(receipt_path),
            "sha256Path": str(sha_path),
            "sha256": digest,
        },
    }


class RuntimeReleaseCommissioningTest(unittest.TestCase):
    def validate(self, wrapper, acceptance_dir):
        return installer._validate_static_commissioning(
            wrapper,
            site_id=SITE_ID,
            version_id=VERSION_ID,
            manifest_hash=MANIFEST_HASH,
            runtime_instance_id=RUNTIME_INSTANCE,
            runtime_observed_at=OBSERVED_AT,
            acceptance_dir=acceptance_dir,
            operator="operator-a",
        )

    def test_exact_read_only_static_receipt_is_bound_to_runtime_generation(self):
        with tempfile.TemporaryDirectory() as temporary:
            result = self.validate(write_wrapper(Path(temporary)), Path(temporary))
        self.assertTrue(result["passed"])
        self.assertEqual(result["runtimeInstanceId"], RUNTIME_INSTANCE)
        self.assertFalse(result["localizationAccuracyVerified"])
        self.assertFalse(result["motionCommandsAllowed"])

    def test_wrong_generation_or_writable_artifact_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            wrapper = write_wrapper(Path(temporary))
            wrapper["receipt"]["evaluation"]["runtimeInstanceId"] = "d" * 32
            with self.assertRaisesRegex(RuntimeError, "release binding"):
                self.validate(wrapper, Path(temporary))

        with tempfile.TemporaryDirectory() as temporary:
            wrapper = write_wrapper(Path(temporary))
            Path(wrapper["artifact"]["receiptPath"]).chmod(0o644)
            with self.assertRaisesRegex(RuntimeError, "read-only"):
                self.validate(wrapper, Path(temporary))

    def test_claimed_pass_cannot_override_nonzero_raw_command(self):
        with tempfile.TemporaryDirectory() as temporary:
            wrapper = write_wrapper(Path(temporary))
            wrapper["receipt"]["evidence"]["samples"]["/cmd_vel"][1]["values"][0] = 0.2
            payload = installer._canonical_static_receipt(wrapper["receipt"])
            digest = hashlib.sha256(payload).hexdigest()
            receipt_path = Path(wrapper["artifact"]["receiptPath"])
            sha_path = Path(wrapper["artifact"]["sha256Path"])
            receipt_path.chmod(0o644)
            sha_path.chmod(0o644)
            receipt_path.write_bytes(payload)
            sha_path.write_text("%s  %s\n" % (digest, receipt_path.name), encoding="ascii")
            receipt_path.chmod(0o444)
            sha_path.chmod(0o444)
            wrapper["artifact"]["sha256"] = digest
            with self.assertRaisesRegex(RuntimeError, "release binding"):
                self.validate(wrapper, Path(temporary))

    def test_installer_runs_observation_command_without_a_shell(self):
        with tempfile.TemporaryDirectory() as temporary:
            wrapper = write_wrapper(Path(temporary))

            def complete(command, **kwargs):
                self.assertEqual(command[:4], [
                    "ros2", "run", "go2_validation_runtime", "static_runtime_commissioning"
                ])
                self.assertIn("--site-id", command)
                self.assertFalse(kwargs.get("shell", False))
                return SimpleNamespace(
                    returncode=0,
                    stdout=json.dumps(wrapper, ensure_ascii=False),
                    stderr="",
                )

            with patch.object(installer.subprocess, "run", side_effect=complete):
                result = installer._run_static_commissioning(
                    map_root=Path("/data/go2/maps"),
                    acceptance_dir=Path(temporary),
                    site_id=SITE_ID,
                    version_id=VERSION_ID,
                    manifest_hash=MANIFEST_HASH,
                    operator="operator-a",
                    runtime_instance_id=RUNTIME_INSTANCE,
                    runtime_observed_at=OBSERVED_AT,
                    timeout_s=30.0,
                )
        self.assertTrue(result["passed"])


if __name__ == "__main__":
    unittest.main()
