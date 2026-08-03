import importlib.util
import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
TOOL_PATH = ROOT / "tools" / "rollout_runtime_release.py"
SPEC = importlib.util.spec_from_file_location("rollout_runtime_release", TOOL_PATH)
ROLLOUT = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(ROLLOUT)


class RuntimeRolloutTest(unittest.TestCase):
    def test_remote_paths_are_absolute_and_cannot_escape(self):
        self.assertEqual(
            ROLLOUT._absolute_remote_path("/data/go2/maps", "map"),
            "/data/go2/maps",
        )
        for unsafe in ("data/go2", "/data/../etc", "/data/go2 maps"):
            with self.assertRaises(ValueError):
                ROLLOUT._absolute_remote_path(unsafe, "map")

    def test_only_exact_robot_receipt_is_selected_from_command_output(self):
        receipt = {
            "schema": "go2.robot_release_install.v1",
            "siteId": "park-a",
            "versionId": "release-001",
        }
        output = "ROS setup complete\n" + json.dumps(receipt) + "\n"
        self.assertEqual(ROLLOUT._receipt_from_output(output), receipt)
        with self.assertRaises(RuntimeError):
            ROLLOUT._receipt_from_output('{"schema":"another"}')

    def test_rollout_uses_verified_rsync_and_preserves_ssh_host_checking(self):
        source = TOOL_PATH.read_text()
        setup = (ROOT / "src" / "go2_site_ops" / "setup.py").read_text()
        installer = (
            ROOT
            / "src"
            / "go2_site_ops"
            / "go2_site_ops"
            / "runtime_release_installer.py"
        ).read_text()
        self.assertIn('"--checksum"', source)
        self.assertIn("install_runtime_release", source)
        self.assertIn("--runtime-ready-timeout-s", source)
        self.assertIn("--static-commissioning-timeout-s", source)
        self.assertIn("args.static_commissioning_timeout_s", source)
        self.assertIn('receipt["staticCommissioning"].get("passed") is not True', source)
        self.assertIn("robot_receipt=receipt", source)
        self.assertIn('"BatchMode=yes"', source)
        self.assertIn('"StrictHostKeyChecking=yes"', source)
        self.assertIn('"/dev/null"', source)
        self.assertIn('"PasswordAuthentication=no"', source)
        self.assertIn('"IdentitiesOnly=yes"', source)
        self.assertIn("SSH_TRANSPORT_OPTIONS", source)
        self.assertIn("rsync_transport = shlex.join", source)
        self.assertNotIn("StrictHostKeyChecking=no", source)
        self.assertNotIn('"--delete"', source)
        self.assertNotIn("sshpass", source)
        self.assertIn("install_runtime_release =", setup)
        self.assertIn('payload.get("publishedAt")', installer)
        self.assertIn('payload.get("runtimeInstanceId")', installer)
        self.assertIn('payload.get("motionAuthorized") is False', installer)
        self.assertIn("rollback_activation", installer)
        self.assertIn('failure_reason = "NEW_RUNTIME_STATUS_TIMEOUT"', installer)
        self.assertIn('failure_reason = "STATIC_RUNTIME_COMMISSIONING_FAILED"', installer)


if __name__ == "__main__":
    unittest.main()
