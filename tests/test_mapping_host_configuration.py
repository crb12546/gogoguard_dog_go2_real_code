import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import verify_mapping_host_configuration as verifier  # noqa: E402


class MappingHostConfigurationTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.addCleanup(self.temporary.cleanup)
        self.example = ROOT / "deploy/mapping_host/mapping-worker.env.example"

    def _environment(self, text=None):
        path = self.root / "mapping-worker.env"
        path.write_text(
            self.example.read_text(encoding="utf-8") if text is None else text,
            encoding="utf-8",
        )
        return path

    def test_committed_example_is_complete_and_internally_consistent(self):
        values = verifier.load_environment(self.example)
        result = verifier.validate_values(values)
        self.assertEqual(result["schema"], verifier.ENVIRONMENT_SCHEMA)
        self.assertEqual(result["mappingProfile"], "cpu")
        self.assertEqual(result["fieldBind"], "192.168.123.100")
        self.assertTrue(result["calibrationConfigured"])

    def test_environment_is_data_not_shell(self):
        text = self.example.read_text(encoding="utf-8")
        path = self._environment(
            text.replace(
                "GO2_ROBOT_HOST=192.168.123.18",
                "GO2_ROBOT_HOST=$(touch_/tmp/owned)",
            )
        )
        with self.assertRaisesRegex(verifier.ConfigurationError, "unsafe"):
            verifier.load_environment(path)

    def test_duplicate_key_and_wildcard_bind_are_rejected(self):
        text = self.example.read_text(encoding="utf-8")
        duplicate = self._environment(text + "\nGO2_ROBOT_HOST=192.168.123.19\n")
        with self.assertRaisesRegex(verifier.ConfigurationError, "duplicate"):
            verifier.load_environment(duplicate)

        wildcard = self._environment(
            text.replace(
                "GO2_SITE_CONSOLE_BIND=192.168.123.100",
                "GO2_SITE_CONSOLE_BIND=0.0.0.0",
            )
        )
        with self.assertRaisesRegex(verifier.ConfigurationError, "non-loopback"):
            verifier.validate_values(verifier.load_environment(wildcard))

    def test_sealed_tool_paths_cannot_be_redirected(self):
        text = self.example.read_text(encoding="utf-8")
        path = self._environment(
            text.replace(
                "GO2_PDAL=/opt/go2/geospatial/bin/pdal",
                "GO2_PDAL=/usr/bin/pdal",
            )
        )
        with self.assertRaisesRegex(
            verifier.ConfigurationError, "sealed installation root"
        ):
            verifier.validate_values(verifier.load_environment(path))

    def test_installer_writable_token_target_cannot_escape_etc_go2(self):
        text = self.example.read_text(encoding="utf-8")
        path = self._environment(
            text.replace(
                "GO2_SITE_CONSOLE_TOKEN_FILE=/etc/go2/site-console-ingest.token",
                "GO2_SITE_CONSOLE_TOKEN_FILE=/etc/passwd",
            )
        )
        with self.assertRaisesRegex(verifier.ConfigurationError, "protected"):
            verifier.validate_values(verifier.load_environment(path))

    def test_validated_mount_calibration_cannot_escape_protected_directory(self):
        text = self.example.read_text(encoding="utf-8").replace(
            "GO2_MOUNT_CALIBRATION=/etc/go2/calibration/go2-u2-mid360.json",
            "GO2_MOUNT_CALIBRATION=/tmp/mount.json",
        )
        path = self._environment(text)
        with self.assertRaisesRegex(verifier.ConfigurationError, "must stay under"):
            verifier.validate_values(verifier.load_environment(path))

    def test_private_token_contract(self):
        token = self.root / "token"
        token.write_text("a" * 64 + "\n", encoding="utf-8")
        token.chmod(0o600)
        verifier._verify_token(token)

        token.chmod(0o644)
        with self.assertRaisesRegex(verifier.ConfigurationError, "0400 or 0600"):
            verifier._verify_token(token)

    def test_cyclonedds_template_binds_only_the_field_address(self):
        template = (
            ROOT / "deploy/mapping_host/cyclonedds-mapping.xml.in"
        ).read_text(encoding="utf-8")
        self.assertEqual(template.count("__GO2_FIELD_BIND__"), 1)
        config = self.root / "cyclonedds.xml"
        rendered = verifier.render_cyclonedds(
            ROOT / "deploy/mapping_host/cyclonedds-mapping.xml.in",
            config,
            "192.168.123.100",
        )
        self.assertEqual(rendered["address"], "192.168.123.100")
        verifier._verify_cyclonedds(
            {
                "CYCLONEDDS_URI": "file://%s" % config,
                "GO2_SITE_CONSOLE_BIND": "192.168.123.100",
            }
        )

        tree = ET.parse(config)
        namespace = "{https://cdds.io/config}"
        interface = tree.getroot().find(
            namespace
            + "Domain/"
            + namespace
            + "General/"
            + namespace
            + "Interfaces/"
            + namespace
            + "NetworkInterface"
        )
        interface.set("address", "192.168.1.100")
        tree.write(config, encoding="unicode")
        with self.assertRaisesRegex(verifier.ConfigurationError, "field IPv4"):
            verifier._verify_cyclonedds(
                {
                    "CYCLONEDDS_URI": "file://%s" % config,
                    "GO2_SITE_CONSOLE_BIND": "192.168.123.100",
                }
            )

    def test_runtime_environment_permissions_are_private(self):
        path = self._environment()
        path.chmod(0o640)
        verifier.load_environment(path, require_private=True)
        path.chmod(0o644)
        with self.assertRaisesRegex(
            verifier.ConfigurationError, "accessible by others"
        ):
            verifier.load_environment(path, require_private=True)

    def test_every_mapping_service_fails_closed_on_the_same_environment(self):
        deployment = ROOT / "deploy/mapping_host"
        scopes = {
            "run_site_console.sh": "site",
            "run_mount_calibration_worker.sh": "mount",
            "run_acquisition_worker.sh": "acquisition",
            "run_release_worker.sh": "release",
            "run_rollout_worker.sh": "rollout",
        }
        for script_name, scope in scopes.items():
            source = (deployment / script_name).read_text(encoding="utf-8")
            verify_index = source.index("verify_mapping_host_configuration.py")
            exec_index = source.rindex("exec ")
            self.assertLess(verify_index, exec_index, script_name)
            self.assertIn("--scope %s" % scope, source, script_name)
            self.assertIn("--runtime", source, script_name)
            self.assertIn(
                '"${canonical_repository}/tools/verify_mapping_host_configuration.py"',
                source,
                script_name,
            )
        for service in deployment.glob("*.service"):
            source = service.read_text(encoding="utf-8")
            self.assertIn(
                "EnvironmentFile=/etc/go2/mapping-worker.env", source, service.name
            )
            self.assertNotIn("EnvironmentFile=-", source, service.name)

    def test_service_installer_is_safe_by_default_and_rollout_is_explicit(self):
        installer = (
            ROOT / "deploy/mapping_host/install_services.sh"
        ).read_text(encoding="utf-8")
        self.assertIn('action="install-only"', installer)
        self.assertIn("--include-rollout", installer)
        self.assertIn('include_rollout=0', installer)
        self.assertIn("O_EXCL", installer)
        self.assertIn("cyclonedds-mapping.xml.in", installer)
        self.assertIn("render-cyclonedds", installer)
        self.assertIn("verify_mapping_host_configuration.py", installer)
        self.assertLess(
            installer.index("--scope rollout"),
            installer.index('systemctl enable "$ROLLOUT_SERVICE"'),
        )
        self.assertNotIn('source "$environment_source"', installer)
        packages = set(
            (ROOT / "deploy/mapping_host/apt-packages.txt")
            .read_text(encoding="utf-8")
            .splitlines()
        )
        self.assertIn("iproute2", packages)


if __name__ == "__main__":
    unittest.main()
