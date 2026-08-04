import json
import re
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import verify_mapping_python as verifier  # noqa: E402


class MappingPythonDeploymentContractTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.addCleanup(self.temporary.cleanup)
        self.requirements = (
            ROOT / "dependencies/mapping_python_cp310_x86_64.txt"
        )

    def _fake_environment(self):
        environment = self.root / "mapping-python"
        (environment / "bin").mkdir(parents=True)
        python = environment / "bin/python"
        python.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
        python.chmod(0o755)
        requirements = verifier.load_requirements(self.requirements)
        distributions = {
            name: value["version"] for name, value in requirements.items()
        }
        distributions["pip"] = "22.0.2"
        probe = {
            "machine": "x86_64",
            "python": "3.10.12",
            "versions": {
                name: distributions[name]
                for name in (
                    "numpy",
                    "open3d",
                    "opencv-python-headless",
                    "pyyaml",
                    "rosbags",
                )
            },
            "distributions": dict(sorted(distributions.items())),
        }
        return environment, probe

    def test_wheel_lock_is_complete_exact_and_single_architecture(self):
        raw_lines = self.requirements.read_text(encoding="utf-8").splitlines()
        package_lines = [
            line for line in raw_lines if line and not line.startswith("#")
        ]
        pattern = re.compile(
            r"^[A-Za-z0-9_.-]+==[^ ]+ --hash=sha256:[0-9a-f]{64}$"
        )
        self.assertGreater(len(package_lines), 70)
        self.assertTrue(all(pattern.fullmatch(line) for line in package_lines))
        values = verifier.load_requirements(self.requirements)
        self.assertEqual(values["numpy"]["version"], "2.2.6")
        self.assertEqual(values["open3d"]["version"], "0.19.0")
        self.assertEqual(values["rosbags"]["version"], "0.11.3")

    def test_installer_is_fail_closed_and_hash_enforcing(self):
        source = (ROOT / "tools/install_mapping_python.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn('"$(uname -m)" != "x86_64"', source)
        self.assertIn('VERSION_ID:-}" != "$os_version"', source)
        self.assertIn('os_version="22.04"', source)
        self.assertIn('python_prefix="3.10."', source)
        self.assertIn('--python-prefix "$python_prefix"', source)
        self.assertIn("--only-binary=:all:", source)
        self.assertIn("--require-hashes", source)
        self.assertIn("PYTHONNOUSERSITE=1", source)
        self.assertIn("-u PYTHONPATH", source)
        self.assertIn("refusing to overwrite", source)
        self.assertIn("verify_mapping_python.py", source)

    def test_probe_ignores_ros_and_user_python_paths(self):
        environment, _ = self._fake_environment()
        completed = mock.Mock(returncode=1, stdout="", stderr="expected")
        with mock.patch.object(verifier.subprocess, "run", return_value=completed) as run:
            with mock.patch.dict(
                verifier.os.environ,
                {"PYTHONPATH": "/opt/ros/jazzy/site-packages", "PYTHONHOME": "/tmp/bad"},
            ):
                with self.assertRaisesRegex(
                    verifier.MappingPythonError, "import/algorithm probe failed"
                ):
                    verifier._probe(environment, python_prefix="3.12.")
        command = run.call_args.args[0]
        probe_environment = run.call_args.kwargs["env"]
        self.assertEqual(command[1:3], ["-I", "-c"])
        self.assertNotIn("PYTHONPATH", probe_environment)
        self.assertNotIn("PYTHONHOME", probe_environment)
        self.assertEqual(probe_environment["PYTHONNOUSERSITE"], "1")

    def test_all_mapping_services_verify_and_use_the_sealed_python(self):
        wrappers = (
            "run_acquisition_worker.sh",
            "run_site_console.sh",
            "run_release_worker.sh",
            "run_rollout_worker.sh",
        )
        for name in wrappers:
            source = (ROOT / "deploy/mapping_host" / name).read_text(
                encoding="utf-8"
            )
            with self.subTest(wrapper=name):
                verify_index = source.index("verify_mapping_python.py")
                exec_index = source.index("exec ", verify_index)
                self.assertLess(verify_index, exec_index)
                self.assertIn("mapping_python_cp310_x86_64.txt", source)
                self.assertIn('"${mapping_python}"', source)
        service = (
            ROOT / "deploy/mapping_host/go2-release-worker.service"
        ).read_text(encoding="utf-8")
        self.assertIn("run_release_worker.sh", service)
        self.assertNotIn("ExecStart=/usr/bin/python3", service)

    def test_sealed_environment_rejects_lock_and_inventory_drift(self):
        environment, probe = self._fake_environment()
        with mock.patch.object(verifier, "_probe", return_value=probe):
            verifier.seal_environment(
                requirements_path=self.requirements,
                environment_root=environment,
            )
            result = verifier.verify_environment(
                requirements_path=self.requirements,
                environment_root=environment,
            )
        self.assertTrue(result["verified"])

        changed_probe = json.loads(json.dumps(probe))
        changed_probe["distributions"]["open3d"] = "0.18.0"
        with mock.patch.object(verifier, "_probe", return_value=changed_probe):
            with self.assertRaisesRegex(
                verifier.MappingPythonError, "distribution mismatch"
            ):
                verifier.verify_environment(
                    requirements_path=self.requirements,
                    environment_root=environment,
                )

    def test_unhashed_requirement_is_rejected(self):
        bad = self.root / "bad.txt"
        bad.write_text("open3d==0.19.0\n", encoding="utf-8")
        with self.assertRaisesRegex(
            verifier.MappingPythonError, "not exact and hash-locked"
        ):
            verifier.load_requirements(bad)

    def test_noble_python_prefix_is_sealed_and_cannot_drift(self):
        environment, probe = self._fake_environment()
        probe["python"] = "3.12.3"
        with mock.patch.object(verifier, "_probe", return_value=probe):
            verifier.seal_environment(
                requirements_path=self.requirements,
                environment_root=environment,
                python_prefix="3.12.",
            )
            result = verifier.verify_environment(
                requirements_path=self.requirements,
                environment_root=environment,
                python_prefix="3.12.",
            )
            self.assertTrue(result["verified"])
            with self.assertRaisesRegex(
                verifier.MappingPythonError, "version contract"
            ):
                verifier.verify_environment(
                    requirements_path=self.requirements,
                    environment_root=environment,
                    python_prefix="3.10.",
                )


if __name__ == "__main__":
    unittest.main()
