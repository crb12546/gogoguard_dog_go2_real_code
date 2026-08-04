import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import verify_glim_installation as verifier  # noqa: E402


class GlimInstallationContractTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.addCleanup(self.temporary.cleanup)
        self.lock_path = ROOT / "dependencies" / "glim.lock.json"
        self.lock = json.loads(self.lock_path.read_text(encoding="utf-8"))

    def _fake_installation(self):
        workspace = self.root / "glim_ws"
        dependency_prefix = self.root / "glim_deps"
        config_root = self.root / "config"
        (workspace / "install/lib/glim_ros").mkdir(parents=True)
        (workspace / "install/share/glim_ros").mkdir(parents=True)
        dependency_prefix.mkdir()
        config_root.mkdir()
        (workspace / "install/setup.bash").write_text(
            "export ROS_DISTRO=humble\n", encoding="utf-8"
        )
        (workspace / "install/share/glim_ros/package.xml").write_text(
            "<package><name>glim_ros</name></package>\n", encoding="utf-8"
        )
        for name in self.lock["runtimeContract"]["requiredExecutables"]:
            executable = workspace / "install/lib/glim_ros" / name
            executable.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            executable.chmod(executable.stat().st_mode | 0o111)
        for name in self.lock["runtimeContract"]["requiredConfigFiles"]:
            (config_root / name).write_text("{}\n", encoding="utf-8")
        sources = {}
        for name in self.lock["components"]:
            source = self.root / name
            source.mkdir()
            sources[name] = source
        for component, files in self.lock["sourceCompatibilityContract"].items():
            for relative, tokens in files.items():
                contract_file = sources[component] / relative
                contract_file.parent.mkdir(parents=True, exist_ok=True)
                contract_file.write_text("\n".join(tokens) + "\n", encoding="utf-8")
        return workspace, dependency_prefix, config_root, sources

    def test_pipeline_commits_match_the_single_installation_lock(self):
        sys.path.insert(0, str(ROOT / "services/go2_mapping_pipeline"))
        try:
            from go2_mapping_pipeline import cli

            self.assertEqual(
                cli.GLIM_COMMIT,
                self.lock["components"]["glim"]["commit"],
            )
            self.assertEqual(
                cli.GLIM_ROS2_COMMIT,
                self.lock["components"]["glim_ros2"]["commit"],
            )
        finally:
            sys.path.pop(0)

    def test_pipeline_defaults_to_the_portable_cpu_profile(self):
        source = (
            ROOT / "services/go2_mapping_pipeline/go2_mapping_pipeline/core.py"
        ).read_text(encoding="utf-8")
        self.assertGreaterEqual(source.count('compute_profile: str = "cpu"'), 2)
        cli_source = (
            ROOT / "services/go2_mapping_pipeline/go2_mapping_pipeline/cli.py"
        ).read_text(encoding="utf-8")
        self.assertIn('os.environ.get("GO2_GLIM_PROFILE", "cpu")', cli_source)

    def test_installer_is_locked_fail_closed_and_portable(self):
        source = (ROOT / "tools/install_glim_workspace.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("dependencies/glim.lock.json", source)
        self.assertIn("platform.operatingSystem", source)
        self.assertIn("platform.rosDistro", source)
        self.assertIn('VERSION_ID:-}" != "$EXPECTED_UBUNTU_VERSION"', source)
        self.assertIn('"$(uname -m)" != "x86_64"', source)
        self.assertIn("BUILD_WITH_MARCH_NATIVE=OFF", source)
        self.assertIn("--merge-install", source)
        self.assertIn("verify_glim_installation.py", source)
        self.assertIn("non-empty but has no matching verified receipt", source)
        self.assertNotIn("git checkout master", source)
        for component in self.lock["components"].values():
            self.assertEqual(len(component["commit"]), 40)

    def test_cloud_jazzy_lock_reuses_identical_algorithm_sources(self):
        cloud = json.loads(
            (ROOT / "dependencies/glim_jazzy.lock.json").read_text(encoding="utf-8")
        )
        self.assertEqual(cloud["platform"]["operatingSystem"], "Ubuntu 24.04")
        self.assertEqual(cloud["platform"]["rosDistro"], "jazzy")
        self.assertEqual(cloud["platform"]["architectures"], ["x86_64"])
        self.assertEqual(cloud["components"], self.lock["components"])
        self.assertEqual(
            cloud["sourceCompatibilityContract"],
            self.lock["sourceCompatibilityContract"],
        )
        self.assertEqual(cloud["runtimeContract"], self.lock["runtimeContract"])

    def test_mapping_worker_verifies_bytes_and_uses_the_sealed_profile(self):
        source = (ROOT / "deploy/mapping_host/run_acquisition_worker.sh").read_text(
            encoding="utf-8"
        )
        verifier_index = source.index("verify_glim_installation.py")
        worker_index = source.index("run-acquisition-worker")
        self.assertLess(verifier_index, worker_index)
        self.assertIn('--compute-profile "${glim_profile}"', source)
        self.assertIn("--runtime-probe", source)
        environment = (
            ROOT / "deploy/mapping_host/mapping-worker.env.example"
        ).read_text(encoding="utf-8")
        self.assertIn("GO2_GLIM_PROFILE=cpu", environment)
        self.assertIn("GO2_GLIM_DEPENDENCY_PREFIX=/opt/go2/glim_deps", environment)

    def test_mapping_host_declares_source_build_and_ros_dependencies(self):
        packages = set(
            (ROOT / "deploy/mapping_host/apt-packages.txt")
            .read_text(encoding="utf-8")
            .splitlines()
        )
        expected = {
            "libboost-all-dev",
            "libmetis-dev",
            "libomp-dev",
            "libglfw3-dev",
            "libopencv-dev",
            "ros-humble-ament-cmake-auto",
            "ros-humble-rclcpp-components",
            "ros-humble-rosbag2-compression",
            "ros-humble-cv-bridge",
            "ros-humble-image-transport",
        }
        self.assertTrue(expected.issubset(packages))

    def test_sealed_installation_detects_binary_mutation_and_profile_mismatch(self):
        workspace, dependency_prefix, config_root, sources = (
            self._fake_installation()
        )

        def locked_head(source_root):
            return self.lock["components"][source_root.name]["commit"]

        with mock.patch.object(
            verifier, "_git_head", side_effect=locked_head
        ), mock.patch.object(
            verifier,
            "_git_submodules",
            return_value=[" clean-submodule"],
        ):
            verifier.seal_installation(
                lock_path=self.lock_path,
                workspace=workspace,
                dependency_prefix=dependency_prefix,
                config_root=config_root,
                profile_name="cpu",
                source_roots=sources,
            )
        result = verifier.verify_installation(
            lock_path=self.lock_path,
            workspace=workspace,
            dependency_prefix=dependency_prefix,
            config_root=config_root,
            profile_name="cpu",
        )
        self.assertTrue(result["verified"])

        with self.assertRaisesRegex(verifier.VerificationError, "profile"):
            verifier.verify_installation(
                lock_path=self.lock_path,
                workspace=workspace,
                dependency_prefix=dependency_prefix,
                config_root=config_root,
                profile_name="gpu",
            )

        executable = workspace / "install/lib/glim_ros/glim_rosbag"
        mode = executable.stat().st_mode
        executable.chmod(mode | 0o200)
        original = executable.read_bytes()
        executable.write_bytes(b"X" + original[1:])
        executable.chmod(mode)
        with self.assertRaisesRegex(verifier.VerificationError, "changed"):
            verifier.verify_installation(
                lock_path=self.lock_path,
                workspace=workspace,
                dependency_prefix=dependency_prefix,
                config_root=config_root,
                profile_name="cpu",
            )

    def test_verifier_rejects_unsafe_root_and_extra_config(self):
        with self.assertRaisesRegex(verifier.VerificationError, "safe absolute"):
            verifier._absolute_directory(Path("relative"), "workspace")

        workspace, dependency_prefix, config_root, sources = (
            self._fake_installation()
        )

        def locked_head(source_root):
            return self.lock["components"][source_root.name]["commit"]

        with mock.patch.object(
            verifier, "_git_head", side_effect=locked_head
        ), mock.patch.object(
            verifier, "_git_submodules", return_value=[]
        ):
            verifier.seal_installation(
                lock_path=self.lock_path,
                workspace=workspace,
                dependency_prefix=dependency_prefix,
                config_root=config_root,
                profile_name="cpu",
                source_roots=sources,
            )
        (config_root / "unlocked.json").write_text("{}\n", encoding="utf-8")
        with self.assertRaisesRegex(verifier.VerificationError, "file set"):
            verifier.verify_installation(
                lock_path=self.lock_path,
                workspace=workspace,
                dependency_prefix=dependency_prefix,
                config_root=config_root,
                profile_name="cpu",
            )

    def test_seal_rejects_upstream_source_without_required_dump_api(self):
        workspace, dependency_prefix, config_root, sources = (
            self._fake_installation()
        )
        global_mapping = (
            sources["glim"] / "src/glim/mapping/global_mapping.cpp"
        )
        global_mapping.write_text(
            global_mapping.read_text(encoding="utf-8").replace(
                "path + \"/traj_lidar.txt\"", "path + \"/renamed.txt\""
            ),
            encoding="utf-8",
        )

        def locked_head(source_root):
            return self.lock["components"][source_root.name]["commit"]

        with mock.patch.object(
            verifier, "_git_head", side_effect=locked_head
        ), mock.patch.object(
            verifier, "_git_submodules", return_value=[]
        ):
            with self.assertRaisesRegex(
                verifier.VerificationError, "source compatibility changed"
            ):
                verifier.seal_installation(
                    lock_path=self.lock_path,
                    workspace=workspace,
                    dependency_prefix=dependency_prefix,
                    config_root=config_root,
                    profile_name="cpu",
                    source_roots=sources,
                )


if __name__ == "__main__":
    unittest.main()
