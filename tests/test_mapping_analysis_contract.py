import unittest
import sys
import tempfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import verify_mapping_analysis as verifier  # noqa: E402


class MappingAnalysisContractTest(unittest.TestCase):
    def test_native_extractor_uses_rosbag_glim_trajectory_and_octomap_rays(self):
        source = (
            ROOT
            / "services"
            / "go2_mapping_pipeline"
            / "native"
            / "go2_mapping_analysis"
            / "src"
            / "stability_observation_extractor.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("rosbag2_cpp::Reader", source)
        self.assertIn("traj", source)
        self.assertIn("computeDiscreteUpdate", source)
        self.assertIn("bagFileSetHash", source)
        self.assertIn("trajectorySha256", source)
        self.assertIn("minimum_pass_scans", source)
        self.assertIn("--comparison-cloud-root", source)
        self.assertIn("ComparisonCloudSpool", source)
        self.assertIn("RegisteredScanSpool", source)
        self.assertIn("--registered-scan-root", source)
        self.assertIn("DATA binary", source)
        self.assertIn("format binary_little_endian 1.0", source)
        self.assertIn("comment frame map", source)
        self.assertNotIn("dynamic_map_filter.py", source)

    def test_mapping_host_native_package_is_not_in_robot_workspace(self):
        self.assertFalse((ROOT / "src" / "go2_mapping_analysis").exists())
        self.assertTrue(
            (
                ROOT
                / "services"
                / "go2_mapping_pipeline"
                / "native"
                / "go2_mapping_analysis"
                / "package.xml"
            ).is_file()
        )

    def test_build_is_atomic_fail_closed_and_startup_verified(self):
        builder = (ROOT / "tools/build_mapping_analysis.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("mktemp -d", builder)
        self.assertIn("refusing to overwrite", builder)
        self.assertIn("verify_mapping_analysis.py", builder)
        self.assertIn("--runtime-probe", builder)
        startup = (
            ROOT / "deploy/mapping_host/run_acquisition_worker.sh"
        ).read_text(encoding="utf-8")
        verify_index = startup.index("verify_mapping_analysis.py")
        worker_index = startup.index("run-acquisition-worker")
        self.assertLess(verify_index, worker_index)

    def test_receipt_rejects_source_and_executable_mutation(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source_root = root / "native"
            package = source_root / "go2_mapping_analysis"
            (package / "src").mkdir(parents=True)
            for name in ("CMakeLists.txt", "package.xml"):
                (package / name).write_text(name + "\n", encoding="utf-8")
            source = package / "src/stability_observation_extractor.cpp"
            source.write_text("int main() { return 0; }\n", encoding="utf-8")
            workspace = root / "workspace"
            executable = workspace / verifier.EXECUTABLE_RELATIVE
            executable.parent.mkdir(parents=True)
            executable.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            executable.chmod(0o755)

            verifier.seal_installation(
                source_root=source_root,
                workspace=workspace,
            )
            result = verifier.verify_installation(
                source_root=source_root,
                workspace=workspace,
            )
            self.assertTrue(result["verified"])

            executable.write_text("#!/bin/sh\nexit 1\n", encoding="utf-8")
            with self.assertRaisesRegex(
                verifier.MappingAnalysisError, "executable changed"
            ):
                verifier.verify_installation(
                    source_root=source_root,
                    workspace=workspace,
                )


if __name__ == "__main__":
    unittest.main()
