import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CLOUD = ROOT / "deploy" / "cloud_mapping_worker"


class CloudMappingWorkerDeploymentContractTest(unittest.TestCase):
    def test_bootstrap_is_noble_jazzy_and_requires_real_data_disk(self):
        source = (CLOUD / "bootstrap_host.sh").read_text(encoding="utf-8")
        self.assertIn('VERSION_ID:-}" != "24.04"', source)
        self.assertIn("mountpoint -q \"$DATA_ROOT\"", source)
        self.assertIn("ros2-apt-source_1.2.0.noble_all.deb", source)
        self.assertIn("ROS_APT_SOURCE_SHA256", source)
        self.assertIn("https://mirrors.aliyun.com/ros2/ubuntu", source)
        self.assertIn("/opt/ros/jazzy/setup.bash", source)
        self.assertIn("SWAP_SIZE_GIB=\"16\"", source)

    def test_cloud_packages_do_not_install_humble_or_robot_runtime(self):
        packages = set(
            (CLOUD / "apt-packages.txt").read_text(encoding="utf-8").splitlines()
        )
        expected = {
            "ros-jazzy-ros-base",
            "ros-jazzy-rosbag2",
            "ros-jazzy-rosbag2-storage-mcap",
            "ros-jazzy-rmw-cyclonedds-cpp",
            "liboctomap-dev",
        }
        self.assertTrue(expected.issubset(packages))
        self.assertFalse(any(item.startswith("ros-humble-") for item in packages))
        self.assertNotIn("unitree_sdk2", "\n".join(packages))

    def test_cloud_deployment_has_no_public_or_robot_service(self):
        readme = (CLOUD / "README.md").read_text(encoding="utf-8")
        self.assertIn("never opens ROS DDS or robot SSH", readme)
        self.assertIn("Gogoguard SaaS remains the authenticated gateway", readme)

    def test_cloud_runner_preserves_ros_python_and_refuses_root(self):
        source = (CLOUD / "run_pipeline.sh").read_text(encoding="utf-8")
        self.assertIn('"$(id -u)" -eq 0', source)
        self.assertIn('export HOME="$SERVICE_HOME"', source)
        self.assertIn('cd "$SERVICE_HOME"', source)
        self.assertIn("verify_mapping_python.py", source)
        self.assertIn("mapping_python_cp312_x86_64.txt", source)
        self.assertIn("--python-prefix 3.12.", source)
        self.assertIn("source \"$ROS_SETUP\"", source)
        self.assertIn("source \"$GLIM_SETUP\"", source)
        self.assertIn('export PYTHONPATH="${PIPELINE_PACKAGE}:${SITE_OPS_PACKAGE}:${PYTHONPATH:-}"', source)
        self.assertIn('! -x "${MAPPING_PYTHON_ROOT}/bin/python"', source)
        self.assertIn('exec "${MAPPING_PYTHON_ROOT}/bin/python"', source)
        self.assertIn("geospatial_noble.lock.json", source)
        self.assertIn("verify_geospatial_environment.py", source)
        self.assertIn("verify_potree_converter.py", source)
        self.assertIn('produce-review-artifacts)', source)
        self.assertIn('--pdal "${GEOSPATIAL_ROOT}/bin/pdal"', source)
        self.assertIn(
            '--potree-converter "${POTREE_CONVERTER_ROOT}/bin/PotreeConverter"',
            source,
        )
        self.assertIn('--xvfb-run /usr/bin/xvfb-run', source)


if __name__ == "__main__":
    unittest.main()
