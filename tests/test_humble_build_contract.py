import json
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class HumbleBuildContractTest(unittest.TestCase):
    def test_robot_dependencies_are_commit_locked(self):
        dependencies = ROOT / "dependencies"
        expected = {
            "unitree_sdk2.lock.json": "5ea10f3230e41c6ab62aa79f49f84afa685d84aa",
            "unitree_ros2.lock.json": "668d1ec5a05d1c38d3306bdca7d59f2ba3581a88",
            "small_gicp.lock.json": "8a2d3734f699c042db74ae61d295b0b928163526",
        }
        for name, commit in expected.items():
            payload = json.loads((dependencies / name).read_text())
            self.assertEqual(payload["commit"], commit)

    def test_build_uses_humble_and_only_official_unitree_go_overlay(self):
        script = (ROOT / "tools" / "build_humble_workspace.sh").read_text()
        self.assertIn('"$(uname -m)" = "aarch64"', script)
        self.assertIn('"${VERSION_ID:-}" = "22.04"', script)
        self.assertIn("/opt/ros/humble/setup.bash", script)
        self.assertIn('UNITREE_GO_ROOT="$UNITREE_ROS2_ROOT/cyclonedds_ws/src/unitree/unitree_go"', script)
        self.assertNotIn("unitree_api/package.xml", script)
        self.assertIn("-DDISTRO_ROS=humble", script)
        self.assertIn("colcon test-result", script)
        self.assertIn("--verbose", script)
        self.assertGreaterEqual(script.count("--merge-install"), 2)
        self.assertIn('--test-result-base "$TEST_RESULT_ROOT"', script)
        self.assertIn("--return-code-on-test-failure", script)
        self.assertIn("--packages-skip livox_ros_driver2", script)
        self.assertGreaterEqual(script.count("set +u"), 2)
        self.assertGreaterEqual(script.count("set -u"), 2)

    def test_motion_bridge_uses_installed_pinned_sdk_target(self):
        cmake = (ROOT / "src" / "go2_cmd_vel_bridge" / "CMakeLists.txt").read_text()
        self.assertIn("find_package(unitree_sdk2 2.0.0 EXACT REQUIRED CONFIG)", cmake)
        self.assertIn("unitree_sdk2", cmake)
        self.assertNotIn("third_party/unitree_sdk2_install", cmake)

    def test_dependency_installers_reuse_only_matching_lock_receipts(self):
        expected_receipts = {
            "install_unitree_sdk2.sh": "unitree_sdk2.commit",
            "install_small_gicp.sh": "small_gicp.commit",
            "install_livox_sdk2.sh": "livox_sdk2.source-sha256",
        }
        for script_name, receipt_name in expected_receipts.items():
            source = (ROOT / "tools" / script_name).read_text()
            self.assertIn("go2-dependency-locks", source, script_name)
            self.assertIn(receipt_name, source, script_name)
            self.assertIn('&& -f "$RECEIPT"', source, script_name)
            self.assertIn('mv -f "$RECEIPT.tmp" "$RECEIPT"', source, script_name)

    def test_livox_driver_has_a_canonical_ros2_manifest_and_single_sdk_build(self):
        driver = ROOT / "src" / "livox_ros_driver2"
        self.assertEqual(
            (driver / "package.xml").read_bytes(),
            (driver / "package_ROS2.xml").read_bytes(),
        )
        self.assertTrue((ROOT / "src" / "Livox-SDK2" / "COLCON_IGNORE").is_file())

    def test_map_manager_proprietary_license_has_a_repository_owned_gate(self):
        package_root = ROOT / "src" / "go2_map_manager"
        package = (package_root / "package.xml").read_text()
        self.assertIn("<license>Proprietary</license>", package)
        self.assertNotIn("TODO", package)
        self.assertNotIn("http://download.ros.org/schema", package)
        cmake = (package_root / "CMakeLists.txt").read_text()
        self.assertIn("set(ament_cmake_copyright_FOUND TRUE)", cmake)
        for relative_path in (
            "include/go2_map_manager/localization_core.hpp",
            "launch/continuous_map_localizer.launch.py",
            "src/calibrated_cloud_transformer.cpp",
            "src/continuous_map_localizer.cpp",
            "src/localization_registration_benchmark.cpp",
            "src/route_relocalizer.cpp",
            "src/submap_builder.cpp",
        ):
            first_line = (package_root / relative_path).read_text().splitlines()[0]
            self.assertEqual(first_line, "// Copyright 2026 GoGoGuard" if not relative_path.endswith(".py") else "# Copyright 2026 GoGoGuard")

    def test_legacy_python_packages_have_resolved_proprietary_metadata(self):
        for package_name in ("go2_fastlio_patrol", "go2_loop_backend"):
            package_root = ROOT / "src" / package_name
            package_text = (package_root / "package.xml").read_text()
            package = ET.fromstring(package_text)
            self.assertEqual(package.findtext("license"), "Proprietary")
            self.assertEqual(package.findtext("maintainer"), "GoGoGuard")
            self.assertEqual(package.findtext("version"), "0.1.0")
            self.assertNotIn("TODO", package_text)
            setup_text = (package_root / "setup.py").read_text()
            self.assertIn("version='0.1.0'", setup_text)
            self.assertIn("maintainer='GoGoGuard'", setup_text)
            self.assertIn("license='Proprietary'", setup_text)
            self.assertNotIn("TODO", setup_text)
            copyright_test = (
                package_root / "test" / "test_copyright.py"
            ).read_text()
            self.assertIn("root.findtext('license')", copyright_test)
            self.assertNotIn("ament_copyright.main", copyright_test)

    def test_repository_owned_manifests_are_offline_and_release_identified(self):
        package_names = (
            "go2_cmd_vel_bridge",
            "go2_fastlio_patrol",
            "go2_loop_backend",
            "go2_map_manager",
            "go2_mapping_capture",
            "go2_nav2_interfaces",
            "go2_nav2_runtime",
            "go2_site_ops",
            "go2_validation_runtime",
        )
        for package_name in package_names:
            package_text = (
                ROOT / "src" / package_name / "package.xml"
            ).read_text()
            root = ET.fromstring(package_text)
            self.assertEqual(root.findtext("version"), "0.1.0", package_name)
            self.assertEqual(root.findtext("maintainer"), "GoGoGuard", package_name)
            self.assertEqual(root.findtext("license"), "Proprietary", package_name)
            self.assertNotIn("download.ros.org/schema", package_text, package_name)
            self.assertNotIn("TODO", package_text, package_name)

    def test_runtime_defaults_to_humble_but_keeps_old_disk_compatible(self):
        environment = (ROOT / "scripts" / "env_common.sh").read_text()
        self.assertLess(environment.index("/opt/ros/humble/setup.bash"), environment.index("/opt/ros/foxy/setup.bash"))
        self.assertIn('humble|foxy)', environment)
        example = (ROOT / "deploy" / "systemd_user" / "go2_runtime.env.example").read_text()
        self.assertIn("GO2_ROS_DISTRO=humble", example)
        self.assertIn("GO2_DEPENDENCY_PREFIX=/opt/go2/deps", example)
        self.assertIn("GO2_MOUNT_CALIBRATION=/etc/go2/calibration/", example)

    def test_local_unitree_request_schema_matches_official_runtime_contract(self):
        messages = ROOT / "src" / "unitree_api" / "msg"
        self.assertEqual(
            (messages / "Request.msg").read_text().splitlines(),
            ["RequestHeader header", "string parameter", "uint8[] binary"],
        )
        self.assertEqual(
            (messages / "Response.msg").read_text().splitlines()[-1],
            "int8[] binary",
        )

    def test_robot_runtime_has_a_guarded_supported_installer(self):
        installer = (
            ROOT / "deploy" / "robot_humble" / "install_runtime.sh"
        ).read_text()
        self.assertIn('GO2_ROS_DISTRO:-}" = "humble"', installer)
        self.assertIn('GO2_MAP_STORE_ROOT:-}" = "/data/go2/maps"', installer)
        self.assertIn("install_runtime_release", installer)
        self.assertIn("go2_nav2_interfaces/srv/StartPatrol.srv", installer)
        self.assertIn("from go2_nav2_interfaces.srv import StartPatrol", installer)
        self.assertIn("GO2_MOUNT_CALIBRATION", installer)
        self.assertIn("GO2_SITE_CONSOLE_URL", installer)
        self.assertIn("GO2_SITE_CONSOLE_TOKEN_FILE", installer)
        self.assertIn("go2_site_ops.validate_calibration", installer)
        self.assertIn('--robot-id "$GO2_ROBOT_ID"', installer)
        self.assertIn('--sensor-id "$GO2_LIDAR_SENSOR_ID"', installer)
        self.assertIn("systemctl --user daemon-reload", installer)
        self.assertIn("go2-mapping-capture.service", installer)
        self.assertIn('"$(uname -m)" = "aarch64"', installer)
        self.assertIn('"${VERSION_ID:-}" = "22.04"', installer)
        self.assertIn("static_runtime_commissioning", installer)
        self.assertIn("unitree_safe_cmd_node", installer)
        self.assertIn("cmd_vel_udp_sender", installer)
        self.assertIn("libnav2_mppi_controller.so", installer)
        self.assertIn('ldd "$binary_path"', installer)
        self.assertIn("/data/go2/acceptance", installer)
        self.assertIn("/data/go2/runtime_logs", installer)
        self.assertIn("/data/go2/runtime_logs/ros", installer)
        self.assertIn("runtime_trace_recorder", installer)
        self.assertIn("runtime_diagnostics", installer)
        self.assertIn("localization_registration_benchmark", installer)
        self.assertIn("patrol_performance_monitor.py", installer)
        self.assertIn("disable go2-mapping-capture.service", installer)
        self.assertNotIn("enable --now", installer)
        self.assertIn('if [[ "$start_services" = 1 ]]', installer)
        self.assertIn("scripts/install_saas_autostart.sh", installer)
        self.assertIn('saas_install_mode="--install-only"', installer)
        self.assertIn('saas_install_mode="--enable"', installer)
        self.assertIn('saas_install_mode="--start"', installer)
        self.assertLess(
            installer.index(
                "systemctl --user restart go2-fastlio-base.service "
                "go2-active-map-runtime.service"
            ),
            installer.index(
                '"$repository_root/scripts/install_saas_autostart.sh" '
                '"$saas_install_mode"'
            ),
        )
        self.assertIn('set +u\nsource "$repository_root/install/setup.bash"\nset -u', installer)

    def test_new_python_ros_packages_declare_reproducible_build_and_runtime_dependencies(self):
        for package_name in (
            "go2_site_ops",
            "go2_nav2_runtime",
            "go2_fastlio_patrol",
            "go2_validation_runtime",
        ):
            root = ET.parse(ROOT / "src" / package_name / "package.xml").getroot()
            build_tools = {
                element.text for element in root.findall("buildtool_depend")
            }
            self.assertIn("ament_python", build_tools, package_name)
        validation = ET.parse(
            ROOT / "src" / "go2_validation_runtime" / "package.xml"
        ).getroot()
        runtime_dependencies = {
            element.text for element in validation.findall("exec_depend")
        }
        self.assertIn("std_srvs", runtime_dependencies)


if __name__ == "__main__":
    unittest.main()
