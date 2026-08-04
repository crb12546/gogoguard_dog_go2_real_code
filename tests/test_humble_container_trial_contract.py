from __future__ import annotations

import ast
import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
DOCKERFILE = ROOT / "deploy" / "robot_humble" / "Dockerfile.trial"
PROBE = ROOT / "deploy" / "robot_humble" / "humble_graph_probe.py"
RUNNER = ROOT / "tools" / "run_humble_container_trial.sh"
BUILD_DOCKERFILE = ROOT / "deploy" / "robot_humble" / "Dockerfile.build-trial"
BUILD_RUNNER = ROOT / "tools" / "run_humble_container_build_trial.sh"
LIVE_SOURCE_RUNNER = ROOT / "tools" / "run_humble_live_source_trial.sh"
MAPPING_BAG_SMOKE_RUNNER = ROOT / "tools" / "run_humble_mapping_bag_smoke.sh"


class HumbleContainerTrialContractTest(unittest.TestCase):
    def test_container_is_humble_with_cyclonedds(self) -> None:
        text = DOCKERFILE.read_text(encoding="utf-8")
        self.assertIn("humble-ros-base-jammy", text)
        self.assertIn("ros-humble-rmw-cyclonedds-cpp", text)
        self.assertIn("RMW_IMPLEMENTATION=rmw_cyclonedds_cpp", text)

    def test_probe_has_no_ros_publish_subscribe_or_service_surface(self) -> None:
        tree = ast.parse(PROBE.read_text(encoding="utf-8"))
        called_attributes = {
            node.func.attr
            for node in ast.walk(tree)
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
        }
        self.assertTrue(
            {
                "create_publisher",
                "create_subscription",
                "create_client",
                "create_service",
            }.isdisjoint(called_attributes)
        )
        self.assertIn("unitree_go/msg/SportModeState", PROBE.read_text(encoding="utf-8"))

    def test_runner_removes_linux_privileges_and_keeps_root_read_only(self) -> None:
        text = RUNNER.read_text(encoding="utf-8")
        for required in (
            "--network host",
            "--read-only",
            "--cap-drop ALL",
            "--security-opt no-new-privileges",
            "--rm",
        ):
            self.assertIn(required, text)
        self.assertNotIn("--privileged", text)
        self.assertNotIn("/var/run/docker.sock", text)

    def test_build_image_installs_the_exact_declared_robot_packages(self) -> None:
        text = BUILD_DOCKERFILE.read_text(encoding="utf-8")
        self.assertIn("COPY deploy/robot_humble/apt-packages.txt", text)
        self.assertIn("xargs -r -a /tmp/go2-apt-packages.txt", text)
        self.assertIn("RMW_IMPLEMENTATION=rmw_cyclonedds_cpp", text)

    def test_build_trial_does_not_share_the_robot_host_network_namespace(self) -> None:
        text = BUILD_RUNNER.read_text(encoding="utf-8")
        for required in (
            "--network bridge",
            "--read-only",
            "--cap-drop ALL",
            "--security-opt no-new-privileges",
            "tools/build_humble_workspace.sh",
        ):
            self.assertIn(required, text)
        self.assertNotIn("--network host", text)
        self.assertNotIn("--privileged", text)
        self.assertNotIn("/var/run/docker.sock", text)
        self.assertIn("refusing non-git Unitree source state", text)
        self.assertIn("${SUDO_UID:-$(id -u)}", text)

    def test_live_source_trial_is_guarded_and_restores_saas(self) -> None:
        text = LIVE_SOURCE_RUNNER.read_text(encoding="utf-8")
        self.assertIn('systemctl stop "$SAAS_SERVICE"', text)
        self.assertIn("trap restore_trial EXIT", text)
        self.assertIn('systemctl start "$SAAS_SERVICE"', text)
        self.assertIn("wait_for_saas_state active", text)
        self.assertIn("/trial/dependencies/lib", text)
        self.assertIn("--network host", text)
        self.assertIn("--read-only", text)
        self.assertIn("--cap-drop ALL", text)
        self.assertIn("--source-only", text)
        self.assertIn("--mapping-source-only", text)
        self.assertIn("-p xfer_format:=0", text)
        self.assertIn("/mapping/livox/lidar", text)
        self.assertIn('"$TRIAL_DURATION_S" = "6"', text)
        self.assertIn('"$TRIAL_DURATION_S" = "30"', text)
        self.assertIn('--duration-s "$GO2_TRIAL_DURATION_S"', text)
        self.assertNotIn("--device", text)
        self.assertNotIn("create_publisher", text)

    def test_mapping_bag_smoke_is_zero_motion_guarded_and_auditable(self) -> None:
        text = MAPPING_BAG_SMOKE_RUNNER.read_text(encoding="utf-8")
        for required in (
            'systemctl stop "$SAAS_SERVICE"',
            "trap restore_capture EXIT",
            'systemctl start "$SAAS_SERVICE"',
            "wait_for_saas_state active",
            "--network host",
            "--read-only",
            "--cap-drop ALL",
            "--security-opt no-new-privileges",
            "probe_sensor_stack.py",
            "--mapping-source-only",
            "ros2 bag record",
            "/mapping/livox/lidar",
            "/mapping/livox/imu",
            '"productionMapEligible": False',
            '"motionAuthorized": False',
            "sensorSafetyReceiptSha256",
            "ros2 bag info",
        ):
            self.assertIn(required, text)
        self.assertNotIn("--privileged", text)
        self.assertNotIn("--device", text)
        self.assertNotIn("ros2 topic pub", text)
        self.assertNotIn("ros2 service call", text)
        self.assertNotIn("/var/run/docker.sock", text)
        self.assertIn('recording_file="$(find "$capture_path"', text)
        self.assertLess(
            text.index('[[ -n "${recording_file:-}" ]]'),
            text.index("python3 /workspace/tools/probe_sensor_stack.py"),
        )
        self.assertGreater(
            text.index('test -f "$capture_path/metadata.yaml"'),
            text.index("python3 /workspace/tools/probe_sensor_stack.py"),
        )


if __name__ == "__main__":
    unittest.main()
