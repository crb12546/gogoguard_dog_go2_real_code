import ast
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class MappingCaptureContractTest(unittest.TestCase):
    def test_mapping_driver_uses_timestamped_pointcloud2_on_dedicated_topics(self):
        launch_path = (
            ROOT
            / "src"
            / "go2_mapping_capture"
            / "launch"
            / "mid360_mapping_capture.launch.py"
        )
        source = launch_path.read_text(encoding="utf-8")
        ast.parse(source)
        self.assertIn('"xfer_format": 0', source)
        self.assertNotIn('"xfer_format": 1', source)
        self.assertIn('("/livox/lidar", "/mapping/livox/lidar")', source)
        self.assertIn('("/livox/imu", "/mapping/livox/imu")', source)
        self.assertIn('"frame_id": "lidar_link"', source)
        self.assertIn('"imu_frame_id": "lidar_imu"', source)
        self.assertIn('"rviz": "false"', source)
        self.assertIn("PythonLaunchDescriptionSource", source)
        self.assertIn('executable="site_console_capture_adapter"', source)

    def test_recorder_refuses_wrong_topic_types_and_requires_explicit_output(self):
        script = (
            ROOT
            / "services"
            / "go2_mapping_pipeline"
            / "tools"
            / "record_mapping_session.sh"
        ).read_text(encoding="utf-8")
        self.assertIn("ABSOLUTE_BAG_OUTPUT_DIRECTORY", script)
        self.assertIn('sensor_msgs/msg/PointCloud2', script)
        self.assertIn('sensor_msgs/msg/Imu', script)
        self.assertIn('std_msgs/msg/String', script)
        self.assertIn('/mapping/acquisition_pass', script)
        self.assertIn('[[ -e "${bag_output}" || -L "${bag_output}" ]]', script)
        self.assertNotIn("\n  /livox/lidar \\\n", script)

    def test_capture_adapter_publishes_a_pass_marker_for_every_raw_scan(self):
        source = (
            ROOT
            / "src"
            / "go2_site_ops"
            / "go2_site_ops"
            / "site_console_capture_adapter.py"
        ).read_text(encoding="utf-8")
        ast.parse(source)
        self.assertIn('"/mapping/acquisition_pass"', source)
        self.assertIn("self.pass_publisher.publish(marker)", source)
        self.assertIn('"passId": self.current_pass_id', source)
        self.assertIn('"previewPoints": [[point[0], point[1], point[2]]', source)
        self.assertIn('"previewFrame": message.header.frame_id', source)
        self.assertIn('"sourcePointCount": int(message.width) * int(message.height)', source)

    def test_robot_mapping_mode_is_exclusive_and_operator_requested(self):
        unit = (
            ROOT / "deploy" / "systemd_user" / "go2-mapping-capture.service"
        ).read_text(encoding="utf-8")
        control = (ROOT / "scripts" / "control_mapping_mode.sh").read_text(
            encoding="utf-8"
        )
        bringup = (ROOT / "scripts" / "mapping_capture_bringup.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn(
            "Conflicts=go2-fastlio-base.service go2-active-map-runtime.service",
            unit,
        )
        self.assertNotIn("[Install]", unit)
        self.assertIn("systemctl --user start go2-mapping-capture.service", control)
        self.assertIn(
            "systemctl --user start go2-fastlio-base.service go2-active-map-runtime.service",
            control,
        )
        self.assertIn("GO2_SITE_CONSOLE_URL must point", bringup)
        self.assertIn("GO2_SITE_CONSOLE_TOKEN_FILE is required", bringup)
        self.assertIn('console_token_file:="${GO2_SITE_CONSOLE_TOKEN_FILE}"', bringup)
        self.assertNotIn("cmd_vel", bringup)

    def test_production_recording_is_robot_local_persistent_and_forensic(self):
        recorder = (ROOT / "scripts/robot_mapping_recorder.py").read_text(
            encoding="utf-8"
        )
        worker = (
            ROOT
            / "services/go2_mapping_pipeline/go2_mapping_pipeline/remote_recorder.py"
        ).read_text(encoding="utf-8")
        self.assertIn("go2.robot_capture_bag_diagnostics.v1", recorder)
        self.assertIn("system_metrics.jsonl", recorder)
        self.assertIn("maximumGapS", recorder)
        self.assertIn("topic_snapshot_start.json", recorder)
        self.assertIn("host_snapshot_start.json", recorder)
        self.assertIn("robot_authoritative = True", worker)
        self.assertIn("--partial-dir=.rsync-partial", worker)
        self.assertIn("StrictHostKeyChecking=yes", worker)


if __name__ == "__main__":
    unittest.main()
