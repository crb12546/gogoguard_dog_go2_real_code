import json
import subprocess
import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
for dependency_root in (PIPELINE_ROOT, SITE_OPS_ROOT):
    if str(dependency_root) not in sys.path:
        sys.path.insert(0, str(dependency_root))

from go2_mapping_pipeline.mapping_mode import (  # noqa: E402
    MappingModeError,
    REQUIRED_MAPPING_TOPICS,
    SshRobotMappingModeController,
)


class FakeCommandRunner:
    def __init__(self):
        self.commands = []

    def __call__(self, command, **_kwargs):
        self.commands.append(list(command))
        if command[0] == "ssh":
            action = command[-1].split()[-1]
            receipt = {
                "schema": "go2.robot_mapping_mode.v1",
                "action": action,
                "mappingActive": action == "enter",
                "baseActive": action == "exit",
                "runtimeActive": action == "exit",
            }
            return subprocess.CompletedProcess(
                command, 0, stdout=json.dumps(receipt) + "\n", stderr=""
            )
        topic = command[-1]
        if "echo" in command:
            samples = {
                "/mapping/livox/lidar": """header:
  stamp:
    sec: 100
    nanosec: 0
  frame_id: lidar_link
height: 1
width: 100
fields: '<sequence type: sensor_msgs/msg/PointField, length: 7>'
is_bigendian: false
point_step: 26
row_step: 2600
data: '<sequence type: uint8, length: 2600>'
is_dense: true
""",
                "/mapping/livox/imu": """header:
  stamp:
    sec: 100
    nanosec: 0
  frame_id: lidar_imu
angular_velocity:
  x: 0.0
  y: 0.0
  z: 0.0
linear_acceleration:
  x: 0.01
  y: -0.02
  z: 0.999
""",
                "/mapping/acquisition_pass": "data: pass-01\n",
                "/Odometry": """header:
  stamp:
    sec: 100
    nanosec: 0
  frame_id: odom
child_frame_id: base_link
""",
            }
            return subprocess.CompletedProcess(
                command,
                0,
                stdout=samples[topic],
                stderr="",
            )
        return subprocess.CompletedProcess(
            command,
            0,
            stdout=REQUIRED_MAPPING_TOPICS[topic] + "\n",
            stderr="",
        )


class MappingModeControllerTest(unittest.TestCase):
    def test_enter_uses_pinned_host_check_and_proves_every_topic(self):
        runner = FakeCommandRunner()
        controller = SshRobotMappingModeController(
            robot_host="192.168.123.18",
            robot_user="unitree",
            ros2_executable="/bin/echo",
            ready_timeout_s=15.0,
            command_runner=runner,
        )
        result = controller.enter()
        ssh = runner.commands[0]
        self.assertIn("StrictHostKeyChecking=yes", ssh)
        self.assertIn("BatchMode=yes", ssh)
        self.assertIn("/dev/null", ssh)
        self.assertIn("PasswordAuthentication=no", ssh)
        self.assertIn("IdentitiesOnly=yes", ssh)
        self.assertNotIn("StrictHostKeyChecking=no", ssh)
        self.assertEqual(result["topics"], REQUIRED_MAPPING_TOPICS)
        self.assertEqual(
            {
                topic: evidence["sampleCount"]
                for topic, evidence in result["activity"].items()
            },
            {topic: 2 for topic in REQUIRED_MAPPING_TOPICS},
        )
        self.assertTrue(result["semantics"]["passed"])
        self.assertEqual(result["semantics"]["imuAccelerationUnit"], "g")
        self.assertEqual(result["semantics"]["lidarFrame"], "lidar_link")
        self.assertEqual(result["semantics"]["lidarPointStep"], 26)
        self.assertEqual(result["semantics"]["odometryChildFrame"], "base_link")
        observed_topics = {
            command[-1]
            for command in runner.commands
            if command[0] != "ssh" and "type" in command
        }
        self.assertEqual(observed_topics, set(REQUIRED_MAPPING_TOPICS))
        activity_topics = [
            command[-1]
            for command in runner.commands
            if command[0] != "ssh" and "echo" in command
        ]
        self.assertEqual(activity_topics.count("/mapping/livox/lidar"), 2)
        self.assertEqual(set(activity_topics), set(REQUIRED_MAPPING_TOPICS))

    def test_enter_rejects_daily_runtime_left_active(self):
        class BadReceiptRunner(FakeCommandRunner):
            def __call__(self, command, **kwargs):
                completed = super().__call__(command, **kwargs)
                if command[0] == "ssh" and command[-1].endswith(" enter"):
                    value = json.loads(completed.stdout)
                    value["runtimeActive"] = True
                    completed.stdout = json.dumps(value) + "\n"
                return completed

        controller = SshRobotMappingModeController(
            robot_host="go2-field.local",
            ros2_executable="/bin/echo",
            ready_timeout_s=15.0,
            command_runner=BadReceiptRunner(),
        )
        with self.assertRaisesRegex(MappingModeError, "daily runtime remained active"):
            controller.enter()

    def test_exit_requires_daily_sensing_to_be_restored(self):
        runner = FakeCommandRunner()
        controller = SshRobotMappingModeController(
            robot_host="go2-field.local",
            ros2_executable="/bin/echo",
            ready_timeout_s=15.0,
            command_runner=runner,
        )
        result = controller.exit()
        self.assertEqual(result["robotReceipt"]["baseActive"], True)
        self.assertTrue(runner.commands[0][-1].endswith(" exit"))

    def test_enter_rejects_imu_already_converted_to_metres_per_second_squared(self):
        class ConvertedImuRunner(FakeCommandRunner):
            def __call__(self, command, **kwargs):
                completed = super().__call__(command, **kwargs)
                if (
                    command[0] != "ssh"
                    and "echo" in command
                    and command[-1] == "/mapping/livox/imu"
                ):
                    completed.stdout = completed.stdout.replace(
                        "z: 0.999", "z: 9.80665"
                    )
                return completed

        controller = SshRobotMappingModeController(
            robot_host="go2-field.local",
            ros2_executable="/bin/echo",
            ready_timeout_s=15.0,
            command_runner=ConvertedImuRunner(),
        )
        with self.assertRaisesRegex(MappingModeError, "not Livox g units"):
            controller.enter()

    def test_enter_rejects_wrong_coordinate_frames(self):
        class WrongFrameRunner(FakeCommandRunner):
            def __call__(self, command, **kwargs):
                completed = super().__call__(command, **kwargs)
                if (
                    command[0] != "ssh"
                    and "echo" in command
                    and command[-1] == "/Odometry"
                ):
                    completed.stdout = completed.stdout.replace(
                        "child_frame_id: base_link",
                        "child_frame_id: lidar_link",
                    )
                return completed

        controller = SshRobotMappingModeController(
            robot_host="go2-field.local",
            ros2_executable="/bin/echo",
            ready_timeout_s=15.0,
            command_runner=WrongFrameRunner(),
        )
        with self.assertRaisesRegex(MappingModeError, "odom -> base_link"):
            controller.enter()

    def test_enter_rejects_pointcloud_without_pointxyzrtlt_layout(self):
        class WrongPointLayoutRunner(FakeCommandRunner):
            def __call__(self, command, **kwargs):
                completed = super().__call__(command, **kwargs)
                if (
                    command[0] != "ssh"
                    and "echo" in command
                    and command[-1] == "/mapping/livox/lidar"
                ):
                    completed.stdout = completed.stdout.replace(
                        "point_step: 26", "point_step: 16"
                    ).replace("row_step: 2600", "row_step: 1600")
                return completed

        controller = SshRobotMappingModeController(
            robot_host="go2-field.local",
            ros2_executable="/bin/echo",
            ready_timeout_s=15.0,
            command_runner=WrongPointLayoutRunner(),
        )
        with self.assertRaisesRegex(MappingModeError, "PointXYZRTLT"):
            controller.enter()

    def test_remote_identity_and_command_are_not_shell_inputs(self):
        with self.assertRaises(MappingModeError):
            SshRobotMappingModeController(
                robot_host="go2; reboot",
                ros2_executable="/bin/echo",
                ready_timeout_s=15.0,
                command_runner=FakeCommandRunner(),
            )
        with self.assertRaises(MappingModeError):
            SshRobotMappingModeController(
                robot_host="go2.local",
                robot_command="relative/control.sh",
                ros2_executable="/bin/echo",
                ready_timeout_s=15.0,
                command_runner=FakeCommandRunner(),
            )


if __name__ == "__main__":
    unittest.main()
