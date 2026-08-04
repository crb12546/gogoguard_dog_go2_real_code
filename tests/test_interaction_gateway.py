import sys
import unittest
import importlib.util
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace


ROOT = Path(__file__).resolve().parents[1]
SERVICE_ROOT = ROOT / "services" / "go2_interaction_gateway"
if str(SERVICE_ROOT) not in sys.path:
    sys.path.insert(0, str(SERVICE_ROOT))

from go2_interaction_gateway.application import InteractionApplication  # noqa: E402
from go2_interaction_gateway.camera import CameraController, DryRunCommandRunner  # noqa: E402
from go2_interaction_gateway.contracts import InteractionError  # noqa: E402
from go2_interaction_gateway.voice import DryRunVoiceDriver, UnitreeVoiceCliDriver  # noqa: E402


class InteractionGatewayTests(unittest.TestCase):
    def setUp(self):
        self.runner = DryRunCommandRunner()
        self.camera = CameraController(
            self.runner,
            gcu_script=ROOT / "scripts" / "z1pro_gcu_control.py",
            preset_script=ROOT / "scripts" / "go2_camera_preset.sh",
            capture_script=ROOT / "scripts" / "go2_camera_capture.sh",
        )
        self.voice = DryRunVoiceDriver()
        self.application = InteractionApplication(self.camera, self.voice)

    def test_camera_exposes_all_verified_gcu_controls(self):
        actions = set(self.camera.capabilities()["actions"])
        self.assertTrue(
            {
                "probe",
                "home",
                "angle",
                "euler",
                "rate",
                "photo",
                "record_toggle",
                "zoom_in",
                "zoom_out",
                "zoom_stop",
                "zoom_set",
                "track_exit",
                "preset",
                "snapshot",
                "track_start",
                "point_move",
                "osd_coordinate",
                "image_auto_flip",
                "timezone",
                "osd",
                "target_detection",
            }.issubset(actions)
        )
        self.assertNotIn("focus", actions)
        self.assertIn("focus", self.camera.capabilities()["unsupportedActions"])
        self.assertEqual(self.camera.capabilities()["limits"]["zoom"], [1.0, 6.0])

    def test_camera_parameters_become_an_argv_and_cannot_inject_a_shell(self):
        result = self.application.camera_command(
            {"action": "angle", "params": {"roll": 1, "pitch": -10, "yaw": 25}}
        )
        self.assertTrue(result["ok"])
        argv, _ = self.runner.calls[-1]
        self.assertEqual(argv[1], "angle")
        self.assertEqual(argv[-1], "25.0")
        with self.assertRaisesRegex(InteractionError, "yaw"):
            self.application.camera_command(
                {"action": "angle", "params": {"yaw": "0; touch /tmp/injected"}}
            )

    def test_rate_jog_is_bounded_and_always_sends_a_zero_stop(self):
        self.application.camera_command(
            {"action": "rate", "params": {"yaw": 20, "duration": 0.1}}
        )
        first, second = self.runner.calls[-2:]
        self.assertIn("--repeat", first[0])
        self.assertEqual(first[0][first[0].index("--repeat") + 1], "2")
        self.assertEqual(
            second[0][-6:], ["--roll", "0", "--pitch", "0", "--yaw", "0"]
        )

    def test_large_rear_preset_keeps_the_existing_hardware_gate(self):
        self.application.camera_command(
            {"action": "preset", "params": {"preset": "rear"}}
        )
        argv, _ = self.runner.calls[-1]
        self.assertEqual(argv, [str(ROOT / "scripts" / "go2_camera_preset.sh"), "rear"])

    def test_tracking_and_point_move_use_normalized_image_coordinates(self):
        tracked = self.application.camera_command(
            {
                "action": "track_start",
                "params": {"x0": 0.2, "y0": 0.25, "x1": 0.7, "y1": 0.8},
            }
        )
        self.assertEqual(tracked["data"]["box"], [0.2, 0.25, 0.7, 0.8])
        argv, _ = self.runner.calls[-1]
        self.assertEqual(argv[1], "track-start")

        moved = self.application.camera_command(
            {"action": "point_move", "params": {"x": 0.75, "y": 0.4}}
        )
        self.assertEqual(moved["data"]["x"], 0.75)
        with self.assertRaisesRegex(InteractionError, "跟踪框"):
            self.application.camera_command(
                {
                    "action": "track_start",
                    "params": {"x0": 0.5, "y0": 0.5, "x1": 0.49, "y1": 0.8},
                }
            )

    def test_z1pro_specific_settings_are_allow_listed(self):
        for action, params in (
            ("target_detection", {"enabled": True}),
            ("image_auto_flip", {"enabled": False}),
            ("osd", {"enabled": True}),
            ("osd_coordinate", {"source": "target"}),
            ("timezone", {"timezone": 8}),
        ):
            self.assertTrue(
                self.application.camera_command({"action": action, "params": params})["ok"]
            )

        with self.assertRaisesRegex(InteractionError, "6"):
            self.application.camera_command(
                {"action": "zoom_set", "params": {"zoom": 6.1}}
            )

    def test_voice_surface_validates_text_volume_and_pcm(self):
        spoken = self.application.voice_say({"text": "请注意安全", "speakerId": 0})
        self.assertEqual(spoken["action"], "say")
        volume = self.application.voice_set_volume({"volume": 75})
        self.assertEqual(volume["data"]["volume"], 75)
        pcm = self.application.voice_play_pcm(b"\x00\x00" * 640, "turn-001")
        self.assertEqual(pcm["data"]["bytes"], 1280)

        with self.assertRaisesRegex(InteractionError, "500"):
            self.application.voice_say({"text": "声" * 501})
        with self.assertRaisesRegex(InteractionError, "0 到 100"):
            self.application.voice_set_volume({"volume": 101})
        with self.assertRaisesRegex(InteractionError, "偶数"):
            self.application.voice_play_pcm(b"\x00", "turn-002")
        with self.assertRaisesRegex(InteractionError, "streamId"):
            self.application.voice_play_pcm(b"\x00\x00", "bad/id")

    def test_status_distinguishes_simulation_and_keeps_audit(self):
        self.application.camera_command({"action": "probe", "params": {}})
        self.application.voice_stop()
        snapshot = self.application.status()
        self.assertEqual(snapshot["schema"], "go2.interaction_snapshot.v1")
        self.assertEqual(snapshot["mode"], "simulation")
        self.assertFalse(snapshot["camera"]["hardware"])
        self.assertFalse(snapshot["voice"]["hardware"])
        self.assertEqual([event["target"] for event in snapshot["audit"]], ["camera", "voice"])

    def test_robot_deployment_uses_a_dedicated_non_motion_service(self):
        unit = (ROOT / "deploy" / "systemd_user" / "go2-interaction-gateway.service").read_text()
        installer = (ROOT / "deploy" / "robot_humble" / "install_runtime.sh").read_text()
        cmake = (ROOT / "src" / "go2_cmd_vel_bridge" / "CMakeLists.txt").read_text()
        helper = (ROOT / "src" / "go2_cmd_vel_bridge" / "src" / "go2_voice_control.cpp").read_text()

        self.assertIn("--host 127.0.0.1", unit)
        self.assertIn("go2-interaction-gateway.service", installer)
        self.assertIn("go2_voice_control", cmake)
        self.assertIn("AudioClient client", helper)
        self.assertIn('kAppName = "gogoguard"', helper)
        forbidden = ("cmd_vel", "SportClient", "Move(", "StandUp(", "BalanceStand(")
        for token in forbidden:
            self.assertNotIn(token, unit + helper)

    def test_hardware_voice_driver_uses_locked_helper_without_a_shell(self):
        driver = UnitreeVoiceCliDriver(
            executable=Path("/opt/go2/go2_voice_control"), network_interface="eth0"
        )
        completed = SimpleNamespace(returncode=0, stdout=b"VOLUME=72\nVOICE_COMMAND_OK\n", stderr=b"")
        with patch("go2_interaction_gateway.voice.subprocess.run", return_value=completed) as run:
            self.assertEqual(driver.get_volume(), 72)
            self.assertEqual(driver.get_volume(), 72)
            said = driver.say("巡检中，请注意安全", 0)

        self.assertTrue(said.ok)
        self.assertEqual(run.call_count, 2)
        self.assertEqual(
            run.call_args.args[0],
            ["/opt/go2/go2_voice_control", "eth0", "say", "0", "巡检中，请注意安全"],
        )
        self.assertNotIn("shell", run.call_args.kwargs)

    def test_gcu_tracking_packets_match_the_vendor_parameter_order(self):
        script = ROOT / "scripts" / "z1pro_gcu_control.py"
        spec = importlib.util.spec_from_file_location("z1pro_gcu_control_test", script)
        self.assertIsNotNone(spec)
        self.assertIsNotNone(spec.loader)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)

        exited = module.command_packet(SimpleNamespace(command="track-exit"))
        self.assertEqual(exited[69], 0x17)
        self.assertEqual(exited[70:80], b"\x01\x00" + b"\x00" * 8)

        started = module.command_packet(
            SimpleNamespace(command="track-start", x0=0.1, y0=0.2, x1=0.7, y1=0.8)
        )
        self.assertEqual(started[69], 0x17)
        self.assertEqual(started[70:72], b"\x01\x01")
        self.assertEqual(started[72:80], b"\xe8\x03\xd0\x07\x58\x1b\x40\x1f")


if __name__ == "__main__":
    unittest.main()
