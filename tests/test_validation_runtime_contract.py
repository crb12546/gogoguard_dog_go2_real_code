import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class ValidationRuntimeContractTest(unittest.TestCase):
    def setUp(self):
        package = ROOT / "src" / "go2_validation_runtime"
        self.launch = (
            package / "launch" / "validation_trace_recorder.launch.py"
        ).read_text(encoding="utf-8")
        self.recorder = (
            package
            / "go2_validation_runtime"
            / "validation_trace_recorder.py"
        ).read_text(encoding="utf-8")
        self.adapter = (
            package
            / "go2_validation_runtime"
            / "validation_safety_adapter.py"
        ).read_text(encoding="utf-8")
        self.runtime_launch = (
            ROOT
            / "src"
            / "go2_nav2_runtime"
            / "launch"
            / "active_map_patrol.launch.py"
        ).read_text(encoding="utf-8")
        self.suite_launch = (
            package / "launch" / "validation_suite.launch.py"
        ).read_text(encoding="utf-8")
        self.runner = (
            package / "go2_validation_runtime" / "validation_suite_runner.py"
        ).read_text(encoding="utf-8")
        self.fast_start = (
            package / "go2_validation_runtime" / "fast_start_commissioning.py"
        ).read_text(encoding="utf-8")

    def test_gate_fixture_uses_isolated_inputs_and_outputs(self):
        for topic in (
            "/validation/input/patrol_cmd",
            "/validation/input/cloud_body",
            "/validation/input/localization_status",
            "/validation/input/motion_authorized",
            "/validation/fixture/cmd_vel",
            "/validation/fixture/safety/status",
        ):
            self.assertIn(topic, self.launch)
        self.assertIn("GATE_FIXTURE_SAFETY", self.recorder)
        self.assertIn("FULL_STACK_SAFETY", self.recorder)
        self.assertIn("GATE_FIXTURE_SAFETY", self.adapter)
        self.assertIn("FULL_STACK_SAFETY", self.adapter)

    def test_replay_can_disable_every_hardware_output(self):
        self.assertIn('DeclareLaunchArgument("use_sim_time"', self.runtime_launch)
        self.assertIn(
            'DeclareLaunchArgument("hardware_output_enabled"', self.runtime_launch
        )
        self.assertIn('if hardware_output == "true"', self.runtime_launch)
        self.assertLess(
            self.runtime_launch.index('if hardware_output == "true"'),
            self.runtime_launch.index('executable="cmd_vel_udp_sender"'),
        )
        self.assertLess(
            self.runtime_launch.index('if hardware_output == "true"'),
            self.runtime_launch.index('"go2_sdk2_udp_receiver"'),
        )

    def test_candidate_suite_is_hash_bound_and_never_enables_hardware(self):
        self.assertIn('"runtime_source": "candidate"', self.suite_launch)
        self.assertIn('"hardware_output_enabled": "false"', self.suite_launch)
        self.assertIn('bindings["localizationMapHash"]', self.suite_launch)
        self.assertIn('bindings["routeHash"]', self.suite_launch)
        self.assertIn('bindings["runtimeProfileHash"]', self.suite_launch)

    def test_runner_resets_every_placement_and_starts_bags_paused(self):
        self.assertIn('"/localization/reset"', self.runner)
        self.assertIn("from go2_nav2_interfaces.srv import StartPatrol", self.runner)
        self.assertIn("request.expected_map_version", self.runner)
        self.assertIn('"--start-paused"', self.runner)
        self.assertIn('"--disable-keyboard-controls"', self.runner)
        self.assertIn("self._wait_tracking_then_pause()", self.runner)
        self.assertIn('self._publish_control("all", "finalize")', self.runner)

    def test_fast_start_commissioning_is_hash_bound_and_attempt_joined(self):
        setup = (
            ROOT / "src/go2_validation_runtime/setup.py"
        ).read_text(encoding="utf-8")
        self.assertIn("evaluate_fast_start =", setup)
        self.assertIn("_sha256(command_path)", self.fast_start)
        self.assertIn("_sha256(status_path)", self.fast_start)
        self.assertIn("_find_attempt", self.fast_start)
        self.assertIn("os.O_EXCL", self.fast_start)

    def test_suite_rechecks_bag_bytes_and_binds_trace_manifest_to_plan(self):
        self.assertIn("bag_sha256", self.runner)
        self.assertIn("self._verify_player_bag", self.runner)
        self.assertGreaterEqual(self.runner.count("self._verify_player_bag"), 2)
        self.assertIn("verify_trace_manifest", self.runner)
        candidate_start = self.suite_launch.index("candidate_runtime =")
        recorder_start = self.suite_launch.index("recorder =")
        runner_start = self.suite_launch.index("runner =")
        candidate_block = self.suite_launch[candidate_start:recorder_start]
        recorder_block = self.suite_launch[recorder_start:runner_start]
        self.assertNotIn('"plan_hash"', candidate_block)
        self.assertNotIn('"sealed_input_hash"', candidate_block)
        self.assertIn('"plan_hash": plan["planHash"]', recorder_block)
        self.assertIn(
            '"sealed_input_hash": plan["sealedInputHash"]', recorder_block
        )
        self.assertIn("build_trace_manifest", self.recorder)


if __name__ == "__main__":
    unittest.main()
